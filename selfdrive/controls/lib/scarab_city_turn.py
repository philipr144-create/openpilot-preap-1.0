"""Consolidated Scarab-first city turn controller (intent + dynamic longitudinal).

Blinker provides intent and direction; Scarab owns the path and destination
lane dynamically. Handles both rolling blinker turns and stopped intersection
turns with rate-limited corner speed control in non-experimental mode.
"""
import math

MPH = 0.44704
# Pre-AP standstill is a cruise status. Require zero raw ESP speed and
# allow only residual filter error. No positive raw creep counts as a stop.
STOP_FILTER_RESIDUAL_MPS = 0.03
MIN_ENTRY_PROFILE_MPS = 0.30
ROLLING_ENTRY_SPEED_MPS = 28.0 * MPH
APPROACH_ARM_SPEED_MPS = 40.0 * MPH
MAX_CONTINUE_SPEED_MPS = 35.0 * MPH

COMFORT_LAT_ACCEL = 2.3       # m/s^2 target lateral accel through turn (avoid over-slowing)
TOTAL_COMFORT_ACCEL = 2.8     # m/s^2 combined lat + long comfort ellipse
MAX_TURN_DECEL = 2.2          # m/s^2 comfortable approach braking


def _finite(x) -> bool:
  try:
    return not isinstance(x, (bool, str, bytes)) and math.isfinite(x)
  except (TypeError, ValueError, OverflowError):
    return False


def preview_peak_curvature(model, sign: int = 0) -> float:
  """Read upcoming peak curvature directly from Scarab's predicted path."""
  best = 0.0
  try:
    raw = float(model.action.desiredCurvature)
    if math.isfinite(raw) and (sign == 0 or raw * sign > 0.0):
      best = max(best, abs(raw))
  except (AttributeError, TypeError, ValueError):
    pass

  try:
    xs = list(model.position.x)
    ys = list(model.position.y)
    ts = list(model.position.t)
    n = min(len(xs), len(ys), len(ts))
    if n < 5:
      return best
    dist = 0.0
    for i in range(2, n - 2):
      dist += math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1])
      if dist > 32.0 or ts[i] > 3.8:
        break
      if ts[i] < 0.35 or dist < 2.0:
        continue
      x1, y1 = xs[i - 2], ys[i - 2]
      x2, y2 = xs[i], ys[i]
      x3, y3 = xs[i + 2], ys[i + 2]
      a = math.hypot(x2 - x1, y2 - y1)
      b = math.hypot(x3 - x2, y3 - y2)
      c = math.hypot(x3 - x1, y3 - y1)
      if a < 0.5 or b < 0.5 or c < 1.0:
        continue
      cross = (x2 - x1) * (y3 - y1) - (y2 - y1) * (x3 - x1)
      k_signed = 2.0 * cross / (a * b * c)
      if not math.isfinite(k_signed):
        continue
      if sign != 0 and k_signed * sign <= 0.0:
        continue
      best = max(best, min(abs(k_signed), 0.14))
  except (AttributeError, TypeError, ValueError, ZeroDivisionError):
    pass
  return best


def matching_near_path(model, sign):
  """Directional evidence from the near centerline, not a lane/clearance proof."""
  try:
    points = [(float(x), float(y)) for x, y in zip(model.position.x, model.position.y)]
    if len(points) < 5 or not all(_finite(x) and _finite(y) for x, y in points):
      return False
    origin = points[0]
    heading = []
    for a, b in zip(points, points[1:]):
      dx, dy = b[0] - a[0], b[1] - a[1]
      dist = math.hypot(b[0] - origin[0], b[1] - origin[1])
      if dist > 24.0:
        break
      if dist >= 2.0 and math.hypot(dx, dy) >= 0.35:
        heading.append(sign * math.atan2(dy, dx))
    return (len(heading) >= 3 and heading[-1] >= math.radians(8.0)
            and heading[-2] >= math.radians(5.0)
            and heading[-1] - min(heading[:2]) >= math.radians(5.0))
  except (AttributeError, TypeError, ValueError, OverflowError):
    return False


def scarab_target(model, mpc, valid, throttle, stop, forced):
  """Restrictive selection: never turn model braking into acceleration."""
  if not _finite(mpc):
    return min(model, 0.0) if _finite(model) else 0.0
  if not valid or not _finite(model):
    return min(mpc, 0.0)
  return min(model, mpc, 0.0 if stop or forced or not throttle else math.inf)


def stopped_at_entry(speed, raw_speed):
  # Standalone callers without ESP data must report exactly zero.
  return (_finite(speed) and 0.0 <= speed <= STOP_FILTER_RESIDUAL_MPS
          and (speed == 0.0 if raw_speed is None else _finite(raw_speed) and raw_speed == 0.0))


class ScarabCityTurnIntent:
  """Drop-in unified intent owner for DesireHelper & modeld."""
  IMPLEMENTATION = 'scarab-unified-city-turn-v1'
  VERSION = 6

  def __init__(self):
    self.sequence = 0
    self.reset()

  def reset(self):
    self.state = 'IDLE'
    self.reason = 'NO_SIGNAL'
    self.mode = 'none'
    self.direction = 0
    self.maneuver_id = None
    self.blocked = False
    self.frame = None
    self.last_frame_time = None
    self.motion_time = None
    self.started = None
    self.turn_started = None
    self.stop_armed = False
    self.queue_waiting = False
    self.heading = 0.0
    self.intent_distance = 0.0
    self.entry_distance = 0.0
    self.search_distance = 0.0
    self.search_elapsed = 0.0
    self.active_elapsed = 0.0
    self.waiting_elapsed = 0.0
    self.physical_turn_started = False
    self.intent_path_acquired = False
    self.turn_locked = False
    self.model_owned = False
    self.cue_allowed = False
    self.seed_allowed = False
    self.peak_actual_curvature = 0.0
    self.unwind_since = None
    self.last_gates = {}
    self.authorization_trace = {}
    self.last_event = None
    self.peak_blinker_speed = None
    self.near_path_frames = 0

  @property
  def phase(self):
    return {
      'IDLE': 'IDLE', 'WAIT': 'WAIT', 'APPROACH': 'CANDIDATE', 'WAITING': 'ARMED',
      'TURN': 'TURN', 'EXIT': 'EXIT', 'COMPLETE': 'COMPLETE', 'ABORT': 'CANCELLED',
    }[self.state]

  def _event(self, reason):
    return dict(
      reason=reason, from_phase=self.phase, from_state=self.state, mode=self.mode,
      direction=self.direction, distance_m=self.intent_distance,
      measured_heading_deg=math.degrees(self.heading),
      model_input_frame=self.frame, producer_mono=self.last_frame_time,
    )

  def suspend(self, reason='INPUTS_UNAVAILABLE'):
    # Do not resume a partially executed maneuver from stale geometry.
    self.cancel(reason, block=self.started is not None)

  def cancel(self, reason='AUTHORIZATION_LOST', block=False):
    event = self._event(reason)
    blocked = self.blocked or block or reason in ('STEERING_DISENGAGE', 'REQUEST_CONTROLLER_CHANGED')
    self.reset()
    self.blocked = blocked
    self.state = 'ABORT' if blocked else 'WAIT'
    self.reason = reason
    self.last_event = event

  def complete(self, reason='TURN_COMPLETE'):
    self.last_event = self._event(reason)
    self.state = 'COMPLETE'
    self.reason = reason
    self.blocked = True
    self.cue_allowed = False
    self.queue_waiting = False
    self.stop_armed = False
    self.turn_locked = False
    self.intent_path_acquired = False
    self.model_owned = False
    self.started = None

  def update(self, model, direction, speed, authorized, now, driver_assisting=False,
             transient_unavailable=False, actual_curvature=None, stationary_wait=False,
             steering_disengage=False, raw_speed=None):
    previous_cue = self.cue_allowed
    self.cue_allowed = False
    self.seed_allowed = False

    if self.blocked:
      return False
    if steering_disengage:
      self.cancel('STEERING_DISENGAGE')
      return False
    # A matching path after release is not a new driver request.
    # Process takeover even on a repeated or unavailable model frame.
    if driver_assisting:
      self.cancel('DRIVER_OVERRIDE', block=True)
      return False
    if transient_unavailable or not _finite(now) or not _finite(speed):
      self.suspend('INPUTS_UNAVAILABLE')
      return False

    speed = max(0.0, float(speed))
    max_spd = MAX_CONTINUE_SPEED_MPS if self.started is not None else APPROACH_ARM_SPEED_MPS
    if type(direction) is not int or direction not in (1, 2) or self.direction not in (0, direction) or speed > max_spd:
      self.cancel('AUTHORIZATION_LOST', block=self.started is not None)
      return False

    stopped = stopped_at_entry(speed, raw_speed)
    allowed_now = bool(authorized or (stationary_wait and stopped))
    if not allowed_now:
      self.cancel('AUTHORIZATION_LOST', block=self.started is not None)
      return False

    frame = getattr(model, 'frameId', None)
    if type(frame) is not int:
      self.suspend('MODEL_FRAME_INVALID')
      return False
    if self.last_frame_time is not None and not 0.0 <= now - self.last_frame_time <= 0.30:
      self.suspend('MODEL_TIME_GAP')
      return False
    if self.frame is not None and frame < self.frame:
      self.suspend('MODEL_FRAME_REGRESSED')
      return False
    if frame == self.frame:
      if now - self.last_frame_time > 0.15:
        self.suspend('MODEL_FRAME_STALE')
        return False
      self.cue_allowed = previous_cue and allowed_now
      return self.cue_allowed

    dt = 0.0 if self.motion_time is None else max(0.0, min(0.15, now - self.motion_time))
    self.motion_time = now
    self.last_frame_time = now
    if type(frame) is int:
      self.frame = frame

    if self.direction == 0:
      self.direction = direction
      self.sequence += 1
      self.maneuver_id = self.sequence
      self.peak_blinker_speed = speed
    else:
      self.peak_blinker_speed = max(self.peak_blinker_speed or speed, speed)

    sign = -1 if direction == 1 else 1
    try:
      raw_k = float(model.action.desiredCurvature)
      if not math.isfinite(raw_k):
        raise ValueError("invalid curvature")
    except (AttributeError, TypeError, ValueError, OverflowError):
      self.suspend('MODEL_ACTION_INVALID')
      return False
    signed_model_k = sign * raw_k
    near_path = matching_near_path(model, sign)
    physical_match = _finite(actual_curvature) and sign * actual_curvature >= 0.008
    evidence = near_path and (signed_model_k >= 0.003 or physical_match)
    self.near_path_frames = min(3, self.near_path_frames + 1) if evidence else 0

    travel = speed * dt
    if self.started is not None:
      self.intent_distance += travel
      if not stopped:
        self.active_elapsed += dt
      else:
        self.waiting_elapsed += dt
      if _finite(actual_curvature):
        signed_act = sign * float(actual_curvature)
        self.heading += signed_act * travel
        self.peak_actual_curvature = max(self.peak_actual_curvature, signed_act)
        if self.heading >= math.radians(10.0):
          self.physical_turn_started = True

    if stopped and not self.physical_turn_started:
      self.entry_distance = 0.0
      self.mode = 'stopped'
      self.stop_armed = True
      self.queue_waiting = True
      if self.started is None:
        self.started = now
      self.state = 'WAITING'
      self.reason = 'STOPPED_INTERSECTION_READY'
      self.cue_allowed = True
      self.intent_path_acquired = signed_model_k >= 0.004
      self.turn_locked = True
      self.model_owned = True
      self.last_gates = dict(mode=self.mode, speed_mps=speed, signed_model_k=signed_model_k,
                             heading_deg=math.degrees(self.heading))
      return True

    slowing = (self.peak_blinker_speed is not None and (self.peak_blinker_speed - speed) >= 0.5)
    if self.started is None:
      if speed > ROLLING_ENTRY_SPEED_MPS:
        if slowing:
          self.mode = 'rolling'
          self.state = 'APPROACH'
          self.reason = 'HIGH_SPEED_APPROACH'
          self.cue_allowed = False
          self.last_gates = dict(mode=self.mode, speed_mps=speed, slowing=True)
          return False
        self.state = 'WAIT'
        self.reason = 'ABOVE_TURN_SPEED'
        return False
      self.mode = 'rolling'
      self.started = now

    # Stop origin survives departure, queue status does not. A rolling
    # right shares the entry shape without inheriting a launch or a pulse.
    self.queue_waiting = False
    if self.turn_started is None and (self.physical_turn_started or self.near_path_frames >= 2):
      self.turn_started = now
    # Conditioning and path acquisition are different. Prime Scarab promptly,
    # but do not publish ARMED/TURN geometry authority on a straight approach.
    # The existing executor sees CANDIDATE until near directional evidence.
    if not self.stop_armed and self.turn_started is None:
      if self.intent_distance > 85.0 or self.active_elapsed > 18.0:
        self.cancel('TURN_BUDGET_EXHAUSTED', block=True)
        return False
      # Do not feed turnLeft/turnRight to Scarab while still driving straight inside
      # a marked turn lane. Hold cue until near path bends or lane markings open.
      try:
        probs = list(model.laneLineProbs)
        lanes_open = len(probs) >= 3 and all(_finite(x) for x in probs[1:3]) and max(probs[1:3]) < 0.25
      except (AttributeError, TypeError, ValueError):
        lanes_open = False
      allow_cue = (self.near_path_frames >= 1) or (lanes_open and speed <= 22.0 * MPH)
      self.state = 'APPROACH'
      self.reason = 'SCARAB_CONDITIONING_AWAIT_PATH' if allow_cue else 'APPROACH_HOLD_IN_LANE'
      self.turn_locked = False
      self.intent_path_acquired = False
      self.cue_allowed = allow_cue
      self.last_gates = dict(mode=self.mode, speed_mps=speed, signed_model_k=signed_model_k,
                             near_path_frames=self.near_path_frames, lanes_open=lanes_open)
      return allow_cue

    # Count travel only after corroborated turn-in, never from stalk time.
    # A stop after the approach starts a new rollout under the same owner.
    if (self.turn_started is not None and self.near_path_frames >= 2
        and signed_model_k >= .004 and _finite(actual_curvature)
        and sign * actual_curvature >= .002):
      self.entry_distance += travel

    # Retain the prior speed-profile boundary independently of stop origin.
    # A creep must not introduce a fresh or held profile for turn propulsion.
    # Once physically turning, retain the existing continuation behavior.
    profile_ready = self.near_path_frames >= 2 and (speed > MIN_ENTRY_PROFILE_MPS or self.physical_turn_started)
    self.intent_path_acquired = profile_ready or self.physical_turn_started
    self.turn_locked = True
    self.model_owned = True

    rotated_enough = self.heading >= math.radians(35.0)
    straightening = abs(raw_k) <= 0.005 and _finite(actual_curvature) and abs(float(actual_curvature)) <= 0.008
    if self.physical_turn_started and rotated_enough and straightening:
      if self.unwind_since is None:
        self.unwind_since = now
      self.state = 'EXIT'
      self.reason = 'UNWINDING'
      if now - self.unwind_since >= 0.30:
        self.complete('TURN_COMPLETE')
        return False
    else:
      self.unwind_since = None
      self.state = 'TURN'
      self.reason = 'SCARAB_TURN_ACTIVE'

    if self.intent_distance > 85.0 or self.active_elapsed > 18.0:
      self.cancel('TURN_BUDGET_EXHAUSTED', block=True)
      return False

    self.cue_allowed = True
    self.last_gates = dict(
      mode=self.mode, speed_mps=speed, signed_model_k=signed_model_k,
      heading_deg=math.degrees(self.heading), physical_turn_started=self.physical_turn_started,
      # Publish only current, corroborated geometry to the shared speed plan.
      path_credible=profile_ready,
      peak_actual_curvature=self.peak_actual_curvature,
    )
    return True

  def execution_contract(self):
    return dict(
      version=1,
      entry_mode=self.mode,
      entry_distance_m=round(self.entry_distance, 3),
      physical_turn_started=self.physical_turn_started,
      state=self.state,
      source_frame=self.frame,
      model_owned=bool(self.model_owned),
      cue=bool(self.cue_allowed),
      seed=False,
      direction_guard=bool(self.cue_allowed and self.state in ('WAITING', 'TURN')),
    )

  def diagnostics(self, now=None, authorization=None):
    return dict(
      version=self.VERSION, implementation=self.IMPLEMENTATION,
      execution=self.execution_contract(), maneuver_id=self.maneuver_id,
      producer_mono=self.last_frame_time if now is None else now,
      phase=self.phase, state=self.state, mode=self.mode, reason=self.reason,
      direction=self.direction, blocked=self.blocked, origin='physical_blinker_scarab',
      path_acquired=self.intent_path_acquired, turn_locked=self.turn_locked,
      stage='TURNING' if self.physical_turn_started else self.phase,
      conditioning_active=self.cue_allowed, model_input_frame=self.frame,
      distance_m=self.intent_distance, measured_heading_deg=math.degrees(self.heading),
      queue_waiting=self.queue_waiting, physical_turn_started=self.physical_turn_started,
      active_elapsed_s=self.active_elapsed, waiting_elapsed_s=self.waiting_elapsed,
      gates=dict(self.last_gates), last_event=self.last_event,
      eligibility=dict(authorization or {}), authorization_trace=dict(self.authorization_trace),
    )


class ScarabCityTurnLongitudinal:
  """Dynamic, human-like corner speed & accel shaping from Scarab's path."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.active = False
    self.speed_cap = None
    self.accel_upper = None
    self.last_time = None
    self.reason = 'IDLE'
    self.last_feasibility = None

  def update(self, *, enabled: bool, experimental_mode: bool, active_long: bool,
             model, v_ego: float, driver_cruise: float, left_blinker: bool,
             right_blinker: bool, actual_curvature: float, gas_pressed: bool,
             brake_pressed: bool, now: float, turn_authorized=False, signal_direction=None,
             steer_ratio=None, wheelbase=None, actual_steer_deg: float = 0.0):
    if (not enabled or experimental_mode or not active_long or gas_pressed or brake_pressed
        or not turn_authorized or not all(_finite(x) for x in (v_ego, driver_cruise, now, actual_curvature))
        or driver_cruise < 0.0 or v_ego < 0.0):
      self.reset()
      self.reason = 'EXP_MODE_DEFER' if experimental_mode else 'INACTIVE'
      return None, None
    one_blinker = bool(left_blinker) != bool(right_blinker)
    if signal_direction in (1, 2):
      # Verified synthetic navigation turn already passed flash-gap lamp proof upstream.
      sign = -1 if signal_direction == 1 else 1
      if (signal_direction == 1 and right_blinker) or (signal_direction == 2 and left_blinker) or v_ego > MAX_CONTINUE_SPEED_MPS:
        self.reset()
        return None, None
    elif not one_blinker or v_ego > MAX_CONTINUE_SPEED_MPS:
      self.reset()
      return None, None
    else:
      sign = -1 if left_blinker else 1
    raw = getattr(getattr(model, 'action', None), 'desiredCurvature', None)
    if not _finite(raw) or sign * raw < -0.003:
      self.reset()
      return None, None
    abs_actual_k = abs(actual_curvature)
    peak_k = max(preview_peak_curvature(model, sign),
                 abs_actual_k if sign * actual_curvature > 0.0 else 0.0)
    if self.last_time is not None and not 0.0 < now - self.last_time <= 0.30:
      self.reset()
    dt = 0.05 if self.last_time is None else min(0.15, now - self.last_time)
    self.last_time = now
    if peak_k < 0.004:
      # Without curvature only unwind a previously established ceiling.
      if self.speed_cap is not None and self.speed_cap < driver_cruise - 0.1:
        raw_target = driver_cruise
        self.reason = 'TURN_EXIT_RELEASE'
      else:
        self.reset()
        return None, None
    else:
      # Vehicle-aware Pre-AP feasibility: bound entry speed by lateral comfort
      # AND EPAS angle/angle-rate limits before committing.
      raw_target = min(driver_cruise, math.sqrt(COMFORT_LAT_ACCEL / peak_k))
      self.reason = 'DYNAMIC_CORNER_SPEED'
      try:
        from openpilot.selfdrive.controls.lib.trajectory_feasibility import evaluate_trajectory_feasibility
        feas = evaluate_trajectory_feasibility(
          peak_k, v_ego, steer_ratio=steer_ratio, wheelbase=wheelbase,
          actual_steer_deg=actual_steer_deg, comfort_lat_accel=COMFORT_LAT_ACCEL,
        )
        self.last_feasibility = feas
        if feas.feasible_speed_mps is not None and feas.feasible_speed_mps < raw_target:
          raw_target = feas.feasible_speed_mps
          if feas.reason != 'OK':
            self.reason = f'FEAS_{feas.reason}'
      except Exception:
        self.last_feasibility = None
    if self.speed_cap is None:
      self.speed_cap = min(driver_cruise, max(v_ego, raw_target))
    if raw_target < self.speed_cap:
      self.speed_cap = max(raw_target, self.speed_cap - MAX_TURN_DECEL * dt)
    else:
      self.speed_cap = min(raw_target, self.speed_cap + 1.4 * dt)
    lat_accel = v_ego * v_ego * abs_actual_k
    rem_accel = math.sqrt(max(0.0, TOTAL_COMFORT_ACCEL ** 2 - min(lat_accel, TOTAL_COMFORT_ACCEL) ** 2))
    self.accel_upper = max(0.75, min(1.8, rem_accel)) if abs_actual_k >= 0.008 else None
    self.active = True
    return min(driver_cruise, self.speed_cap), self.accel_upper


def scarab_capture_rise(request, previous, dt, capture):
  """One-sided positive recovery cap; negative requests pass unchanged."""
  if not capture or not all(_finite(x) for x in (request, previous, dt)) or request <= 0.0:
    return request
  return min(request, max(0.0, previous) + 0.35 * max(0.0, min(float(dt), 0.1)))


def scarab_capture_trim_limit(target, speed, capture_speed, normal_limit):
  """Attenuate only extra positive PID correction around steady capture.

  Blend continuously with speed error and requested acceleration. Leave
  vigorous acceleration and braking tracking to the normal regulator.
  """
  if not all(_finite(x) for x in (target, speed, capture_speed, normal_limit)):
    return normal_limit
  speed_weight = max(0.0, min(1.0, (1.5 - abs(capture_speed - speed)) / 0.5))
  target_weight = max(0.0, min(1.0, (0.50 - abs(target)) / 0.20))
  return normal_limit - max(0.0, normal_limit - 0.35) * speed_weight * target_weight
