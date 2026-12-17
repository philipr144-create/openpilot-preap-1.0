"""Rear-axle swept-path and stop-bar L-entry shaping for low-speed turns."""
import math

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL


def _clamp(value: float, low: float, high: float) -> float:
  return max(low, min(high, value))


def _smoothstep(edge0: float, edge1: float, x: float) -> float:
  if edge1 <= edge0:
    return 1.0
  t = _clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0)
  return t * t * (3.0 - 2.0 * t)


def rear_offtrack_curvature_limit(wheelbase: float, max_offtrack_m: float) -> float:
  """Return maximum centerline curvature keeping rear-axle inward off-tracking <= max_offtrack_m."""
  if not math.isfinite(wheelbase) or not math.isfinite(max_offtrack_m) or wheelbase <= 0.0 or max_offtrack_m <= 0.0:
    return 0.10
  return (2.0 * max_offtrack_m) / (max_offtrack_m * max_offtrack_m + wheelbase * wheelbase)


def right_road_edge_clearance(model) -> float | None:
  """Minimum near-path Euclidean distance (m) from centerline to right road edge."""
  try:
    road_edges = getattr(model, "roadEdges", None)
    pos = getattr(model, "position", None)
    if road_edges is None or pos is None or len(road_edges) < 2:
      return None
    px, py = list(pos.x), list(pos.y)
    rx, ry = list(road_edges[1].x), list(road_edges[1].y)
    if len(px) < 3 or len(px) != len(py) or len(rx) < 3 or len(rx) != len(ry):
      return None
    if not all(math.isfinite(v) for v in (*px[:15], *py[:15], *rx[:20], *ry[:20])):
      return None
    min_dist = None
    for i in range(min(15, len(px))):
      if px[i] < 0.0 or px[i] > 6.5:
        continue
      d_i = min(math.hypot(px[i] - rx[j], py[i] - ry[j]) for j in range(min(20, len(rx))))
      if min_dist is None or d_i < min_dist:
        min_dist = d_i
    return min_dist
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return None


class LowSpeedTurnGeometry:
  """Shapes turn-in rollout and rear-track swept-path curvature for low-speed turns.

  Leaves highway driving, non-turning lane keeping, driver overrides, and exit
  unwinding (curvature magnitude decreasing toward zero) unmodified.
  """

  ENABLE_SPEED_MPH = 22.0
  DEFAULT_WHEELBASE_M = 2.96
  # Curb/oncoming-lane swept-path limits at intersection entry (L = 2.96 m):
  #   Right entry: 0.47 m rear off-tracking -> ~0.1047 m^-1 (R >= 9.55 m)
  #   Left entry:  0.42 m rear off-tracking -> ~0.0940 m^-1 (R >= 10.64 m)
  RIGHT_MAX_OFFTRACK_M = 0.47
  LEFT_MAX_OFFTRACK_M = 0.42

  STOP_ARM_SPEED_MPS = 0.25
  ROLLING_COUNT_SPEED_MPS = 0.30
  ACTIVE_CURVATURE = 0.008
  RELEASE_CURVATURE = 0.005
  ENTRY_RELEASE_START_YAW = math.radians(18.0)
  ENTRY_RELEASE_END_YAW = math.radians(36.0)

  def __init__(self, wheelbase: float = DEFAULT_WHEELBASE_M):
    self.wheelbase = wheelbase if math.isfinite(wheelbase) and wheelbase > 0.5 else self.DEFAULT_WHEELBASE_M
    self.reset()

  def reset(self, curvature: float = 0.0) -> None:
    self.active = False
    self.turn_sign = 0
    self.from_stop = False
    self.started_stopped = False
    self.rolling_entry_limit = None
    self.rollout_dist = 0.0
    self.turn_dist = 0.0
    self.turn_yaw = 0.0
    self.entry_release = 0.0
    self.prev_curvature = float(curvature) if math.isfinite(curvature) else 0.0

  def _max_apex_curvature(self, turn_sign: int, v_ego: float) -> float:
    max_offtrack = self.LEFT_MAX_OFFTRACK_M if turn_sign < 0 else self.RIGHT_MAX_OFFTRACK_M
    base_limit = rear_offtrack_curvature_limit(self.wheelbase, max_offtrack)
    # Once past the entry curb/stop-bar (>= 35 deg rotated), allow slightly tighter finish lock
    # for compact urban lanes while still blocking extreme >0.112 spikes.
    finish_blend = _smoothstep(math.radians(35.0), math.radians(60.0), self.turn_yaw)
    tight_allowance = (0.011 if turn_sign < 0 else 0.007) * finish_blend
    parking_allowance = 0.012 * _clamp((1.5 - v_ego) / 1.5, 0.0, 1.0) if (v_ego < 1.5 and self.turn_yaw >= math.radians(35.0)) else 0.0
    return base_limit + max(tight_allowance, parking_allowance)

  HALF_WIDTH_M = 0.98
  RIGHT_EDGE_SAFETY_BUFFER_M = 0.20

  def _entry_ceiling(self, turn_sign: int, v_ego: float) -> tuple[float, float]:
    apex_limit = self._max_apex_curvature(turn_sign, v_ego)
    if not self.from_stop:
      if turn_sign > 0 and v_ego >= 1.5 and self.turn_yaw < math.radians(24.0):
        # Rolling right turns can cut early across tight curb returns before the
        # rear axle reaches the corner. Shape initial cut-in smoothly by speed/yaw.
        yaw_prog = _smoothstep(math.radians(6.0), math.radians(22.0), self.turn_yaw)
        dist_prog = _smoothstep(0.6, 3.6, self.turn_dist)
        progress = max(yaw_prog, dist_prog)
        speed_scale = _clamp((v_ego - 3.0) / 6.0, 0.0, 1.0)
        start_curv = 0.036 - 0.016 * speed_scale
        ceiling = start_curv + progress * max(0.0, apex_limit - start_curv)
        return min(ceiling, apex_limit), progress
      if turn_sign < 0 and v_ego >= 5.6 and self.turn_yaw < math.radians(20.0):
        # Rolling left turns above ~12.5 mph can cut across the opposing lane before
        # rotating into the intersection; use a longer entry horizon than stop launches.
        yaw_prog = _smoothstep(math.radians(4.0), math.radians(16.0), self.turn_yaw)
        dist_prog = _smoothstep(3.5, 7.5, self.turn_dist)
        progress = max(yaw_prog, dist_prog)
        speed_scale = _clamp((v_ego - 5.6) / 3.4, 0.0, 1.0)
        start_curv = 0.024 - 0.008 * speed_scale
        ceiling = start_curv + progress * max(0.0, apex_limit - start_curv)
        return min(ceiling, apex_limit), progress
      return apex_limit, 1.0
    yaw_progress = _smoothstep(math.radians(8.0), math.radians(20.0), self.turn_yaw)
    if turn_sign < 0:
      # Left turns from a stop clear the stop bar (~0.4-2.8 m) before full lock
      dist_progress = _smoothstep(0.4, 2.8, self.rollout_dist)
      start_curv = 0.032
    else:
      # Right turns from a stop clear the curb return (~0.2-1.8 m) before full lock
      dist_progress = _smoothstep(0.2, 1.8, self.rollout_dist)
      start_curv = 0.040
    progress = max(dist_progress, yaw_progress)
    ceiling = start_curv + progress * max(0.0, apex_limit - start_curv)
    return min(ceiling, apex_limit), progress

  def update(
    self,
    desired_curvature: float,
    *,
    v_ego: float,
    actual_curvature: float,
    steering_angle_deg: float,
    left_blinker: bool,
    right_blinker: bool,
    lat_active: bool,
    steering_pressed: bool,
    city_turn_path: bool = False,
    dt: float = DT_CTRL,
    enabled: bool = True,
    model=None,
  ) -> float:
    # This bound is valid for exactly this update, including all early returns.
    self.rolling_entry_limit = None
    if not all(math.isfinite(x) for x in (desired_curvature, v_ego, actual_curvature, steering_angle_deg, dt)) or dt <= 0.0:
      self.reset(0.0)
      return float(desired_curvature) if math.isfinite(desired_curvature) else 0.0

    raw = float(desired_curvature)
    speed = max(0.0, float(v_ego))
    if not enabled or not lat_active or speed >= self.ENABLE_SPEED_MPH * CV.MPH_TO_MS:
      self.reset(raw)
      return raw

    one_blinker = bool(left_blinker) != bool(right_blinker)
    signal_sign = (-1 if left_blinker else 1) if one_blinker else 0

    # Always advance/expire any prior stop state even while driving straight with no blinker,
    # so a rolling turn down the road is never misclassified as a stop-bar launch.
    if self.from_stop and speed > self.ROLLING_COUNT_SPEED_MPS:
      self.rollout_dist += speed * dt
      if self.rollout_dist > 8.0:
        self.from_stop = False

    if steering_pressed:
      # Preserve accumulated turn progress while the driver assists mid-corner so
      # releasing the wheel never snaps curvature back to an entry start floor.
      if signal_sign != 0 or city_turn_path or self.active:
        if signal_sign != 0:
          self.turn_sign = signal_sign
        elif self.turn_sign == 0 and abs(actual_curvature) >= self.ACTIVE_CURVATURE:
          self.turn_sign = -1 if actual_curvature < 0.0 else 1
        self.active = self.turn_sign != 0
        if self.active and (abs(actual_curvature) >= self.ACTIVE_CURVATURE or abs(raw) >= self.ACTIVE_CURVATURE):
          self.turn_dist += speed * dt
          self.turn_yaw = max(0.0, self.turn_yaw + self.turn_sign * actual_curvature * speed * dt)
        self.prev_curvature = float(actual_curvature)
      else:
        self.reset(raw)
      return raw

    # Latch stop-bar origin only on a true stop while turn intent is present
    if (
      (signal_sign != 0 or city_turn_path)
      and speed <= self.STOP_ARM_SPEED_MPS
      and abs(actual_curvature) < 0.015
      and abs(steering_angle_deg) < 25.0
    ):
      if not self.from_stop or self.rollout_dist < 0.3:
        self.from_stop = True
        self.started_stopped = True
        self.rollout_dist = 0.0
      if not self.active:
        self.turn_dist = 0.0
        self.turn_yaw = 0.0
        self.entry_release = 0.0

    if signal_sign != 0:
      if self.turn_sign != signal_sign:
        self.turn_dist = 0.0
        self.turn_yaw = 0.0
        self.entry_release = 0.0
        if not self.from_stop:
          self.rollout_dist = 0.0
          self.started_stopped = False
      self.turn_sign = signal_sign
      self.active = True
    elif city_turn_path and abs(raw) >= self.ACTIVE_CURVATURE:
      inferred_sign = -1 if raw < 0.0 else 1
      if self.turn_sign != inferred_sign:
        self.turn_dist = 0.0
        self.turn_yaw = 0.0
        self.entry_release = 0.0
        if not self.from_stop:
          self.started_stopped = False
      self.turn_sign = inferred_sign
      self.active = True
    elif self.active:
      if (
        abs(raw) < self.RELEASE_CURVATURE
        and abs(self.prev_curvature) < self.RELEASE_CURVATURE
        and abs(steering_angle_deg) < 10.0
      ):
        self.reset(raw)
        return raw
    else:
      self.prev_curvature = raw
      return raw

    if abs(raw) >= self.ACTIVE_CURVATURE or abs(actual_curvature) >= self.ACTIVE_CURVATURE:
      self.turn_dist += speed * dt
      self.turn_yaw = max(0.0, self.turn_yaw + self.turn_sign * actual_curvature * speed * dt)

    if city_turn_path or signal_sign != 0:
      # Require forward travel and rotation past the entry curb/lane line before
      # releasing to full model/hardware turn authority.
      distance_release = _smoothstep(2.8, max(4.5, 1.6 * self.wheelbase), self.turn_dist)
      yaw_release = _smoothstep(self.ENTRY_RELEASE_START_YAW, self.ENTRY_RELEASE_END_YAW, self.turn_yaw)
      self.entry_release = max(self.entry_release, min(distance_release, yaw_release))

    # Do not shape or delay opposite/countersteering or straightening unwind.
    if raw * self.turn_sign <= 0.0:
      self.prev_curvature = raw
      return raw

    prev_same_sign = self.prev_curvature * self.turn_sign > 0.0
    unwinding = prev_same_sign and abs(raw) <= abs(self.prev_curvature) + 1e-4
    if unwinding:
      self.prev_curvature = raw
      return raw

    ceiling, progress = self._entry_ceiling(self.turn_sign, speed)
    # Never collapse curvature below the current delivered steering angle on mid-turn takeover release.
    if prev_same_sign and actual_curvature * self.turn_sign > 0.0:
      ceiling = max(ceiling, min(self._max_apex_curvature(self.turn_sign, speed), abs(actual_curvature)))
    mag = min(abs(raw), ceiling)
    mag += self.entry_release * (abs(raw) - mag)

    # Active right-turn rear-wheel curb clearance guard when model roadEdges are available.
    if self.turn_sign > 0 and model is not None:
      edge_dist = right_road_edge_clearance(model)
      envelope = self.HALF_WIDTH_M + self.RIGHT_EDGE_SAFETY_BUFFER_M
      if edge_dist is not None and edge_dist < envelope + self.RIGHT_MAX_OFFTRACK_M:
        avail_offtrack = max(0.08, edge_dist - envelope)
        edge_limit = max(0.020, rear_offtrack_curvature_limit(self.wheelbase, avail_offtrack))
        mag = min(mag, edge_limit)
      elif (
        not self.started_stopped
        and speed >= 5.5
        and self.turn_yaw < math.radians(16.0)
        and edge_dist is not None
        and edge_dist < 2.35
      ):
        edge_stds = getattr(model, "roadEdgeStds", None)
        std_ok = (edge_stds is None or len(edge_stds) < 2
                  or not math.isfinite(edge_stds[1]) or float(edge_stds[1]) <= 2.0)
        if std_ok:
          edge_tight = _clamp((2.35 - edge_dist) / 0.70, 0.0, 1.0)
          speed_weight = _clamp((speed - 5.5) / 3.0, 0.0, 1.0)
          entry_prog = max(
            _smoothstep(math.radians(4.0), math.radians(16.0), self.turn_yaw),
            _smoothstep(4.0, 8.0, self.turn_dist),
          )
          curb_start = 0.010 - 0.004 * edge_tight * speed_weight
          early_curb_limit = curb_start + entry_prog * max(0.0, ceiling - curb_start)
          mag = min(mag, early_curb_limit)

    # Match NAP_TURN_RATE_IN (0.80 rad/m/s) on rolling turns; only smooth initial
    # stop-bar rollout (0.55 -> 0.85 rad/m/s) to prevent sudden stop-line snaps.
    if self.turn_dist < 2.5:
      entry_rate = (0.55 + 0.30 * progress) if self.from_stop else 0.80
      prev_mag = abs(self.prev_curvature) if prev_same_sign else 0.0
      mag = min(mag, prev_mag + entry_rate * dt)

    shaped = self.turn_sign * mag
    if (city_turn_path and signal_sign == self.turn_sign and not self.started_stopped
        and speed >= 1.5 and self.turn_yaw < self.ENTRY_RELEASE_END_YAW
        and 0.0 < mag < abs(raw)):
      self.rolling_entry_limit = shaped
    self.prev_curvature = shaped
    return shaped

  def constrain_rolling_entry(self, request: float) -> float:
    """Keep tracking and dip hold from undoing a same-cycle geometry reduction."""
    limit = self.rolling_entry_limit
    if limit is not None and limit * request > 0.0 and abs(request) > abs(limit):
      return limit
    return request
