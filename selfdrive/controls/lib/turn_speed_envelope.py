"""Fresh, braking-only physical city-turn speed constraint.

This never supplies steering, engagement, stop release, or positive propulsion.
Uses the selected existing corner deceleration and jerk limits. No new steering
authority, throttle floor, or enlarged braking budget is supplied.
"""
import math

from openpilot.selfdrive.controls.lib.city_turn_plan import finite, path_constraints, profile_target
from openpilot.selfdrive.controls.lib.turn_context import paired_decision, driver_braking


def turn_geometry(model, direction, continuing=False):
  """A sustained corner in the supplied path, excluding an S-shaped lane change."""
  try:
    xs, ys, ts, yaw = (list(model.position.x), list(model.position.y),
                       list(model.position.t), list(model.orientation.z))
    if (direction not in (1, 2) or not 3 <= len(xs) <= 64
        or not len(xs) == len(ys) == len(ts) == len(yaw)
        or not all(finite(v) for v in (*xs, *ys, *ts, *yaw))
        or ts[0] != 0 or any(b <= a for a, b in zip(ts, ts[1:]))):
      return None
    sign = -1 if direction == 1 else 1
    distance, end = 0., 0
    for i in range(1, len(xs)):
      step = math.hypot(xs[i]-xs[i-1], ys[i]-ys[i-1])
      if step > 40.:
        return None
      if distance+step > 60. or ts[i] > 6.:
        break
      distance += step
      end = i
    heading = sign*(yaw[end]-yaw[0])
    offset = sign*(ys[end]-ys[0])
    minimum = math.radians(4 if continuing else 15)
    if (distance < 8. or offset < (.25 if continuing else .6)
        or not minimum <= heading <= math.radians(120)
        or any(sign*(v-yaw[0]) < -.05 for v in yaw[:end+1])):
      return None
    profile = path_constraints(xs[:end+1], ys[:end+1])
    if not profile or not any(k >= .008 for _, k in profile):
      return None
    return profile
  except (AttributeError, TypeError, ValueError, OverflowError):
    return None


def slowing_distance(speed, target, initial_accel, decel, jerk, delay=.35):
  """Idealized constant-jerk then constant-decel distance; no grip guarantee."""
  if (not all(finite(v) for v in (speed, target, initial_accel, decel, jerk, delay))
      or min(speed, target, delay) < 0 or decel <= 0 or jerk <= 0 or abs(initial_accel) > 10.):
    return None
  if speed <= target:
    return 0.
  # Do not assume braking during sensing/actuation delay or discard measured
  # positive acceleration. Both would underestimate the required distance.
  delay_accel = max(0., initial_accel)
  delay_distance = speed*delay+.5*delay_accel*delay**2
  speed += delay_accel*delay
  initial_accel = max(-decel, initial_accel)
  ramp = (initial_accel+decel)/jerk
  hit = (initial_accel+math.sqrt(initial_accel**2+2*jerk*(speed-target)))/jerk
  if hit <= ramp:
    distance = speed*hit+.5*initial_accel*hit**2-jerk*hit**3/6
  else:
    after = speed+initial_accel*ramp-.5*jerk*ramp**2
    distance = speed*ramp+.5*initial_accel*ramp**2-jerk*ramp**3/6
    distance += max(0., after**2-target**2)/(2*decel)
  return max(0., distance)+delay_distance


class TurnSpeedEnvelope:
  """Separate speed ownership without restoring a cancelled lateral request."""
  MAX_DECEL = .6       # Highest existing Corner Comfort preset; caller may tighten.
  BRAKE_JERK = .4      # Existing CornerAssist CAP_JERK.
  RELEASE_JERK = .4
  MAX_SECONDS = 8.
  MAX_DISTANCE = 60.

  def __init__(self):
    self.driver_sequence = 0
    self.reset()

  def reset(self, reason='OFF', *, latch=False):
    self.identity = None
    self.direction = 0
    self.since = self.last_time = self.frame_time = self.frame = None
    self.evidence_since = None
    self.frames = 0
    self.distance = 0.
    self.ceiling = self.limit_time = None
    self.result = None
    self.latched = latch
    self.diagnostic = dict(reason=reason, active=False, braking_only=True)

  def update(self, cs, cc, model, decision, now, *, enabled, valid, reset,
             cruise, lateral_accel, preferred_decel, actual_curvature):
    self.result = None
    try:
      signaled = bool(cs.leftBlinker) != bool(cs.rightBlinker)
      if not signaled:
        self.reset('NO_PHYSICAL_SIGNAL')
        return None
      direction = 1 if cs.leftBlinker else 2
      if self.direction not in (0, direction):
        self.reset('DIRECTION_CHANGED')
        return None
      if self.latched:
        return None
      plan = decision.get('city_turn_plan') if isinstance(decision, dict) else None
      fresh_plan = (isinstance(plan, dict) and plan.get('coordination_version') == 1
                    and plan.get('version') == 1 and finite(plan.get('producer_mono'))
                    and 0 <= now-plan['producer_mono'] <= .15
                    and type(plan.get('frame_id')) is int
                    and abs(plan['frame_id']-model.frameId) <= 2)
      source_ok = (paired_decision(decision, model, now) and fresh_plan
                   and decision.get('city_turns_enabled') is True
                   and decision.get('signal_owner') == 'driver'
                   and decision.get('source') in ('none', 'driver_desire_helper')
                   and decision.get('tap_signal_active') is False
                   and decision.get('synthetic_indicator_request') == 'none'
                   and type(decision.get('manual_turn_direction')) is int
                   and decision['manual_turn_direction'] == direction
                   and decision.get('final_desire') in ('none', 'turnLeft' if direction == 1 else 'turnRight'))
      if (enabled is not True or valid is not True or reset or not source_ok or not cs.canValid
          or not cc.longActive or not cc.latActive or driver_braking(cs) or cs.gasPressed
          or getattr(cs, 'steeringDisengage', False)
          or str(cs.gearShifter) not in ('drive', 'low', 'sport', 'eco')
          or (cs.leftBlindspot if direction == 1 else cs.rightBlindspot)
          or not all(finite(v) for v in (now, cs.vEgo, cruise, lateral_accel, preferred_decel, actual_curvature))
          or not .3 < cs.vEgo <= 40*.44704 or not 0 <= actual_curvature <= .25
          or min(cruise, lateral_accel, preferred_decel) <= 0 or preferred_decel > self.MAX_DECEL):
        self.reset('DRIVER_OR_INPUT_PRIORITY')
        return None
      steering_yield = (decision.get('manual_turn_reason') == 'DRIVER_OVERRIDE'
                        and decision.get('manual_turn_blocked') is True
                        and plan.get('phase') in ('OFF','ABORT')
                        and plan.get('id') is None)
      override_continuation = self.identity is not None and steering_yield
      driver_acquisition = (self.identity is None and steering_yield
                            and cs.vEgo <= 25*.44704 and actual_curvature >= .003
                            and (1 if direction == 2 else -1)*(-cs.steeringAngleDeg) > 0)
      if decision.get('manual_turn_blocked') is True and not steering_yield:
        self.reset('LATERAL_CANCELLED', latch=True)
        return None
      if steering_yield and self.identity is None and not driver_acquisition:
        self.reset('WAIT_MEASURED_DRIVER_TURN')
        return None
      if not (override_continuation or driver_acquisition):
        if (type(plan.get('id')) is not int or plan.get('direction') != direction
            or plan.get('phase') not in ('ACQUIRE', 'APPROACH', 'TURN', 'EXIT')):
          self.reset('NO_QUALIFIED_REQUEST')
          return None
        if self.identity is not None and self.identity != plan['id']:
          self.reset('REQUEST_CHANGED')
          return None
      if self.last_time is not None and not 0 < now-self.last_time <= .15:
        self.reset('CONSUMER_TIMING_GAP')
        return None
      self.direction = direction
      if self.frame is not None and model.frameId < self.frame:
        self.reset('FRAME_REGRESSED', latch=True)
        return None
      dt = .05 if self.last_time is None else now-self.last_time
      self.last_time = now
      if self.identity is not None:
        self.distance += max(0., cs.vEgo)*dt
        if now-self.since > self.MAX_SECONDS or self.distance > self.MAX_DISTANCE:
          self.reset('TURN_SPEED_BUDGET_EXPIRED', latch=True)
          return None
      if model.frameId == self.frame:
        if now-self.frame_time > .15:
          self.reset('MODEL_FRAME_STALE')
          return None
      else:
        self.frame = model.frameId
        self.frame_time = now
        self.frames += 1
      profile = turn_geometry(model, direction, continuing=self.identity is not None)
      if profile is None:
        self.evidence_since = None
        self.frames = 0
        self.ceiling = self.limit_time = None
        self.diagnostic = dict(reason='TURN_PATH_UNAVAILABLE', active=False, braking_only=True,
                               driver_action_required=self.identity is not None)
        return None
      if self.evidence_since is None:
        self.evidence_since = now
      if self.identity is None:
        if (cs.steeringPressed and not driver_acquisition) or self.frames < 6 or now-self.evidence_since < .25:
          self.diagnostic = dict(reason='TURN_PATH_DWELL', active=False, braking_only=True)
          return None
        if driver_acquisition:
          self.driver_sequence += 1
          self.identity = -self.driver_sequence
        else:
          self.identity = plan['id']
        self.direction, self.since = direction, now
      requested = abs(float(model.action.desiredCurvature))
      current_curvature = max(actual_curvature, requested)
      if not finite(requested) or not 0 <= current_curvature <= .25:
        self.reset('CURRENT_CURVATURE_UNAVAILABLE')
        return None
      if current_curvature >= .008:
        profile = [[0., current_curvature]]+profile
      if now-self.since > self.MAX_SECONDS or self.distance > self.MAX_DISTANCE:
        self.reset('TURN_SPEED_BUDGET_EXPIRED', latch=True)
        return None
      # Keep the same bounded profile contract after including current demand.
      if len(profile) > 12:
        profile = [[profile[0][0], max(profile[0][1], profile[1][1])]]+profile[2:]
      target = profile_target(profile, lateral_accel, preferred_decel, cruise)
      # Do not loosen any currently valid pre-existing shared path ceiling.
      if plan.get('acquired') is True:
        shared_target = profile_target(plan.get('profile'),lateral_accel,preferred_decel,cruise)
        if shared_target is not None:
          target = min(target,shared_target) if target is not None else shared_target
      if target is None:
        self.reset('INVALID_SPEED_PROFILE')
        return None
      a_ego = getattr(cs, 'aEgo', None)
      if not finite(a_ego):
        self.reset('ACCELERATION_UNAVAILABLE')
        return None
      required = 0.
      feasible = True
      for distance, k in profile:
        corner_speed = math.sqrt(lateral_accel/k)
        required = max(required, max(0., cs.vEgo**2-corner_speed**2)/(2*max(.5, distance)))
        needed = slowing_distance(cs.vEgo, corner_speed, a_ego, preferred_decel, self.BRAKE_JERK)
        feasible &= needed is not None and needed <= distance
      self.result = dict(version=1, id=self.identity, direction=direction, producer_mono=now,
                         frame_id=model.frameId, target_mps=target,
                         required_decel=required, brake_budget=preferred_decel,
                         driver_action_required=not feasible,
                         driver_lateral_acquisition=self.identity < 0,
                         steering_owner='DRIVER' if cs.steeringPressed or steering_yield else 'NAP',
                         source='FRESH_MODEL_GEOMETRY', braking_only=True)
      self.diagnostic = dict(self.result, active=True,
                             reason='TURN_SLOWDOWN_INFEASIBLE' if not feasible else 'TURN_SPEED_ENVELOPE')
      return self.result
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      self.reset('TURN_SPEED_INPUT_UNAVAILABLE')
      return None

  def limit(self, base, speed, now):
    result = self.result
    if (result is None or not all(finite(v) for v in (base, speed, now))
        or not 0 <= now-result['producer_mono'] <= .15):
      self.ceiling = self.limit_time = None
      return base
    if speed <= result['target_mps']:
      self.ceiling = self.limit_time = None
      return base
    budget = result['brake_budget']
    demand = -min(budget, result['required_decel'])
    dt = .05 if self.limit_time is None else now-self.limit_time
    if not 0 < dt <= .15:
      self.ceiling = self.limit_time = None
      return base
    previous = max(base, -budget) if self.ceiling is None else max(-budget,self.ceiling)
    change = demand-previous
    self.ceiling = previous+max(-self.BRAKE_JERK*dt, min(self.RELEASE_JERK*dt, change))
    self.limit_time = now
    self.diagnostic['accel_ceiling'] = self.ceiling
    return min(base, self.ceiling)


def feedback(diagnostic, *, now, model_frame, long_active, gas, brake, should_stop):
  """Use actual speed-consumer evidence rather than general engagement alone."""
  if (not isinstance(diagnostic, dict) or diagnostic.get('version') != 1
      or diagnostic.get('requested') is not True
      or not finite(diagnostic.get('producer_mono'))
      or not 0 <= now-diagnostic['producer_mono'] <= .15
      or type(diagnostic.get('frame_id')) is not int
      or abs(diagnostic['frame_id']-model_frame) > 2):
    return None
  if brake or should_stop:
    return 'Turn selected; stop/brake has priority', diagnostic.get('target_mps')
  if gas or not long_active:
    return 'Turn selected; speed: driver', diagnostic.get('target_mps')
  if diagnostic.get('active') is not True:
    return 'Turn speed unavailable; driver control needed', None
  if diagnostic.get('driver_action_required'):
    return 'Turn slowdown insufficient; driver control needed', diagnostic.get('target_mps')
  return ('Steering: '+str(diagnostic.get('steering_owner', 'DRIVER')).lower()
          +'; turn-speed braking: NAP'), diagnostic.get('target_mps')
