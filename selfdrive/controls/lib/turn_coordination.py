"""Experimental consumers of one city-turn geometry and speed owner.

No engagement, stop-release, CAN, Panda or steering-limit changes. The caller
must retain its existing obstacle, stop, driver and freshness gates.
"""
import math

from openpilot.selfdrive.controls.lib.city_turn_plan import path_constraints, paired_turn_plan, profile_target
from openpilot.selfdrive.controls.lib.turn_propulsion import TurnPropulsionPlan

KEY = 'NAPCityTurnCoordination'


def enabled(params):
  try:
    value = params.get(KEY)
    return value is True or type(value) in (bytes, str) and value in (b'1', '1')
  except Exception:
    return False


def spatial_preview(model, sign):
  """Qualified <=25 m preview for intent acquisition, NEVER a steering seed.

  Instantaneous model curvature may still be road alignment before entry;
  it does not veto future-path recognition. Existing near-steering evidence
  and the caller's wrong-way propulsion veto remain independent.
  Use the full supplied model path without inventing missing geometry. Keep
  the original 3-second checks for actuator-side steering commitment.
  """
  try:
    xs, ys, ts, yaw = (list(model.position.x), list(model.position.y),
                       list(model.position.t), list(model.orientation.z))
    raw = float(model.action.desiredCurvature)
    if (sign not in (-1, 1) or not 3 <= len(xs) <= 64 or not len(xs) == len(ys) == len(ts) == len(yaw)
        or not all(type(v) in (int, float) and math.isfinite(v) for v in (*xs, *ys, *ts, *yaw, raw))
        or any(b <= a for a, b in zip(ts, ts[1:]))):
      return None
    distance = 0.
    candidates = []
    for i in range(1, len(xs)):
      step = math.hypot(xs[i]-xs[i-1], ys[i]-ys[i-1])
      if step > 40.:
        return None
      distance += step
      if distance > 25.:
        break
      if distance >= 3. and ts[i] > 3.:
        heading, offset = sign*(yaw[i]-yaw[0]), sign*(ys[i]-ys[0])
        if (math.radians(10) <= heading <= math.radians(120) and offset >= .60
            and all(sign*(y-yaw[0]) >= -.05 for y in yaw[:i+1])):
          prefix = path_constraints(xs[:i+1], ys[:i+1])
          if prefix is not None and any(k >= .008 for _, k in prefix):
            candidates.append((heading, distance))
    if not candidates:
      return None
    return True, candidates[0][0], sign*raw
  except (AttributeError, TypeError, ValueError, OverflowError):
    return None



def preparation_cap(plan, speed):
  """Acceleration ceiling for a qualified short approach, not a turn speed.

  At most .35 m/s², fading in/out at .4 m/s³ over a <=2 s window. This can
  lower speed by less than 1 mph; geometry must supply the actual corner plan.
  """
  if (not isinstance(plan,dict) or plan.get('coordination_version')!=1
      or plan.get('phase')!='ACQUIRE' or plan.get('acquired') is not False
      or plan.get('conditioning') is not True or plan.get('profile') is not None):
    return None
  prep=plan.get('approach_prepare')
  if not isinstance(prep,dict) or type(prep.get('version')) is not int or prep['version']!=1:
    return None
  elapsed,distance,entry=prep.get('elapsed_s'),prep.get('distance_m'),prep.get('entry_speed_mps')
  if (not all(type(v) in (int,float) and math.isfinite(v) for v in (speed,elapsed,distance,entry))
      or not 5*.44704<entry<=25*.44704 or not 5*.44704<speed<=26*.44704
      or not 0<=elapsed<=2. or not 0<=distance<=25.):
    return None
  maximum=min(.35,.04*speed)
  return -max(0.,min(maximum,.4*elapsed,.4*(2.-elapsed)))

def guidance(decision, model, now, *, lateral_accel, decel, long_active, gas, brake, steering, should_stop):
  """Advisory ceiling survives driver throttle; no new control authority."""
  if steering:
    return None
  plan = paired_turn_plan(decision, model, now)
  if plan is None or plan.get('coordination_version') != 1:
    raw=decision.get('city_turn_plan') if isinstance(decision,dict) else None
    if (isinstance(raw,dict) and raw.get('coordination_version')==1
        and raw.get('phase')=='ABORT' and raw.get('reason')=='ROLLING_PREVIEW_NO_PATH'
        and type(raw.get('producer_mono')) in (int,float) and math.isfinite(raw['producer_mono'])
        and 0<=now-raw['producer_mono']<=.15
        and type(raw.get('frame_id')) is int and type(getattr(model,'frameId',None)) is int
        and abs(raw['frame_id']-model.frameId)<=2):
      return 'No turn path; driver control needed', None
    return None
  if plan.get('approach_prepare') is not None:
    if should_stop or brake:
      return 'Turn selected; holding stop', None
    return ('Preparing turn; speed: '+('driver' if gas or not long_active else 'NAP')), None
  if plan.get('acquired') is not True:
    return 'Turn selected; acquiring path', None
  ceiling = profile_target(plan.get('profile'), lateral_accel, decel, 40*.44704)
  if ceiling is None:
    return 'Turn path unavailable', None
  if should_stop or brake:
    text = 'Turn ready; holding stop'
  else:
    text = 'Turn ready; speed: ' + ('driver' if gas or not long_active else 'NAP')
  return text, ceiling


class CoordinatedTurnPropulsion(TurnPropulsionPlan):
  """Bounded approach preparation and speed feedback from one shared plan.

  Reuses existing comfort and jerk limits. Never creates a target from steering
  angle, adds a minimum launch floor, clears a stop or takes speed from driver.
  """
  def __init__(self):
    super().__init__()
    self.identity = None

  def update(self, base, *, shared_plan=None, model=None, **kw):
    now = kw['now']
    plan = paired_turn_plan({'city_turn_plan':shared_plan}, model, now)
    cap=preparation_cap(plan,kw['speed'])
    if cap is not None:
      values=[base]+[kw[k] for k in ('now','upper_accel','actual_curvature','mpc_accel','model_accel')]
      if (not kw['ready'] or kw['blocked']
          or not all(type(v) in (int,float) and math.isfinite(v) for v in values)):
        self.reset('NO_SHARED_SPEED_AUTHORITY')
        return base
      # Only remove acceleration, preserving every stronger normal brake request.
      # The ordinary caller still owns all stops, leads, pedals and engagement.
      identity=('prepare',plan.get('owner'),plan.get('owner_key'),plan['id'],plan['direction'])
      dt=.05 if self.last_time is None else now-self.last_time
      if identity!=self.identity or not 0<dt<=.15:
        self.reset('PREPARATION_START')
        self.identity=identity
        previous=max(base,cap)
        dt=.05
      else:
        previous=self.accel
      ceiling=previous+max(-.4*dt,min(.4*dt,cap-previous))
      self.accel=ceiling
      self.last_time=now
      self.upper=ceiling
      request=min(base,ceiling)
      self.diagnostic={'reason':'TURN_APPROACH_PREPARE','supporting':False,
        'preparing':True,'upper_accel':ceiling,'request_accel':request,
        'base_accel':base,'shared_plan_id':plan['id'],'coordination_active':True}
      return request
    owned = (plan is not None and plan.get('acquired') is True
             and plan.get('geometry_status') == 'CURRENT'
             and plan.get('phase') in ('APPROACH','TURN','EXIT')
             and isinstance(plan.get('profile'), list) and bool(plan['profile'])
             and profile_target(plan['profile'],1.,1.,1.) is not None)
    identity = ((plan.get('owner'), plan.get('owner_key'), plan.get('id'), plan.get('direction'))
                if owned else None)
    if identity != self.identity:
      self.reset('PLAN_CHANGED')
      self.identity = identity
    # The pre-existing caller's ready/blocked gates are necessary, not sufficient.
    if not owned or not kw['ready'] or kw['blocked']:
      self.reset('NO_SHARED_SPEED_AUTHORITY')
      return base
    values = [base]+[kw[k] for k in ('speed','target','actual_curvature','mpc_accel','model_accel','upper_accel','now')]
    if not all(type(v) in (int,float) and math.isfinite(v) for v in values):
      self.reset('INPUT_UNAVAILABLE')
      return base
    speed, target = kw['speed'], kw['target']
    if (not 0. <= speed <= 25*.44704 or target <= 0 or kw['actual_curvature'] < 0
        or base < self.WEAK_COAST_MIN or kw['model_accel'] < self.WEAK_COAST_MIN or kw['mpc_accel'] <= 0):
      self.reset('BRAKING_OR_NO_MPC_PERMISSION')
      return base
    dt = .05 if self.last_time is None else now-self.last_time
    if not 0 < dt <= .15:
      self.reset('STALE_TIMESTEP')
      return base
    previous = base if self.last_time is None else max(base,self.accel)
    self.last_time = now
    lateral = speed*speed*kw['actual_curvature']
    remaining = math.sqrt(max(0.,self.TOTAL_COMFORT_ACCEL**2-lateral**2))
    upper = max(0.,min(self.MAX_ACCEL,kw['upper_accel'],kw['mpc_accel'],remaining,max(0.,target-speed)/dt))
    # No PI integrator and no angle-dependent acceleration floor. Ramp only
    # the additional support; stronger normal acceleration remains caller-owned.
    desired = min(upper,max(0.,self.KP*(target-speed)))
    self.accel = min(desired,previous+self.POSITIVE_JERK*dt)
    self.upper = upper
    request = min(upper,max(base,self.accel))
    self.diagnostic = {'reason':'COORDINATED_TURN_SPEED','supporting':request>max(0.,base),
      'target_mps':target,'speed_error_mps':target-speed,'upper_accel':upper,
      'request_accel':request,'base_accel':base,'lateral_accel':lateral,
      'shared_plan_id':plan['id'],'coordination_active':True}
    return request
