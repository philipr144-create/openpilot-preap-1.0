"""Optional bounded tracking of the model's existing low-speed turn request.

This is not a lane/curb planner. No turn authorization, direction, speed or
steering limits are created here. All downstream vehicle limits still apply.
"""
import math
from openpilot.selfdrive.controls.lib.turn_clearance_review import _curve, _signed_distance

KEY = 'NAPDynamicTurnTracking'


def read_enabled(params):
  try:
    return params.get_bool(KEY)
  except Exception:
    return False


def _clip(value, low, high):
  return max(low, min(high, value))


class DynamicTurnTracking:
  MAX_FRACTION = .20
  MAX_JERK = .60  # slew of additional lateral acceleration, m/s^3
  GAIN = .50

  def __init__(self):
    self.reset('off')

  def reset(self, reason):
    self.extra_accel = 0.
    self.identity = None
    self.frame = None
    self.frame_age = 0.
    self.reason = reason
    self.confidence = 0.
    return 0.

  def _veto(self, model, extra_accel):
    """Soft observation veto: never reduce an already-small detected gap.

    Checks two future centre-path stations, not a verified swept-body corridor.
    Low-confidence observations reduce authority elsewhere instead of being
    misrepresented as a verified boundary.
    """
    if self.confidence < .60 or abs(extra_accel) < 1e-9:
      return False
    try:
      path=_curve(model.position);left=_curve(model.laneLines[1]);right=_curve(model.laneLines[2])
      if path is None or left is None or right is None:return True
      ts=list(model.position.t);yaw=list(model.orientation.z)
      if len(ts)!=len(path) or len(yaw)!=len(path):return True
      for horizon in (.8,1.1):
        i=min(range(len(ts)),key=lambda i:abs(ts[i]-horizon))
        if abs(ts[i]-horizon)>.25 or not math.isfinite(yaw[i]):return True
        p=path[i];normal=(-math.sin(yaw[i]),math.cos(yaw[i]))
        shift=.5*extra_accel*ts[i]**2
        q=(p[0]+normal[0]*shift,p[1]+normal[1]*shift)
        dl,dr=_signed_distance(p,left),_signed_distance(p,right)
        ql,qr=_signed_distance(q,left),_signed_distance(q,right)
        if any(v is None for v in (dl,dr,ql,qr)):return True
        before,after=min(dl,-dr),min(ql,-qr)
        if after<1.25 and after<before-.01:return True
      return False
    except (AttributeError,IndexError,TypeError,ValueError,OverflowError):
      return True

  def update(self, base, actual, speed, model, plan, *, enabled, active,
             healthy, overriding, now, dt=.01):
    """Return a bounded curvature; off/ineligible returns base exactly."""
    if not enabled:
      self.reset('off');return base
    if (not active or not healthy or overriding
        or not all(math.isfinite(v) for v in (base,actual,speed,now,dt))
        or not 0<dt<=.1 or not 3*.44704<=speed<25*.44704):
      self.reset('control/driver/speed gate');return base
    if (not isinstance(plan,dict) or plan.get('version')!=1
        or type(plan.get('id')) is not int or type(plan.get('direction')) is not int or plan.get('direction') not in (1,2)
        or plan.get('phase') not in ('APPROACH','TURN','EXIT')
        or plan.get('acquired') is not True or plan.get('geometry_status')!='CURRENT'
        or type(plan.get('producer_mono')) not in (int,float)
        or not 0<=now-plan['producer_mono']<=.15
        or type(plan.get('frame_id')) is not int or type(getattr(model,'frameId',None)) is not int
        or abs(plan['frame_id']-model.frameId)>2):
      self.reset('turn contract gate');return base
    sign=-1 if plan['direction']==1 else 1
    try:
      raw=float(model.action.desiredCurvature);probs=list(model.laneLineProbs)
      path=_curve(model.position)
      if (not math.isfinite(raw) or raw*sign<.004 or base*sign<.004
          or actual*sign<-.005 or path is None or len(probs)<3
          or not all(math.isfinite(p) and 0<=p<=1 for p in probs)
          or str(model.meta.laneChangeState)!='off'):
        self.reset('model direction/geometry gate');return base
    except (AttributeError,TypeError,ValueError,OverflowError):
      self.reset('model unavailable');return base
    identity=(plan['id'],plan['direction'],plan.get('owner'),plan.get('owner_key'))
    if identity!=self.identity:
      self.reset('new turn');self.identity=identity
    frame=model.frameId
    if self.frame is not None and frame<self.frame:
      self.extra_accel=0.;self.reason='out of order';return base
    self.frame_age=0. if frame!=self.frame else self.frame_age+dt
    self.frame=frame
    if self.frame_age>.15:
      self.extra_accel=0.;self.reason='stale model';return base
    self.confidence=min(probs[1:3])
    # Some tracking authority remains when markings disappear at intersections;
    # never invent an obstacle-free corridor from this confidence weighting.
    cap=.15+.20*self.confidence
    relative_cap=self.MAX_FRACTION*abs(base)*speed**2
    bound=min(cap,relative_cap)
    target=_clip(self.GAIN*(base-actual)*speed**2,-bound,bound)
    if self._veto(model,target):
      # Immediate removal is allowed; ordinary curvature/actuator limiters remain.
      self.extra_accel=0.;self.reason='observed boundary veto';return base
    self.extra_accel+=_clip(target-self.extra_accel,-self.MAX_JERK*dt,self.MAX_JERK*dt)
    self.extra_accel=_clip(self.extra_accel,-bound,bound)
    output=base+self.extra_accel/speed**2
    self.reason='tracking' if abs(self.extra_accel)>1e-8 else 'matched'
    return output
