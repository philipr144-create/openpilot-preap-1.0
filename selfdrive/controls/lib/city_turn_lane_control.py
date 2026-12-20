"""Geometry-conditioned, bounded city-turn steering overlay.

This is not collision avoidance. The model's reported lane/edge curves are
observations, not physical infrastructure or verified legal lanes. The
unified maneuver owner remains authoritative. No new engagement, speed,
actuator limits, or turn-initiation authority.
"""
import math
import json
import time
import numpy as np
from openpilot.selfdrive.controls.lib import city_turn_geometry_review as g

# Review limits, not new actuator authority. The offset is evaluated in the
# observed model corridor and the correction is only a fraction of baseline.
MAX_LANE_SHIFT_M = .35
MAX_DELTA_K = .0015
MAX_DELTA_ACCEL = .12
MAX_RELATIVE_DELTA = .05
DELTA_RATE = .003
MIN_PROGRESS_DEG = 25.
MAX_SPEED = 8.
REFERENCE_RANGE = (0., 2.960)  # hypothesis: model origin somewhere between axles
MAX_WORK_TIME = .10
MAX_RESULT_AGE = .15
CANDIDATE_PATH = '/dev/shm/nap_city_turn_geometry_candidate.json' 
MIN_EVIDENCE_FRAMES = 3


def _candidate(poses,offset):
  ds=g.chain(poses)
  if ds[-1]<8.:return None
  # Start at the same position and heading; gradually converge over 8 m.
  points=[g.add(p.p,g.mul(g.normal(p.yaw),offset*g.smooth(min(s/8.,1.)))) for p,s in zip(poses,ds)]
  out=[poses[0]]
  for i in range(1,len(poses)):
    d=g.sub(points[min(i+1,len(poses)-1)],points[i-1])
    if g.norm(d)<.02:return None
    yaw=math.atan2(d[1],d[0])
    if abs(g.wrap(yaw-poses[i].yaw))>math.radians(10.):return None
    out.append(g.Pose(points[i],yaw))
  return out


def _local_projection(path,length):
  ds=g.chain(path);pose=g.sample_at(path,ds,min(length,ds[-1]))
  offset=g.sub(pose.p,path[0].p)
  x=g.dot(offset,g.unit(path[0].yaw));y=g.dot(offset,g.normal(path[0].yaw))
  if x<2. or x*x+y*y<4.:return None
  return 2.*y/(x*x+y*y)


def _rect_fits(path,boundaries,*,reference=REFERENCE_RANGE,terminal=False):
  """Vectorized conservative buffered rectangles over model poses.

  Union over possible rear-axle references in the supplied interval.
  Poses are distance/yaw densified; pad bounds every interpolated position.
  Require both edge observations at each pose's rear, middle, and front,
  correct side and no edge segment intersecting the buffered rectangles.
  This tests supplied model geometry, never actual physical clearance.
  """
  if len(boundaries)!=2 or any(ln is None or std is None for ln,std in boundaries):return False
  f=g.VehicleFootprint();rlo,rhi=reference
  if not 0<=rlo<=rhi<=f.wheelbase_m:return False
  dense=g.densify(path)
  if len(dense)>220 or len(dense)<2:return False
  if terminal:
    ds=g.chain(dense);dense=[p for p,s in zip(dense,ds) if s>=ds[-1]-2.5]
  if len(dense)<2:return False
  xy=np.array([p.p for p in dense],dtype=float)
  yaw=np.array([p.yaw for p in dense])
  t=np.column_stack((np.cos(yaw),np.sin(yaw)));n=np.column_stack((-t[:,1],t[:,0]))
  # Each interpolated body rectangle is covered by one nearby inflated
  # sampled rectangle for the specified linear translation/yaw interpolation.
  radius=math.hypot(max(f.front-rlo,f.rear_overhang_m+rhi),f.half_width)
  pad=.15+max(std for _,std in boundaries)+g.MAX_POSE_STEP_M/2+radius*g.MAX_YAW_STEP/2
  rear=-f.rear_overhang_m-rhi-pad;front=f.front-rlo+pad;half=f.half_width+pad
  stations=np.array([rear,0.,front])[None,:,None]
  for i,(ln,_) in enumerate(boundaries):
    line=np.array(ln,dtype=float)
    if len(line)<2 or len(line)>128 or not np.isfinite(line).all():return False
    rel=line[None,:,:]-xy[:,None,:]
    px=np.einsum('nki,ni->nk',rel,t);py=np.einsum('nki,ni->nk',rel,n)
    ax,bx=px[:,:-1],px[:,1:];ay,by=py[:,:-1],py[:,1:]
    dx=bx-ax;dy=by-ay
    # Reject ambiguous/unobserved intersections of transverse stations.
    with np.errstate(divide='ignore',invalid='ignore'):
      u=(stations-ax[:,None,:])/dx[:,None,:]
      valid=(abs(dx[:,None,:])>1e-6)&(u>=-1e-8)&(u<=1+1e-8)
      vals=ay[:,None,:]+u*dy[:,None,:]
    lo=np.min(np.where(valid,vals,np.inf),axis=2)
    hi=np.max(np.where(valid,vals,-np.inf),axis=2)
    if not (np.isfinite(lo).all() and np.isfinite(hi).all() and np.all(hi-lo<=.05)):return False
    if i==0 and np.any(hi>=-half):return False
    if i==1 and np.any(lo<=half):return False
    # Liang-Barsky segment vs expanded axis-aligned rectangle, per pose.
    lower=np.zeros_like(dx);upper=np.ones_like(dx);ok=np.ones_like(dx,dtype=bool)
    for a,d,l,h in ((ax,dx,rear,front),(ay,dy,-half,half)):
      parallel=np.abs(d)<1e-10
      ok &= ~parallel | ((a>=l)&(a<=h))
      with np.errstate(divide='ignore',invalid='ignore'):
        u1=(l-a)/d;u2=(h-a)/d
      lower=np.maximum(lower,np.where(parallel,-np.inf,np.minimum(u1,u2)))
      upper=np.minimum(upper,np.where(parallel,np.inf,np.maximum(u1,u2)))
    if np.any(ok & (lower<=upper)):return False
  return True


def geometry_target(model,direction,progress,speed,*,reference=REFERENCE_RANGE):
  """Return a candidate curvature delta, zero unless robust observed fit.

  Strict lane pair only. Weak markings and one-sided edges do not steer.
  This function is deterministic apart from its caller's wall-time watchdog.
  """
  if direction not in (1,2) or not g.finite(speed) or not .3<speed<=MAX_SPEED or not g.finite(progress) or progress<MIN_PROGRESS_DEG:
    return 0.,'NOT_LATE_TURN'
  lines=g.reliable_lines(model)
  edges=g.road_edges(model)
  if len(lines)<2 or any(ln is None for ln,_ in edges):return 0.,'NO_RELIABLE_CORRIDOR'
  poses=g.model_path(model,0.)
  if poses is None:return 0.,'NO_MODEL_PATH'
  lane=g.destination_lane(poses,model,direction,progress,adaptive=True)
  if lane['status']!='LANE_HYPOTHESIS':return 0.,lane['status']
  h=lane['selected'];offset=max(-MAX_LANE_SHIFT_M,min(MAX_LANE_SHIFT_M,h['center_offset_m']))
  if abs(offset)<.05:return 0.,'CENTERED'
  alt=_candidate(poses,offset)
  if alt is None:return 0.,'NO_FEASIBLE_HYPOTHESIS'
  lane_bounds=[(lines[i][0],lines[i][2]) for i in h['pair']]
  # Both the baseline and selected path must fit observed road edges.
  # Candidate must additionally fit the whole buffered exit-lane footprint.
  if not _rect_fits(poses,edges,reference=reference):return 0.,'BASELINE_CORRIDOR_UNRESOLVED'
  if not _rect_fits(alt,edges,reference=reference):return 0.,'CANDIDATE_CORRIDOR_UNRESOLVED'
  if not _rect_fits(alt,lane_bounds,reference=reference,terminal=True):return 0.,'EXIT_FOOTPRINT_UNRESOLVED'
  lookahead=max(4.,min(6.,speed*1.2))
  base=_local_projection(poses,lookahead);candidate=_local_projection(alt,lookahead)
  if base is None or candidate is None:return 0.,'NO_NEAR_PATH'
  delta=candidate-base
  if not g.finite(delta) or delta*offset<=0.:return 0.,'CORRECTION_INCONSISTENT'
  return max(-MAX_DELTA_K,min(MAX_DELTA_K,delta)),'OBSERVED_LANE_CANDIDATE'


def current_observations(model):
  """Cheap current-frame withdrawal gate; no expensive geometry inside controls."""
  try:
    probs=list(model.laneLineProbs);stds=list(model.laneLineStds);edge=list(model.roadEdgeStds)
    return (len(probs)==len(stds)==4 and len(edge)==2
            and sum(g.finite(p) and g.finite(s) and .65<=p<=1. and 0<=s<=.55
                    for p,s in zip(probs,stds))>=2
            and all(g.finite(s) and 0<=s<=.75 for s in edge))
  except (AttributeError,TypeError,ValueError):return False


def candidate_for_plan(model,plan,speed,now,*,clock=time.monotonic):
  """Run only in the lower-priority geometry worker; no maneuver ownership."""
  x=plan.get('execution',{})
  d=plan.get('direction');progress=plan.get('measured_heading_deg')
  if (plan.get('owner')!='driver' or type(plan.get('id')) is not int or d not in (1,2)
      or x.get('state')!='TURN' or x.get('cue') is not True or x.get('model_owned') is not True
      or x.get('direction_guard') is not True or not current_observations(model)
      or type(x.get('source_frame')) is not int or abs(model.frameId-x['source_frame'])>1):
    return None
  start=clock()
  delta,reason=geometry_target(model,d,progress,speed)
  finish=clock()
  if finish-start>MAX_WORK_TIME or finish-now>MAX_RESULT_AGE:return None
  return dict(version=1,frame=model.frameId,observed_mono=now,computed_mono=finish,
              id=plan['id'],direction=d,controller=x.get('controller'),delta=delta,
              speed=speed,raw=float(model.action.desiredCurvature),reason=reason)


def read_candidate():
  try:
    with open(CANDIDATE_PATH) as f:raw=f.read(2049)
    if len(raw)>2048:return None
    value=json.loads(raw)
    return value if isinstance(value,dict) else None
  except (OSError,ValueError,TypeError):return None


class LaneGeometryCorrection:
  """Same unified executor consumes fresh asynchronous evidence only.

  The worker is stateless. Its correction is not a grant of authority; the
  unified executor and ordinary downstream limits decide each control tick.
  """
  def __init__(self,reader=read_candidate):self.reader=reader;self.reset()
  def reset(self):
    self.frame=None;self.when=None;self.result_frame=None;self.target=0.;self.applied=0.;self.count=0
    self.reason='OFF'
  def update(self,model,plan,speed,curvature,now,dt,*,allowed):
    direction=plan.get('direction');progress=plan.get('measured_heading_deg')
    sign=-1. if direction==1 else 1.
    if (not allowed or not g.finite(curvature) or sign*curvature<=0. or not g.finite(speed)
        or not .3<speed<=MAX_SPEED or not g.finite(progress) or progress<MIN_PROGRESS_DEG
        or not current_observations(model)):
      self.reset();return curvature
    frame=getattr(model,'frameId',None)
    if type(frame) is not int or (self.frame is not None and frame<self.frame):
      self.reset();return curvature
    if frame!=self.frame:
      self.frame=frame
      v=self.reader()
      x=plan.get('execution',{})
      valid=(isinstance(v,dict) and v.get('version')==1 and v.get('id')==plan.get('id')
           and v.get('direction')==direction and v.get('controller')==x.get('controller')
           and type(v.get('frame')) is int and 0<=frame-v['frame']<=2
           and all(g.finite(v.get(a)) for a in ('observed_mono','computed_mono','delta','speed','raw'))
           and 0<=now-v['computed_mono']<=MAX_RESULT_AGE
           and 0<=v['computed_mono']-v['observed_mono']<=MAX_RESULT_AGE
           and 0<=now-v['observed_mono']<=MAX_RESULT_AGE
           and abs(speed-v['speed'])<=1.
           and sign*v['raw']>0. and abs(curvature-v['raw'])<=max(.003,.15*abs(curvature))
           and v.get('reason')=='OBSERVED_LANE_CANDIDATE'
           and 0<abs(v['delta'])<=MAX_DELTA_K)
      if not valid:
        self.target=0.;self.applied=0.;self.count=0;self.reason='NO_FRESH_CORRIDOR';return curvature
      if v['frame']!=self.result_frame:
        if self.result_frame is not None and not 0<v['frame']-self.result_frame<=4:self.count=0
        self.count=self.count+1 if self.target==0. or self.target*v['delta']>0. else 1
        self.result_frame=v['frame']
      self.target=v['delta'];self.when=v['observed_mono'];self.reason=v['reason']
    if not self.target or self.count<MIN_EVIDENCE_FRAMES or not 0<=now-self.when<=MAX_RESULT_AGE:
      self.applied=0.;return curvature
    cap=min(MAX_DELTA_K,MAX_RELATIVE_DELTA*abs(curvature),MAX_DELTA_ACCEL/speed**2)
    target=max(-cap,min(cap,self.target))
    if abs(curvature+target)>max(abs(curvature),1.5/speed**2):target=0.
    step=DELTA_RATE*max(0.,min(dt,.05))
    self.applied=max(-cap,min(cap,self.applied+max(-step,min(step,target-self.applied))))
    out=curvature+self.applied
    if sign*out<0. or abs(out)>max(abs(curvature),1.5/speed**2):
      self.applied=0.;return curvature
    return out
