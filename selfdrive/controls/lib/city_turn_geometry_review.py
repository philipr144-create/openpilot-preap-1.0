"""Offline/shadow destination-lane and full-body swept-footprint review.

NO actuator output, collision avoidance, lane permission, or live-control
authority. All geometry is conditional on a predicted model frame, not a
surveyed road. Call only in an isolated replay/analysis worker, not modeld or
controlsd. Vehicle-frame reference must be independently measured before
treating these estimates as geometrically meaningful for a physical vehicle.
"""
from dataclasses import dataclass
import math
from statistics import median

MAX_DISTANCE_M = 35.
MAX_TIME_S = 6.
LANE_MIN_PROB = .65
LANE_MAX_STD = .55
EDGE_MAX_STD = .75
MIN_LANE_WIDTH_M = 2.5
MAX_LANE_WIDTH_M = 4.8
EXIT_MIN_STRAIGHT_M = 6.
REVIEW_MARGIN_M = .15
MAX_POSE_STEP_M = .40
MAX_YAW_STEP = math.radians(3.)

def finite(x):
  return type(x) in (float,int) and math.isfinite(x)

def field(o,k,default=None):
  return o.get(k,default) if isinstance(o,dict) else getattr(o,k,default)

def add(a,b):return (a[0]+b[0],a[1]+b[1])
def sub(a,b):return (a[0]-b[0],a[1]-b[1])
def mul(a,k):return (a[0]*k,a[1]*k)
def dot(a,b):return a[0]*b[0]+a[1]*b[1]
def cross(a,b):return a[0]*b[1]-a[1]*b[0]
def norm(a):return math.hypot(*a)
def unit(yaw):return (math.cos(yaw),math.sin(yaw))
def normal(yaw):return (-math.sin(yaw),math.cos(yaw))
def wrap(x):return math.atan2(math.sin(x),math.cos(x))
def interp(a,b,u):return add(a,mul(sub(b,a),u))
def smooth(u):return u*u*u*(10+u*(-15+6*u))
def rnd(v):return None if v is None else round(v,4)

@dataclass(frozen=True)
class VehicleFootprint:
  # Tesla Model S 2012-2020 owner's manual dimensions. Conservative rectangular
  # envelope uses mirror width at every longitudinal station, not a body CAD.
  wheelbase_m:float=2.960
  width_m:float=2.189
  front_overhang_m:float=.929
  rear_overhang_m:float=1.081
  front_track_m:float=1.662
  rear_track_m:float=1.700

  def __post_init__(self):
    if (not all(finite(v) and .1<v<10. for v in (self.wheelbase_m,self.width_m,
        self.front_overhang_m,self.rear_overhang_m,self.front_track_m,self.rear_track_m))
        or max(self.front_track_m,self.rear_track_m)>=self.width_m):
      raise ValueError('invalid vehicle dimensions')

  @property
  def half_width(self):return self.width_m/2.
  @property
  def front(self):return self.wheelbase_m+self.front_overhang_m
  @property
  def corner_radius(self):return math.hypot(max(self.front,self.rear_overhang_m),self.half_width)

  def corners(self,pose,pad=0.):
    return [local_point(pose,x,y) for x,y in
      ((-self.rear_overhang_m-pad,-self.half_width-pad),
       (self.front+pad,-self.half_width-pad),
       (self.front+pad,self.half_width+pad),
       (-self.rear_overhang_m-pad,self.half_width+pad))]

  def wheels(self,pose):
    return {name:local_point(pose,x,y) for name,x,y in
      (('rear_left',0.,-self.rear_track_m/2),('rear_right',0.,self.rear_track_m/2),
       ('front_left',self.wheelbase_m,-self.front_track_m/2),
       ('front_right',self.wheelbase_m,self.front_track_m/2))}

@dataclass(frozen=True)
class Pose:
  p:tuple
  yaw:float

def local_point(pose,x,y):
  return add(pose.p,add(mul(unit(pose.yaw),x),mul(normal(pose.yaw),y)))

def polyline(o):
  try:
    xs,ys=list(field(o,'x')),list(field(o,'y'))
    if not 2<=len(xs)==len(ys)<=128 or not all(finite(v) for v in xs+ys):return None
    pts=[(float(x),float(y)) for x,y in zip(xs,ys)]
    if any(norm(sub(b,a))>12. for a,b in zip(pts,pts[1:])):return None
    return pts if any(norm(sub(b,a))>.05 for a,b in zip(pts,pts[1:])) else None
  except (TypeError,ValueError,AttributeError):return None

def model_path(model,reference_to_rear):
  """Interpolate observed ref-point/yaw trajectory, shifting to assumed rear axle.

  The actual model reference has not been measured on this installation.
  Rear axle transform is a hypothesis for shadow review, never a calibration.
  """
  pos=field(model,'position');orient=field(model,'orientation')
  pts=polyline(pos)
  try:ts=list(field(pos,'t'));ys=list(field(orient,'z'))
  except (TypeError,ValueError):return None
  if (pts is None or not len(pts)==len(ts)==len(ys)
      or not all(finite(v) for v in ts+ys) or abs(ts[0])>.001
      or any(b<=a for a,b in zip(ts,ts[1:])) or not finite(reference_to_rear)
      or not 0.<=reference_to_rear<=4.):return None
  first=Pose(sub(pts[0],mul(unit(ys[0]),reference_to_rear)),ys[0])
  poses=[first];distance=0.
  for i in range(1,len(pts)):
    step=norm(sub(pts[i],pts[i-1]))
    if ts[i]>MAX_TIME_S or distance+step>MAX_DISTANCE_M:
      # Clip to observed segment; never extrapolate beyond supplied model points.
      ratio=min(1.,max(0.,(MAX_TIME_S-ts[i-1])/(ts[i]-ts[i-1])),
                max(0.,(MAX_DISTANCE_M-distance)/step) if step>1e-6 else 1.)
    else:ratio=1.
    delta_yaw=wrap(ys[i]-ys[i-1])
    if abs(delta_yaw)>math.radians(55):return None
    if ratio<=0.:break
    target=interp(pts[i-1],pts[i],ratio)
    yaw=ys[i-1]+ratio*delta_yaw
    rear=sub(target,mul(unit(yaw),reference_to_rear))
    displacement=sub(rear,poses[-1].p)
    if norm(displacement)>.05 and dot(displacement,unit((poses[-1].yaw+yaw)/2))<-.05:
      # A backward/reversing rear-axle hypothesis is unsupported by this planner.
      return None
    if norm(displacement)>.015 or abs(wrap(yaw-poses[-1].yaw))>.01:
      poses.append(Pose(rear,yaw))
    distance+=ratio*step
    if ratio<1.:break
  return poses if len(poses)>=3 and path_length(poses)>=1. else None

def path_length(poses):return sum(norm(sub(b.p,a.p)) for a,b in zip(poses,poses[1:]))

def chain(poses):
  ds=[0.]
  for a,b in zip(poses,poses[1:]):ds.append(ds[-1]+norm(sub(b.p,a.p)))
  return ds

def sample_at(poses,ds,s):
  for i in range(1,len(ds)):
    if ds[i]>=s and ds[i]>ds[i-1]:
      u=max(0.,min(1.,(s-ds[i-1])/(ds[i]-ds[i-1])))
      return Pose(interp(poses[i-1].p,poses[i].p,u),poses[i-1].yaw+u*wrap(poses[i].yaw-poses[i-1].yaw))
  return poses[-1]

def densify(poses):
  out=[poses[0]]
  for a,b in zip(poses,poses[1:]):
    d=norm(sub(b.p,a.p));dy=wrap(b.yaw-a.yaw)
    n=max(1,math.ceil(d/MAX_POSE_STEP_M),math.ceil(abs(dy)/MAX_YAW_STEP))
    for j in range(1,n+1):
      u=j/n;out.append(Pose(interp(a.p,b.p,u),a.yaw+u*dy))
  return out

def cross_section(line,anchor,yaw,alignment=.65):
  """Unique measured line/normal intersection. Never extrapolate endpoints."""
  if line is None:return None
  t=unit(yaw);n=normal(yaw);offsets=[]
  for a,b in zip(line,line[1:]):
    ar,br=sub(a,anchor),sub(b,anchor)
    af,bf=dot(ar,t),dot(br,t)
    d=sub(b,a);length=norm(d)
    if length<.02 or abs(dot(d,t))<alignment*length:continue
    if af*bf>0. or abs(bf-af)<1e-8:continue
    u=max(0.,min(1.,-af/(bf-af)))
    o=dot(interp(ar,br,u),n)
    if not any(abs(o-old)<.05 for old in offsets):offsets.append(o)
  return offsets[0] if len(offsets)==1 else None

def reliable_lines(model, min_prob=LANE_MIN_PROB, max_std=LANE_MAX_STD):
  out={}
  try:
    lines=list(field(model,'laneLines'));probs=list(field(model,'laneLineProbs'));stds=list(field(model,'laneLineStds'))
    if not 2<=len(lines)==len(probs)==len(stds)<=8:return out
    for i,(l,p,s) in enumerate(zip(lines,probs,stds)):
      if not (finite(p) and min_prob<=p<=1. and finite(s) and 0<=s<=max_std):continue
      pts=polyline(l)
      if pts is not None:out[i]=(pts,float(p),float(s))
  except (ValueError,TypeError,AttributeError):pass
  return out

def road_edges(model):
  try:
    lines=list(field(model,'roadEdges'));stds=list(field(model,'roadEdgeStds'))
    if len(lines)!=2 or len(stds)!=2:return [(None,None)]*2
    return [(polyline(l),float(s)) if finite(s) and 0<=s<=EDGE_MAX_STD else (None,None)
            for l,s in zip(lines,stds)]
  except (ValueError,TypeError,AttributeError):return [(None,None)]*2

def exit_stations(poses,direction,measured_heading_deg=0.,adaptive=False):
  """Remaining predicted angle + already executed matching angle.

  A near-straight predicted path at the end of a physically observed turn is
  useful exit evidence, not a new desire or permission to initiate a turn.
  """
  ds=chain(poses);extent=ds[-1]
  sign=-1. if direction==1 else 1.
  if not finite(measured_heading_deg) or not -5.<=measured_heading_deg<=130.:
    return 'PROGRESS_UNAVAILABLE',[]
  future=math.degrees(sign*wrap(poses[-1].yaw-poses[0].yaw))
  total=measured_heading_deg+future
  lower=25. if adaptive else 35.
  if (extent<(6. if adaptive and measured_heading_deg>=25. else EXIT_MIN_STRAIGHT_M+4.)
      or not lower<=total<=135. or future < (-12. if measured_heading_deg>=25. else 0.)):
    return 'NO_TURN_EXIT',[]
  offsets=(4.5,3.25,2.,.75) if adaptive and measured_heading_deg>=25. and extent<10. else (7.,5.,3.,1.)
  stations=[sample_at(poses,ds,extent-s) for s in offsets]
  if max(abs(wrap(p.yaw-stations[-1].yaw)) for p in stations)>math.radians(16. if adaptive else 12.):
    return 'EXIT_NOT_SETTLED',[]
  return 'EXIT_GEOMETRY',stations


def destination_lane(poses,model,direction,measured_heading_deg=0.,*,weak=False,adaptive=False):
  """Find a unique adjacent pair around a settled exit, regardless of indices.

  Weak thresholds are only for evidence ranking in replay. Neural markings
  cannot establish legal travel direction, restrictions, or road occupancy.
  """
  status,stations=exit_stations(poses,direction,measured_heading_deg,adaptive)
  if not stations:return dict(status=status,candidates=[])
  lines=reliable_lines(model,.35,1.5) if weak else reliable_lines(model)
  if len(lines)<2:return dict(status='INSUFFICIENT_LANE_OBSERVATIONS',candidates=[])
  pair_maps=[]
  for pose in stations:
    observed=[]
    for ident,(ln,prob,std) in lines.items():
      o=cross_section(ln,pose.p,pose.yaw)
      if o is not None and abs(o)<=9.:observed.append((o,ident,prob,std))
    observed.sort()
    pairs={}
    for a,b in zip(observed,observed[1:]):
      width=b[0]-a[0]
      center=(a[0]+b[0])/2.
      if MIN_LANE_WIDTH_M<=width<=MAX_LANE_WIDTH_M and abs(center)<=2.4:
        pairs[(a[1],b[1])]=(center,width,min(a[2],b[2]),max(a[3],b[3]))
    pair_maps.append(pairs)
  shared=set(pair_maps[0])
  for p in pair_maps[1:]:shared.intersection_update(p)
  hypotheses=[]
  for pair in shared:
    rows=[p[pair] for p in pair_maps]
    ctr=[r[0] for r in rows];w=[r[1] for r in rows]
    if max(w)-min(w)>.8 or max(ctr)-min(ctr)>.8:continue
    # Favor the corridor already closest to the model's destination, not a lane
    # on a particular indexed side. Reject near-ties rather than choosing blindly.
    center=median(ctr);width=median(w)
    score=sum(abs(v) for v in ctr)/len(ctr)+.25*max(r[3] for r in rows)+.2*(1-min(r[2] for r in rows))
    hypotheses.append(dict(pair=list(pair),center_offset_m=rnd(center),width_m=rnd(width),score=rnd(score),
      observation_probability=rnd(min(r[2] for r in rows)),uncertainty_proxy_m=rnd(max(r[3] for r in rows))))
  hypotheses.sort(key=lambda h:(h['score'],h['pair']))
  if not hypotheses:return dict(status='NO_CONSISTENT_LANE_PAIR',candidates=[])
  if len(hypotheses)>1 and hypotheses[1]['score']-hypotheses[0]['score']<.50:
    return dict(status='AMBIGUOUS_LANES',candidates=hypotheses)
  return dict(status='WEAK_LANE_HYPOTHESIS' if weak else 'LANE_HYPOTHESIS',selected=hypotheses[0],candidates=hypotheses)

def hull(pts):
  pts=sorted(set(pts))
  if len(pts)<3:return pts
  def half(values):
    out=[]
    for p in values:
      while len(out)>=2 and cross(sub(out[-1],out[-2]),sub(p,out[-1]))<=0.:out.pop()
      out.append(p)
    return out
  return half(pts)[:-1]+half(reversed(pts))[:-1]

def bounds(pts):return (min(p[0] for p in pts),min(p[1] for p in pts),max(p[0] for p in pts),max(p[1] for p in pts))
def boxes_overlap(a,b):return not(a[2]<b[0] or b[2]<a[0] or a[3]<b[1] or b[3]<a[1])

def segment_hit(a,b,c,d):
  if not boxes_overlap(bounds((a,b)),bounds((c,d))):return False
  z1=cross(sub(b,a),sub(c,a));z2=cross(sub(b,a),sub(d,a))
  z3=cross(sub(d,c),sub(a,c));z4=cross(sub(d,c),sub(b,c))
  e=1e-9
  return (min(z1,z2)<=e and max(z1,z2)>=-e and min(z3,z4)<=e and max(z3,z4)>=-e)

def contains(poly,p):
  return all(cross(sub(b,a),sub(p,a))>=-1e-8 for a,b in zip(poly,poly[1:]+poly[:1]))

def observed_overlap(poly,segments):
  b=bounds(poly)
  for a,c,bb in segments:
    if not boxes_overlap(b,bb):continue
    if contains(poly,a) or contains(poly,c):return True
    if any(segment_hit(a,c,u,v) for u,v in zip(poly,poly[1:]+poly[:1])):return True
  return False

def line_segments(ln):return [(a,b,bounds((a,b))) for a,b in zip(ln,ln[1:])] if ln else []

def sweep(poses,footprint,boundaries,margin=REVIEW_MARGIN_M,terminal_only=False):
  """Conservative body rectangles, corner-rotation hulls, observed-edge checks.

  Each adjacent hull has additional angular sagitta padding to enclose linear
  translation + interpolated yaw of each corner. Cross sections measure observed
  signed edge margin, and missing/ambiguous observations are never a pass.
  """
  dense=densify(poses);ds=chain(dense)
  if terminal_only:
    dense=[p for p,s in zip(dense,ds) if s>=ds[-1]-2.5]
  if not dense:return dict(status='NO_POSES',sampled_coverage=0.,buffered_edge_overlap=False)
  reliable=[(ln,std) for ln,std in boundaries if ln is not None and std is not None]
  uncertainty=max((s for _,s in reliable),default=0.)
  segs=[seg for ln,_ in reliable for seg in line_segments(ln)]
  overlap=False;minimum=None;covered=0;total=0
  side_covered=[0,0];side_min=[None,None]
  wheel_min={name:None for name in ('rear_left','rear_right','front_left','front_right')}
  # Full longitudinal body cross sections, not merely the rear axle.
  slices=[-footprint.rear_overhang_m,0.,footprint.wheelbase_m/2,
          footprint.wheelbase_m,footprint.front]
  for pose in dense:
    for x in slices:
      total+=1
      anchor=local_point(pose,x,0.)
      hits=[cross_section(ln,anchor,pose.yaw,alignment=.35) for ln,_ in boundaries]
      if len(hits)!=2:continue
      for i,hit in enumerate(hits):
        if hit is None or boundaries[i][1] is None:continue
        side_covered[i]+=1
        val=(-hit if i==0 else hit)-footprint.half_width-margin-boundaries[i][1]
        side_min[i]=val if side_min[i] is None else min(side_min[i],val)
      if any(v is None for v in hits):continue
      covered+=1
      # Preserve left/right semantics; sorting reversed road edges would conceal
      # invalid topology. A sign reversal produces a negative observed margin.
      left,right=hits
      val=min(-left-footprint.half_width-margin-boundaries[0][1],
              right-footprint.half_width-margin-boundaries[1][1])
      minimum=val if minimum is None else min(minimum,val)
      # Separately report the wheel-center traces' observed margin. Actual tire
      # widths are not assumed; the conservative full body is the overlap test.
      if x in (0.,footprint.wheelbase_m):
        prefix='rear' if x==0. else 'front'
        track=footprint.rear_track_m if x==0. else footprint.front_track_m
        for side,y in (('left',-track/2.),('right',track/2.)):
          name=prefix+'_'+side
          wm=min(y-left-margin-boundaries[0][1],right-y-margin-boundaries[1][1])
          wheel_min[name]=wm if wheel_min[name] is None else min(wheel_min[name],wm)
  for a,b in zip(dense,dense[1:]):
    dy=abs(wrap(b.yaw-a.yaw))
    # Each corner's rotational arc can bulge past its endpoint chord.
    sagitta=(footprint.corner_radius+margin+uncertainty)*(1-math.cos(dy/2.))
    pad=margin+uncertainty+sagitta+1e-5
    poly=hull(footprint.corners(a,pad)+footprint.corners(b,pad))
    if segs and observed_overlap(poly,segs):overlap=True;break
  if len(dense)==1 and segs:
    overlap=observed_overlap(hull(footprint.corners(dense[0],margin+uncertainty)),segs)
  coverage=covered/max(total,1)
  # Positive geometric status refers ONLY to these observed boundary proxies.
  status=('BUFFERED_OVERLAP' if overlap or minimum is not None and minimum<0.
          else 'OBSERVATION_INCOMPLETE' if covered!=total or len(reliable)!=2
          else 'OBSERVED_GEOMETRY_FITS')
  return dict(status=status,sampled_coverage=rnd(coverage),covered_sections=covered,total_sections=total,
              min_observed_margin_m=rnd(minimum),buffered_edge_overlap=overlap,pose_count=len(dense),
              one_sided_coverage={k:rnd(n/max(total,1)) for k,n in zip(('left','right'),side_covered)},
              one_sided_min_margin_m={k:rnd(n) for k,n in zip(('left','right'),side_min)},
              wheel_center_min_observed_margin_m={k:rnd(v) for k,v in wheel_min.items()})

def centered_candidate(poses,offset):
  """Offline diagnostic alternative: shift only the late path toward the lane.

  Does not generate a steering/rate command. No optimization may force a lane
  when the exit pair is unverified or its observed swept corridor is incomplete.
  """
  ds=chain(poses);length=ds[-1]
  start=max(0.,length-9.)
  if length-start<6. or abs(offset)>2.4:return None
  def weight(s):
    u=min(1.,max(0.,(s-start)/(length-start)))
    return smooth(u)
  points=[add(p.p,mul(normal(p.yaw),offset*weight(s))) for p,s in zip(poses,ds)]
  # Derive alternative rear-axle tangent after shifting, retaining original
  # heading outside the blend. This is a geometric hypothesis, not dynamics.
  out=[]
  for i,(p,s) in enumerate(zip(poses,ds)):
    if s<=start or i==0:yaw=p.yaw
    elif i==len(poses)-1:
      d=sub(points[i],points[i-1]);yaw=math.atan2(d[1],d[0]) if norm(d)>.02 else p.yaw
    else:
      d=sub(points[i+1],points[i-1]);yaw=math.atan2(d[1],d[0]) if norm(d)>.02 else p.yaw
    if abs(wrap(yaw-p.yaw))>math.radians(15):return None
    out.append(Pose(points[i],yaw))
  return out

def terminal_alignment(poses,pair,model):
  lines=reliable_lines(model)
  if any(i not in lines for i in pair):return None
  p=poses[-1]
  vals=[cross_section(lines[i][0],p.p,p.yaw) for i in pair]
  return (vals[0]+vals[1])/2. if all(v is not None for v in vals) else None

def review(model,direction,*,footprint=VehicleFootprint(),reference_to_rear_m=1.48,
           reference_confirmed=False,include_sweep=True,measured_heading_deg=0.):
  """Return compact shadow observations; never a live trajectory/steering command.

  reference_confirmed is intended for independent synthetic/measurement fixtures;
  defaults false for the actual Comma model coordinate reference.
  """
  result=dict(version=1,mode='SHADOW_ONLY',operational_clearance=False,
              reference_to_rear_assumed_m=reference_to_rear_m,
              reference_confirmed=reference_confirmed is True,footprint_width_m=footprint.width_m,
              vehicle_length_m=rnd(footprint.front+footprint.rear_overhang_m),direction=direction)
  if type(direction) is not int or direction not in (1,2):
    return dict(result,status='NO_CLASSIFIED_DIRECTION')
  poses=model_path(model,reference_to_rear_m)
  if poses is None:return dict(result,status='PATH_UNAVAILABLE')
  lane=destination_lane(poses,model,direction,measured_heading_deg)
  result['lane']=lane
  result['status']=lane['status']
  result['path_length_m']=rnd(path_length(poses))
  result['end_heading_change_deg']=rnd(math.degrees(wrap(poses[-1].yaw-poses[0].yaw)))
  if not include_sweep:return result
  edges=road_edges(model)
  base=sweep(poses,footprint,edges)
  result['model_path_footprint']=base
  if lane['status']!='LANE_HYPOTHESIS':return result
  pair=lane['selected']['pair'];lns=reliable_lines(model)
  lane_bounds=[(lns[i][0],lns[i][2]) for i in pair]
  candidates=[('model_path',poses)]
  offset=lane['selected']['center_offset_m']
  if abs(offset)>.05:
    for name,k in (('partial_center',.5),('lane_center',1.)):
      alt=centered_candidate(poses,offset*k)
      if alt is not None:candidates.append((name,alt))
  summary=[]
  for name,path in candidates:
    clearance=base if name=='model_path' else sweep(path,footprint,edges)
    fit=sweep(path,footprint,lane_bounds,terminal_only=True)
    err=terminal_alignment(path,pair,model)
    summary.append(dict(name=name,road=clearance,exit_lane=fit,exit_center_error_m=rnd(err)))
  result['candidates']=summary
  eligible=[x for x in summary if x['road']['status']=='OBSERVED_GEOMETRY_FITS'
            and x['exit_lane']['status']=='OBSERVED_GEOMETRY_FITS'
            and x['exit_center_error_m'] is not None]
  result['geometry_preference']=(min(eligible,key=lambda x:abs(x['exit_center_error_m']))['name']
                                if eligible and reference_confirmed is True else None)
  # A preference under synthetic/independently calibrated assumptions is not
  # a verified drivable lane. No traffic, obstacle or curb safety guarantee.
  return result


def review_published_turn(decision,model,now,**kwargs):
  """Offline-only consumer of the unified controller's existing shared plan."""
  from openpilot.selfdrive.controls.lib.city_turn_plan import paired_turn_plan
  p=paired_turn_plan(decision,model,now)
  e=p.get('execution') if p else None
  if (not p or p.get('owner')!='driver' or not isinstance(e,dict)
      or e.get('version')!=1 or type(e.get('source_frame')) is not int
      or abs(e['source_frame']-model.frameId)>2
      or e.get('state') not in ('APPROACH','WAITING','ENTRY','TURN','EXIT')
      or decision.get('city_turns_enabled') is not True
      or decision.get('signal_owner')!='driver'
      or decision.get('manual_turn_direction')!=p['direction']
      or decision.get('manual_turn_blocked') is not False):
    return dict(mode='SHADOW_ONLY',operational_clearance=False,status='NO_PAIRED_PHYSICAL_PLAN')
  # Derive progress only from the paired owner contract, not a caller override.
  kwargs=dict(kwargs,measured_heading_deg=p.get('measured_heading_deg',0.))
  return dict(review(model,p['direction'],**kwargs),maneuver_id=p['id'],frame_id=p['frame_id'],
              plan_state=e['state'])



def best_effort_review(model,direction,*,measured_heading_deg=0.,reference_to_rear_m=1.48,
                       footprint=VehicleFootprint(),include_sweep=True):
  """Graded offline path candidate from all available evidence.

  The model's direction-consistent path is always the baseline. An inferred
  center is only an analysis alternative, never an actuator or lane command.
  No assumed lane width or invented parallel boundary for unmarked exits.
  """
  r=dict(mode='SHADOW_ONLY',operational_clearance=False,reference_confirmed=False,
         measured_heading_deg=rnd(measured_heading_deg) if finite(measured_heading_deg) else None)
  if type(direction) is not int or direction not in (1,2):
    return dict(r,status='NO_CLASSIFIED_DIRECTION')
  poses=model_path(model,reference_to_rear_m)
  if poses is None:return dict(r,status='PATH_UNAVAILABLE')
  r['path_length_m']=rnd(path_length(poses))
  r['future_heading_deg']=rnd(math.degrees((-1 if direction==1 else 1)*wrap(poses[-1].yaw-poses[0].yaw)))
  stage,stations=exit_stations(poses,direction,measured_heading_deg,True)
  r['exit_status']=stage
  r['total_heading_deg']=rnd(measured_heading_deg+r['future_heading_deg']) if finite(measured_heading_deg) else None
  if include_sweep:
    r['model_path_footprint']=sweep(poses,footprint,road_edges(model))
  if not stations:return dict(r,status=stage)
  strong=destination_lane(poses,model,direction,measured_heading_deg,adaptive=True)
  weak=destination_lane(poses,model,direction,measured_heading_deg,weak=True,adaptive=True)
  r['strict_lane']=strong;r['weak_lane']=weak
  # Do not downgrade a genuinely ambiguous stronger observation into a
  # preferred weak pair. No guessing a legal lane from one edge.
  if strong['status']=='LANE_HYPOTHESIS':
    pair=strong['selected'];quality='STRONG_LANE_PAIR'
  elif strong['status']!='AMBIGUOUS_LANES' and weak['status']=='WEAK_LANE_HYPOTHESIS':
    pair=weak['selected'];quality='WEAK_LANE_PAIR'
  elif strong['status']=='AMBIGUOUS_LANES' or weak['status']=='AMBIGUOUS_LANES':
    pair=None;quality='AMBIGUOUS_LANES'
  else:
    pair=None;quality='MODEL_EXIT_ONLY'
  # Report evidence for one marking/road edge over the exit, even if no pair.
  evidence=[]
  for i,(ln,prob,std) in reliable_lines(model,.35,1.5).items():
    offsets=[cross_section(ln,p.p,p.yaw) for p in stations]
    valid=[v for v in offsets if v is not None and abs(v)<=9.]
    if len(valid)>=3 and max(valid)-min(valid)<=1.2:
      evidence.append(dict(index=i,observed_stations=len(valid),offset_m=rnd(median(valid)),probability=prob,std=std))
  r['partial_lane_evidence']=evidence
  r['status']=quality
  if pair is None:return r
  r['lane_hypothesis']=pair
  # Expose bounded hypothetical recentering for replay only, even when weak.
  # Do not move beyond the model trajectory corridor merely to chase markings.
  offset=max(-.5,min(.5,pair['center_offset_m']))
  r['hypothetical_center_offset_m']=rnd(offset)
  if include_sweep and abs(offset)>.05:
    alt=centered_candidate(poses,offset)
    if alt is not None:
      r['hypothetical_path_footprint']=sweep(alt,footprint,road_edges(model))
      # Compare pair fit at the last physical vehicle-length, not just center.
      lines=reliable_lines(model,.35,1.5)
      boundary=[(lines[i][0],lines[i][2]) for i in pair['pair']]
      r['baseline_exit_lane_footprint']=sweep(poses,footprint,boundary,terminal_only=True)
      r['hypothetical_exit_lane_footprint']=sweep(alt,footprint,boundary,terminal_only=True)
  return r


def best_effort_published_turn(decision,model,now,**kwargs):
  """Consume the unified plan's identity/progress; no live control caller."""
  paired=review_published_turn(decision,model,now,include_sweep=False)
  if paired['status']=='NO_PAIRED_PHYSICAL_PLAN':return paired
  p=decision['city_turn_plan']
  kwargs=dict(kwargs,measured_heading_deg=p.get('measured_heading_deg',0.))
  return dict(best_effort_review(model,p['direction'],**kwargs),
              maneuver_id=p['id'],frame_id=p['frame_id'],plan_state=p['execution']['state'])
