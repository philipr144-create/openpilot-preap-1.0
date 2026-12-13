"""Read-only turn-path evaluation. Does not return or write actuator requests.

Model lane lines are observations, not surveyed curb or lane polygons.
Keep this distinction in every published diagnostic.
"""
import math


def _curve(curve):
  xs, ys = list(curve.x), list(curve.y)
  if (not 2 <= len(xs) == len(ys) <= 64 or not all(math.isfinite(v) for v in xs+ys)):
    return None
  return list(zip(xs, ys))


def _signed_distance(point, line):
  """Signed nearest-segment distance: positive is right of ordered line."""
  best = None
  px, py = point
  for (ax,ay),(bx,by) in zip(line,line[1:]):
    dx,dy=bx-ax,by-ay;length=math.hypot(dx,dy)
    if length<.05: continue
    along=((px-ax)*dx+(py-ay)*dy)/(length*length)
    if not 0<=along<=1: continue
    qx,qy=ax+along*dx,ay+along*dy
    distance=math.hypot(px-qx,py-qy)
    value=(dx*(py-ay)-dy*(px-ax))/length
    if best is None or distance<best[0]:best=(distance,value)
  return None if best is None else best[1]


def review(model, *, speed, actual_curvature, requested_curvature, healthy, direction, phase):
  result=dict(version=1, mode='review_only', frame=getattr(model,'frameId',None),
              phase=phase, direction=direction, reason='input_gate',
              geometry_verified=False, steering_modified=False,
              center_path_margin_m=None, lane_confidence=None,
              tracking_lateral_accel_error=None, proposal='none')
  if (not healthy or direction not in (-1,1) or phase not in ('ARMED','TURN','EXIT','COMPLETE')
      or not all(math.isfinite(v) for v in (speed,actual_curvature,requested_curvature))
      or not .3<speed<25*.44704):return result
  result['tracking_lateral_accel_error']=round(speed*speed*(requested_curvature-actual_curvature),4)
  try:
    path=_curve(model.position);left=_curve(model.laneLines[1]);right=_curve(model.laneLines[2])
    probs=list(model.laneLineProbs)
    if not path or not left or not right or len(probs)<3 or not all(math.isfinite(v) and 0<=v<=1 for v in probs):return result
    result['lane_confidence']=round(min(probs[1:3]),4)
    times=list(model.position.t)
    if len(times)!=len(path) or not all(math.isfinite(t) for t in times) or any(b<=a for a,b in zip(times,times[1:])):
      return result
    margins=[]
    for t,point in zip(times,path):
      if not .5<=t<=3:continue
      dl,dr=_signed_distance(point,left),_signed_distance(point,right)
      if dl is None or dr is None:continue
      margins.append(min(dl,-dr))
    if margins:result['center_path_margin_m']=round(min(margins),4)
    if min(probs[1:3])<.9:
      result['reason']='lane_confidence_low'
    elif len(margins)<4:
      result['reason']='boundary_coverage_missing'
    else:
      # Neither probability nor a wide centre path establishes vehicle-body clearance.
      result['reason']='vehicle_footprint_and_corridor_unverified'
    if direction*(requested_curvature-actual_curvature)>.002:
      result['proposal']='evaluate_earlier_entry_with_clearance'
    elif direction*(actual_curvature-requested_curvature)>.002:
      result['proposal']='evaluate_unwind_tracking_with_clearance'
    return result
  except (AttributeError,IndexError,TypeError,ValueError,OverflowError):
    return result
