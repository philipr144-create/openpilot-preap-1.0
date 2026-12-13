"""Buffered Tesla position estimator. Source selection is handled separately.

Delays are inferred against wheel/livePose motion, not verified GNSS epochs.
The position budget is heuristic, never a calibrated covariance or lane fix.
"""
from bisect import bisect_left
try:
 from openpilot.selfdrive.nap.tesla_timing import DelayTracker
except ImportError:
 from tesla_timing import DelayTracker
from collections import deque
import math

R=6371000.
def finite(x):return type(x)in(int,float)and math.isfinite(x)
def wrap(x):return (x+math.pi)%(2*math.pi)-math.pi

class BufferedObserver:
 def __init__(self, calibration):
  self.position_delay=float(calibration['position_delay_s'])
  self.heading_delay=float(calibration['heading_delay_s'])
  self.delay_budget=float(calibration['delay_budget_s'])
  if not all(finite(x)and 0<=x<=3 for x in (self.position_delay,self.heading_delay,self.delay_budget)):
   raise ValueError('invalid calibration')
  self.rows=deque(maxlen=4000);self.positions=deque(maxlen=8);self.headings=deque(maxlen=8)
  self.epoch=0;self.last_now=None;self.timing=DelayTracker();self.heading_residuals=deque(maxlen=40);self.last_heading_check=None;self.rejected_fixes=0;self.duplicate_fixes=0

 def motion(self, stamp, speed, yaw, valid=True, yaw_std=.1):
  if not all(finite(v)for v in(stamp,speed,yaw,yaw_std))or not 0<=speed<=45:return
  if self.rows and stamp<=self.rows[-1][0]:return
  if self.rows and stamp-self.rows[-1][0]>.3:self.epoch+=1
  self.rows.append((stamp,speed,yaw,bool(valid)and 0<=yaw_std<=math.pi,yaw_std))
  while self.rows and stamp-self.rows[0][0]>180:self.rows.popleft()

 def position(self, stamp, lon, lat, accuracy):
  if not all(finite(v)for v in(stamp,lon,lat))or not(-180<=lon<=180 and -85<lat<85):return
  if self.positions and stamp<=self.positions[-1][0]:return
  if self.positions and self.rows and self.rows[-1][1]>3:
   previous=self.positions[-1];dt=stamp-previous[0]
   distance=math.hypot(R*math.radians(lon-previous[1])*math.cos(math.radians(lat)),R*math.radians(lat-previous[2]))
   if distance<.05:self.duplicate_fixes+=1;return
   motion=[r for r in self.rows if previous[0]-self.position_delay<=r[0]<=stamp-self.position_delay]
   if len(motion)>=2 and 0<dt<=2.5 and all(r[3]for r in motion):
    expected=sum(.5*(a[1]+b[1])*(b[0]-a[0])for a,b in zip(motion,motion[1:]))
    if abs(distance-expected)>max(10.,expected*.2,min(25.,2.*math.hypot(previous[3] if finite(previous[3]) and previous[3]>0 else 10.,accuracy if finite(accuracy) and accuracy>0 else 10.))):self.rejected_fixes+=1;return
  self.positions.append((stamp,lon,lat,accuracy));self.timing.position(stamp,lon,lat,accuracy)

 def heading(self, stamp, bearing, speed, hdop=1., missing=False):
  if not all(finite(v)for v in(stamp,bearing,speed,hdop))or not(0<=bearing<360 and 0<=speed<=45 and 0<hdop<=3.5)or missing:return
  if self.headings and stamp<=self.headings[-1][0]:return
  self.headings.append((stamp,bearing,speed))

 def at(self, stamp):
  rows=list(self.rows)
  if len(rows)<2 or not rows[0][0]<=stamp<=rows[-1][0]:return None
  i=min(max(1,bisect_left(rows,stamp,key=lambda r:r[0])),len(rows)-1)
  a,b=rows[i-1:i+1]
  if not(a[3]and b[3])or not 0<b[0]-a[0]<=.3:return None
  f=(stamp-a[0])/(b[0]-a[0])
  return(stamp,a[1]+f*(b[1]-a[1]),a[2]+f*wrap(b[2]-a[2]),True,max(a[4],b[4]))

 def evaluate(self, now):
  out={'mode':'tesla_motion_position_v1','measurement_epoch':'motion_inferred_not_verified','continuity_epoch':self.epoch}
  def fail(reason):return dict(out,valid=False,reason=reason)
  if not finite(now):return fail('invalid_time')
  if self.timing.fit(self.rows,now):self.epoch+=1
  if self.timing.qualified:
   self.position_delay=self.timing.delay;self.delay_budget=self.timing.uncertainty
  else:
   self.position_delay=1.;self.delay_budget=.75
  out['timing']=self.timing.snapshot();out['duplicate_fixes_ignored']=self.duplicate_fixes;out['innovation_rejections']=self.rejected_fixes
  if self.last_now is not None and now<self.last_now:
   self.rows.clear();self.positions.clear();self.headings.clear();self.timing=DelayTracker();self.heading_residuals.clear();self.last_heading_check=None;self.epoch+=1
   self.last_now=now;return fail('clock_reset')
  self.last_now=now
  if not self.rows or not 0<=now-self.rows[-1][0]<=.15:return fail('motion_stale')
  end=self.rows[-1]
  if not end[3]:return fail('motion_invalid')
  # Future-effective samples remain pending; the last supported fix can still
  # be used with its original age and growing budget. No receipt-time renewal.
  p=next((p for p in reversed(self.positions)if 0<=now-p[0]<=2.5 and self.at(p[0]-self.position_delay)),None)
  h=next((h for h in reversed(self.headings)if 0<=now-h[0]<=2.5 and self.at(h[0]-self.heading_delay)),None)
  if p is None or h is None:return fail('waiting_for_bracketing_motion')
  pm=p[0]-self.position_delay;hm=h[0]-self.heading_delay
  a=self.at(pm);ha=self.at(hm)
  if abs(ha[1]-h[2])>4:return fail('speed_conflict')
  if ha[1]<3:return fail('heading_unobservable_at_low_speed')
  if self.last_heading_check is not None and h[0]!=self.last_heading_check[0]:
   ht,heading,yaw=self.last_heading_check
   if .7<h[0]-ht<1.3:self.heading_residuals.append(abs(wrap(math.radians(h[1]-heading)-wrap(ha[2]-yaw))))
  if self.last_heading_check is None or h[0]!=self.last_heading_check[0]:self.last_heading_check=(h[0],h[1],ha[2])
  rows=list(self.rows)
  history=[r for r in rows if min(pm,hm)<r[0]<=end[0]]
  if not history or any(not r[3]for r in history):return fail('motion_invalid')
  if any(not 0<b[0]-a0[0]<=.3 for a0,b in zip([self.at(min(pm,hm))]+history,history)):
   return fail('motion_gap')
  if any(abs(wrap(b[2]-a0[2]))>1.5*(b[0]-a0[0])+.03 for a0,b in zip([self.at(min(pm,hm))]+history,history)):
   return fail('yaw_discontinuity')
  offset=wrap(math.radians(h[1])-ha[2]);east=north=travel=0.
  knots=[a]+[r for r in rows if pm<r[0]<=end[0]]
  for a0,b in zip(knots,knots[1:]):
   d=(b[0]-a0[0])*.5*(a0[1]+b[1]);yaw=a0[2]+.5*wrap(b[2]-a0[2])+offset
   east+=d*math.sin(yaw);north+=d*math.cos(yaw);travel+=d
  lon=p[1]+math.degrees(east/(R*math.cos(math.radians(p[2]))));lat=p[2]+math.degrees(north/R)
  accuracy=p[3]if finite(p[3])and p[3]>0 else 15.
  # MCU heading anchors absolute orientation. Its relative turn residual
  # constrains drift; absolute livePose yawStd is not relative covariance.
  residuals=sorted(self.heading_residuals)
  turn_error=max(math.radians(2.),residuals[int(.95*(len(residuals)-1))] if len(residuals)>=10 else math.radians(8.))
  along=max(5.,accuracy)+max(r[1]for r in history)*self.delay_budget+travel*.03
  cross=max(5.,accuracy)+travel*math.sin(min(.5,turn_error))
  budget=math.hypot(along,cross)
  out.update(along_track_budget_m=along,cross_track_budget_m=cross,relative_turn_error_rad=turn_error)
  return dict(out,valid=True,point=[lon,lat],heading_deg=math.degrees(end[2]+offset)%360,
              original_position_mono=p[0],original_heading_mono=h[0],position_epoch_mono=pm,heading_epoch_mono=hm,
              prediction_mono=end[0],prediction_age_s=now-end[0],gps_measurement_age_s=end[0]-pm,
              distance_predicted_m=travel,error_budget_m=budget,error_budget_kind='empirical_envelope_not_covariance',
              position_delay_s=self.position_delay,heading_delay_s=self.heading_delay,receiver_accuracy_m=accuracy,speed_mps=end[1],
              source='tesla-can-timed')
