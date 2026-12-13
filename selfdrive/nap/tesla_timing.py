"""Bounded timing fit from recorded/received fixes and existing wheel/pose samples.
No messaging, I/O, threads, settings or service management.
"""
import math
from bisect import bisect_right
from collections import deque

class DelayTracker:
 def __init__(self):
  self.fixes=deque(maxlen=100);self.last_fit=-1.;self.delay=1.;self.uncertainty=.75
  self.qualified=False;self.status='collecting';self.pairs=0;self.loss=None;self.pending=None;self.confirmations=0;self.work=None
 def position(self,stamp,lon,lat,accuracy):
  if self.fixes and stamp<=self.fixes[-1][0]:return
  if accuracy is None or not 0<accuracy<=10:return
  self.fixes.append((stamp,lon,lat))
 def fit(self,rows,now):
  if self.qualified:return False
  if self.work is None:
   if now-self.last_fit<10 or len(self.fixes)<30 or len(rows)<30:return False
   self.last_fit=now;r=list(rows);ts=[v[0]for v in r];xs=[0j];blocks=[0]
   for a,b in zip(r,r[1:]):
    dt=b[0]-a[0];ok=a[3]and b[3]and 0<dt<=.3
    yaw=a[2]+.5*((b[2]-a[2]+math.pi)%(2*math.pi)-math.pi)
    ds=.5*(a[1]+b[1])*dt
    xs.append(xs[-1]+(ds*complex(math.sin(yaw),math.cos(yaw))if ok else 0j));blocks.append(blocks[-1]+int(not ok))
   def sample(t):
    i=bisect_right(ts,t)-1
    if i<0 or i+1>=len(r)or blocks[i]!=blocks[i+1]:return None
    f=(t-ts[i])/(ts[i+1]-ts[i]);return xs[i]+f*(xs[i+1]-xs[i]),blocks[i],r[i][1],r[i][2]
   pairs=[]
   for a,b in zip(self.fixes,list(self.fixes)[1:]):
    if not .7<b[0]-a[0]<1.3:continue
    z=complex(6371000*math.radians(b[1]-a[1])*math.cos(math.radians(a[2])),6371000*math.radians(b[2]-a[2]))
    if 5<abs(z)<50:pairs.append((a[0],b[0],z))
   self.work={"sample":sample,"pairs":pairs,"losses":[],"counts":[],"next":0}
  work=self.work;sample=work["sample"];pairs=work["pairs"];losses=work["losses"];counts=work["counts"]
  end=min(81,work["next"]+6)
  for n in range(work["next"],end):
   delay=n*.025;vectors=[]
   for ta,tb,z in pairs:
    a=sample(ta-delay);b=sample(tb-delay)
    if a is None or b is None or a[1]!=b[1]:continue
    if abs(b[2]-a[2])<=.15 and abs((b[3]-a[3]+math.pi)%(2*math.pi)-math.pi)<=.01:continue
    vectors.append((z,b[0]-a[0]))
   counts.append(len(vectors))
   if len(vectors)<20:losses.append(float('inf'));continue
   # Slow absolute-yaw offset is a nuisance rotation, not timing evidence.
   rotation=sum(z*w.conjugate()for z,w in vectors)
   if not abs(rotation):losses.append(float('inf'));continue
   rotation/=abs(rotation)
   losses.append(sum(min(3.,abs(z-rotation*w))**2 for z,w in vectors)/len(vectors))
  work["next"]=end
  if end<81:return False
  self.work=None
  best=min(range(len(losses)),key=losses.__getitem__);loss=losses[best]
  if not math.isfinite(loss):self.status='insufficient_motion_excitation';return False
  near=[i*.025 for i,v in enumerate(losses)if v<=loss*1.1+1e-6]
  self.pairs=counts[best];self.loss=loss
  if best in(0,80)or max(near)-min(near)>.8 or loss>2.25:
   self.status='timing_ambiguous';return False
  value=best*.025
  if self.pending is not None and abs(value-self.pending)<=.2:self.confirmations+=1
  else:self.confirmations=1
  self.pending=value
  if self.confirmations<2:self.status='confirming_timing';return False
  changed=not self.qualified or abs(value-self.delay)>.15
  self.delay=value;self.uncertainty=max(.15,(max(near)-min(near))*.5)
  self.qualified=True;self.status='qualified_frozen_for_boot';return changed
 def snapshot(self):
  return {'qualified':self.qualified,'status':self.status,'position_delay_s':self.delay,'delay_uncertainty_s':self.uncertainty,'excited_pairs':self.pairs,'clipped_increment_loss_m2':self.loss}
