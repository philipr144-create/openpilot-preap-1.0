"""Tesla-toggle GPS selection for mapd and navigation.

Consumes a snapshot published by existing dashboard readers. This module
creates no subscribers or worker threads. Existing permission gates remain authoritative.
"""
import json
import math
import os
from pathlib import Path
import time


TOGGLE=Path('/data/nap_tesla_gps_assist')
SNAPSHOT=Path('/dev/shm/nap_tesla_localization.json')
BOOT=Path('/proc/sys/kernel/random/boot_id')
CALIBRATION={'position_delay_s':1.,'heading_delay_s':0.,'delay_budget_s':.75}
MAX_BUDGET_M=25.
_TESLA_HOLD_MAX_S=0.85
_LAST_TESLA_FIX=None
_LAST_TESLA_MONO=-1e9
try:
 from openpilot.selfdrive.nap.motion_bridge import propagate
except ImportError:
 from motion_bridge import propagate

def finite(x):return type(x)in(int,float)and math.isfinite(x)
def enabled():return TOGGLE.is_file()
def separation(a,b):
 return math.hypot(6371000*math.radians(a[0]-b[0])*math.cos(math.radians(b[1])),6371000*math.radians(a[1]-b[1]))

class Eligibility:
 def __init__(self):self.last=None;self.fix=None;self.count=0;self.epoch=None
 def update(self, result, now):
  if not result.get('valid'):
   self.last=None;self.fix=None;self.count=0
   return dict(result,selected_eligible=False,selection_reason=result.get('reason','prediction_invalid'),distinct_fixes=0)
  p=result.get('point',[])
  good=(len(p)==2 and all(finite(v)for v in p)
        and all(finite(result.get(k))for k in('prediction_mono','original_position_mono','original_heading_mono','error_budget_m','receiver_accuracy_m','distance_predicted_m','gps_measurement_age_s','heading_deg','speed_mps'))
        and result.get('timing',{}).get('qualified',False)
        and 0<=now-result['prediction_mono']<=.15
        and 0<=now-result['original_position_mono']<=2.5
        and 0<=now-result['original_heading_mono']<=1.5
        and 0<result['receiver_accuracy_m']<=10 and result['error_budget_m']<=MAX_BUDGET_M
        and 0<=result['distance_predicted_m']<=80 and 0<=result['gps_measurement_age_s']<=3.0
        and 0<=result['heading_deg']<360 and 0<=result['speed_mps']<=45)
  if not good:
   self.last=None;self.fix=None;self.count=0
   return dict(result,selected_eligible=False,selection_reason='position_quality_gate',distinct_fixes=0)
  if self.epoch!=result.get('continuity_epoch'):
   self.last=None;self.fix=None;self.count=0;self.epoch=result.get('continuity_epoch')
  jump=False
  if self.last is not None:
   dt=result['prediction_mono']-self.last['prediction_mono']
   if not 0<=dt<=.5:
    self.count=0
   elif separation(p,self.last['point'])>max(15.,result['speed_mps']*dt+10.):
    self.count=0;jump=True
  stamp=result['original_position_mono']
  if not jump and stamp!=self.fix:self.count+=1
  self.fix=stamp;self.last=dict(result)
  ok=not jump and self.count>=3
  return dict(result,selected_eligible=ok,selection_reason='tesla_ready'if ok else'position_jump'if jump else'confirming_distinct_fixes',distinct_fixes=self.count)

def _select_fix(now, comma_fix, path=None):
 global _LAST_TESLA_FIX, _LAST_TESLA_MONO
 """Return (fix, status). Toggle-off never opens the Tesla snapshot."""
 status={'configured_enabled':enabled(),'selected_source':(comma_fix or{}).get('source'),'reason':'tesla_toggle_off'}
 if not status['configured_enabled']:return comma_fix,status
 try:
  raw=(SNAPSHOT if path is None else Path(path)).read_bytes()
  if len(raw)>8192:raise ValueError('oversize')
  s=json.loads(raw)
  if s.get('boot_id')!=BOOT.read_text().strip():raise ValueError('boot_mismatch')
  if not finite(s.get('producer_mono'))or not 0<=now-s['producer_mono']<=_TESLA_HOLD_MAX_S:raise ValueError('snapshot_stale')
  status['_motion']=s.get('vehicle_motion')
  status.update(reason=s.get('selection_reason','prediction_unavailable'),distinct_fixes=s.get('distinct_fixes',0),error_budget_m=s.get('error_budget_m'))
  status.update(startup_qualified=s.get('startup_qualified',False),health=s.get('health',{}),implementation=s.get('implementation'))
  if s.get('implementation')!='unified_tesla_v3' or s.get('startup_qualified')is not True or s.get('health_ok')is not True:return comma_fix,status
  if s.get('valid')is not True or s.get('selected_eligible')is not True:return comma_fix,status
  if not finite(s.get('prediction_mono'))or not 0<=now-s['prediction_mono']<=_TESLA_HOLD_MAX_S:raise ValueError('prediction_stale')
  point=s['point']
  if not(isinstance(point,list)and len(point)==2 and all(finite(v)for v in point)and -180<=point[0]<=180 and -85<point[1]<85):raise ValueError('invalid_point')
  if not all(finite(s.get(k))for k in('error_budget_m','speed_mps','heading_deg','original_position_mono','original_heading_mono','gps_measurement_age_s')):raise ValueError('invalid_fields')
  if not(0<s['error_budget_m']<=MAX_BUDGET_M and 0<=s['speed_mps']<=45 and 0<=s['heading_deg']<360
         and 0<=now-s['original_position_mono']<=2.5 and 0<=now-s['original_heading_mono']<=1.7):raise ValueError('quality_expired')
  if comma_fix is not None:
   acc=comma_fix.get('accuracy_m')
   if finite(acc)and 0<acc<=25 and separation(point,comma_fix['point'])>45:
    status['reason']='receivers_conflict';return comma_fix,status
  fix={'point':point,'mono':s['prediction_mono'],'sample_mono':s['prediction_mono'],
       'source':'tesla-can-timed','accuracy_m':s['error_budget_m'],'accuracy_source':'conservative_motion_budget_not_receiver_accuracy',
       'speed':s['speed_mps'],'wheel_speed':s['speed_mps'],'bearing_deg':s['heading_deg'],
       'gps_position_mono':s['original_position_mono'],'gps_heading_mono':s['original_heading_mono'],
       'gps_measurement_age_s':s['gps_measurement_age_s'],'receiver_accuracy_m':s.get('receiver_accuracy_m'),
       'position_delay_s':CALIBRATION['position_delay_s'],'heading_delay_s':CALIBRATION['heading_delay_s']}
  _LAST_TESLA_FIX=fix; _LAST_TESLA_MONO=now
  status.update(selected_source=fix['source'],reason='tesla_selected');return fix,status
 except (OSError,ValueError,KeyError,TypeError,OverflowError):
  # Brief hysteresis so 2 Hz nap_mapd ticks don't ping-pong Tesla CAN <-> comma GPS on a single late snapshot.
  if path is None and _LAST_TESLA_FIX is not None and 0<=now-_LAST_TESLA_MONO<=1.2:
   status.update(selected_source=_LAST_TESLA_FIX['source'],reason='tesla_brief_hold')
   return _LAST_TESLA_FIX,status
  status['reason']='tesla_snapshot_unavailable_or_invalid';return comma_fix,status

def _write(snapshot):
 blob=json.dumps(snapshot,separators=(',',':'),allow_nan=False).encode()
 if len(blob)>8192:raise ValueError('snapshot too large')
 tmp=SNAPSHOT.with_name(SNAPSHOT.name+'.%d.tmp'%os.getpid())
 try:tmp.write_bytes(blob);os.replace(tmp,SNAPSHOT)
 finally:tmp.unlink(missing_ok=True)

def _signed(v,b):return v-(1<<b)if v&(1<<(b-1))else v


class SourceContinuity:
 """Align source handoffs to fresh odometry, preserving original GNSS ages."""
 def __init__(self):self.last=None;self.anchor=None;self.raw_stamps={};self.pending=None;self.count=0;self.epoch=0;self.now=None
 def _hold(self,status,motion,now,reason):
  out=propagate(self.anchor,motion,now)
  if out is not None:self.last=dict(out)
  return out,dict(status,reason=reason if out is None else 'vehicle_motion_bridge',bridge_reason=reason,continuity_epoch=self.epoch,coasting=out is not None,selected_source=out.get('source') if out else status.get('selected_source'),prediction_source='wheel_speed_livePose' if out is not None else None)
 def check(self,fix,status,now):
  status=dict(status);motion=status.pop('_motion',None)
  if self.now is not None and now<self.now:
   epoch=self.epoch+1;self.__init__();self.epoch=epoch;self.now=now;return None,dict(status,reason='position_clock_reset',continuity_epoch=self.epoch)
  self.now=now
  if fix is None:return self._hold(status,motion,now,'position_unavailable')
  if not finite(fix.get('mono'))or not 0<=now-fix['mono']<=3:return self._hold(status,motion,now,'position_stale')
  point=fix.get('point')
  if not isinstance(point,(list,tuple))or len(point)!=2 or not all(finite(v)for v in point)or not(-180<=point[0]<=180 and -85<point[1]<85):return self._hold(status,motion,now,'invalid_position')
  raw=dict(fix);provider=raw.get('source','unknown');stamp=raw['mono'];previous_stamp=self.raw_stamps.get(provider)
  if previous_stamp is not None and stamp<previous_stamp:
   self.last=None;self.anchor=None;self.raw_stamps={};self.pending=None;self.count=0;self.epoch+=1
   return None,dict(status,reason='position_clock_reset',continuity_epoch=self.epoch)
  self.raw_stamps[provider]=stamp
  # Repeated frozen coordinates while moving are not a new GNSS anchor.
  frozen_duplicate=False
  if self.anchor and provider==self.anchor.get('source') and stamp>self.anchor['mono'] and separation(raw['point'],self.anchor['point'])<.05 and motion and motion.get('speed_mps',0)>3:
   raw=dict(self.anchor);frozen_duplicate=True
  predicted=propagate(raw,motion,now)
  if frozen_duplicate and predicted is None:return self._hold(status,motion,now,'frozen_gps_expired')
  candidate=predicted or raw
  previous=(propagate(self.anchor,motion,now) or self.last) if self.anchor else self.last
  if previous is not None:
   dt=candidate['mono']-previous['mono']
   if dt<0:
    # A prediction timestamp can be newer than a perfectly valid raw fix.
    # Only time-aligned samples may cross that provider boundary.
    return self._hold(status,motion,now,'handoff_needs_motion')
   distance=separation(candidate['point'],previous['point']);speed=max(float(candidate.get('speed')or 0),float(previous.get('speed')or 0))
   if dt>3 or distance>max(10.,speed*dt+5.):
    distinct=self.pending is None or stamp!=self.pending['mono'] or provider!=self.pending.get('source')
    if distinct:
     ok=self.pending is not None and provider==self.pending.get('source') and 0<stamp-self.pending['mono']<=1.5 and separation(raw['point'],self.pending['point'])<=max(5.,speed*(stamp-self.pending['mono'])+3.)
     self.count=self.count+1 if ok else 1;self.pending=dict(raw)
    if self.count<3:return self._hold(status,motion,now,'confirming_position_continuity')
    self.epoch+=1
  self.anchor=dict(raw);self.last=dict(candidate);self.pending=None;self.count=0
  bridged=candidate.get('prediction_source')=='wheel_speed_livePose'
  return candidate,dict(status,continuity_epoch=self.epoch,coasting=bool(candidate.get('coasting')),prediction_source=candidate.get('prediction_source'),reason='vehicle_motion_bridge' if bridged and candidate.get('coasting') else status.get('reason','position_available'))

_CONTINUITY=SourceContinuity()
def select_fix(now,comma_fix,path=None):
 fix,status=_select_fix(now,comma_fix,path)
 if not status.get('configured_enabled'):
  _CONTINUITY.__init__();return fix,status
 return _CONTINUITY.check(fix,status,now)
