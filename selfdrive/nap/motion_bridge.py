"""Bounded GNSS-to-wheel/IMU propagation. No I/O, subscribers, rendering or controls."""
import math
from bisect import bisect_left
R=6371000.
def finite(x):return type(x)in(int,float)and math.isfinite(x)
def wrap(x):return (x+math.pi)%(2*math.pi)-math.pi

def propagate(fix,motion,now):
 if not isinstance(fix,dict)or not isinstance(motion,dict)or motion.get('valid')is not True:return None
 stamp=fix.get('mono');end=motion.get('source_mono');point=fix.get('point');heading=fix.get('bearing_deg');accuracy=fix.get('accuracy_m')
 if not all(finite(v)for v in(stamp,end,heading,accuracy,now))or not 0<=now-end<=.15 or not 0<=end-stamp<=2.5 or not 0<accuracy<=25:return None
 if not isinstance(point,(list,tuple))or len(point)!=2 or not all(finite(v)for v in point)or not(-180<=point[0]<=180 and -85<point[1]<85)or not 0<=heading<360:return None
 base_age=fix.get('gps_measurement_age_s',0.)
 if not finite(base_age)or not 0<=base_age+end-stamp<=3:return None
 rows=motion.get('rows',[])
 if not isinstance(rows,list)or not 2<=len(rows)<=40:return None
 if any(not isinstance(r,list)or len(r)!=4 or not all(finite(v)for v in r[:3])or r[3]is not True or not 0<=r[1]<=45 for r in rows):return None
 if any(not 0<b[0]-a[0]<=.3 or abs(wrap(b[2]-a[2]))>1.5*(b[0]-a[0])+.03 for a,b in zip(rows,rows[1:])):return None
 if not rows[0][0]<=stamp<=end<=rows[-1][0] or abs(rows[-1][0]-end)>.001:return None
 i=min(max(1,bisect_left(rows,stamp,key=lambda r:r[0])),len(rows)-1);a,b=rows[i-1:i+1];f=(stamp-a[0])/(b[0]-a[0]);initial=[stamp,a[1]+f*(b[1]-a[1]),a[2]+f*wrap(b[2]-a[2]),True]
 knots=[initial]+[r for r in rows if stamp<r[0]<=end];east=north=distance=0.
 for a,b in zip(knots,knots[1:]):
  d=(b[0]-a[0])*(a[1]+b[1])*.5;angle=math.radians(heading)+wrap(a[2]-initial[2])+.5*wrap(b[2]-a[2]);east+=d*math.sin(angle);north+=d*math.cos(angle);distance+=d
 elapsed=end-stamp;budget=accuracy+.055*distance+.25*elapsed*elapsed
 if distance>80 or budget>25:return None
 lon=point[0]+math.degrees(east/(R*math.cos(math.radians(point[1]))));lat=point[1]+math.degrees(north/R)
 return dict(fix,point=[lon,lat],mono=end,sample_mono=end,speed=rows[-1][1],wheel_speed=rows[-1][1],bearing_deg=math.degrees(math.radians(heading)+wrap(rows[-1][2]-initial[2]))%360,accuracy_m=budget,accuracy_source='bounded_vehicle_motion_not_covariance',gps_position_mono=fix.get('gps_position_mono',stamp),gps_heading_mono=fix.get('gps_heading_mono',stamp),gps_measurement_age_s=base_age+elapsed,prediction_source='wheel_speed_livePose',prediction_distance_m=distance,prediction_age_s=now-end,base_source_mono=stamp,estimated=True,coasting=elapsed>.15)
