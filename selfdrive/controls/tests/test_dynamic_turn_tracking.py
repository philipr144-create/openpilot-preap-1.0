import math
import unittest
from types import SimpleNamespace as N
from openpilot.selfdrive.controls.lib.dynamic_turn_tracking import DynamicTurnTracking, read_enabled


def model(k=.05, confidence=.2, frame=1, gap=1.8):
  ts=[i*.1 for i in range(41)];xs=[t*5 for t in ts]
  return N(frameId=frame, action=N(desiredCurvature=k),
           position=N(x=xs,y=[0.]*len(xs),t=ts),orientation=N(z=[0.]*len(xs)),
           laneLineProbs=[0.,confidence,confidence,0.],
           laneLines=[N(),N(x=xs,y=[-gap]*len(xs)),N(x=xs,y=[gap]*len(xs))],
           meta=N(laneChangeState='off'))


def plan(now=0., frame=1, direction=2, phase='TURN'):
  return dict(version=1,id=1,direction=direction,phase=phase,acquired=True,
              geometry_status='CURRENT',producer_mono=now,frame_id=frame,owner='driver')


class DynamicTurnTrackingTests(unittest.TestCase):
  def run_steps(self,base,actual,confidence=.2,phase='TURN',**gates):
    c=DynamicTurnTracking();out=[]
    for i in range(100):
      t=i*.01;f=i//5+1;m=model(base,confidence,f)
      kw=dict(enabled=True,active=True,healthy=True,overriding=False,now=t)
      kw.update(gates)
      out.append(c.update(base,actual,5.,m,plan(t,f,1 if base<0 else 2,phase),**kw))
    return c,out

  def test_off_is_exact_passthrough(self):
    for base in (-.09,0.,.09):
      c,out=self.run_steps(base,base/2,enabled=False)
      self.assertEqual(out,[base]*100)

  def test_entry_symmetry_and_bounds_at_low_confidence(self):
    for sign in (-1,1):
      c,out=self.run_steps(sign*.05,sign*.03,confidence=0.)
      self.assertGreater(sign*out[-1],.05)
      for k in out:
        self.assertLessEqual(abs(k-.05*sign)*25,.150001)
        self.assertLessEqual(abs(k),.0600001)

  def test_unwind_tracks_toward_straight_without_reversing(self):
    for sign in (-1,1):
      c,out=self.run_steps(sign*.03,sign*.05)
      self.assertLess(sign*out[-1],.03)
      self.assertGreater(sign*out[-1],0.)

  def test_confidence_weights_authority(self):
    low,a=self.run_steps(.05,.0,confidence=0.)
    high,b=self.run_steps(.05,.0,confidence=1.)
    self.assertGreater(b[-1],a[-1])

  def test_driver_health_and_active_gates(self):
    for gates in (dict(overriding=True),dict(healthy=False),dict(active=False)):
      c,out=self.run_steps(.05,.02,**gates);self.assertEqual(out,[.05]*100)

  def test_completed_turn_has_no_residual(self):
    c,out=self.run_steps(.05,.02)
    for phase in ('COMPLETE','HANDOFF','OFF','ARMED'):
      self.assertEqual(c.update(.001,0.,5.,model(.001),plan(2.,1,2,phase),enabled=True,active=True,healthy=True,overriding=False,now=2.),.001)
      self.assertEqual(c.extra_accel,0.)

  def test_freshness_and_direction_gates(self):
    c=DynamicTurnTracking();m=model()
    for p in (plan(0.),plan(2.,50),plan(2.,1,1),None):
      self.assertEqual(c.update(.05,.01,5.,m,p,enabled=True,active=True,healthy=True,overriding=False,now=2.),.05)

  def test_frozen_model_stays_disabled(self):
    c=DynamicTurnTracking()
    for i in range(60):
      t=i*.01;v=c.update(.05,.02,5.,model(),plan(t),enabled=True,active=True,healthy=True,overriding=False,now=t)
      if i>15:self.assertEqual(v,.05)

  def test_out_of_order_remains_rejected(self):
    c=DynamicTurnTracking()
    for f in (10,9,9,9):
      v=c.update(.05,.02,5.,model(frame=f),plan(0.,f),enabled=True,active=True,healthy=True,overriding=False,now=0.)
      if f==9:self.assertEqual(v,.05)

  def test_small_detected_gap_veto(self):
    c=DynamicTurnTracking()
    for i in range(30):
      t=i*.01;f=i+1
      out=c.update(.05,.0,5.,model(confidence=.95,frame=f,gap=1.1),plan(t,f),enabled=True,active=True,healthy=True,overriding=False,now=t)
      self.assertEqual(out,.05)
    self.assertEqual(c.reason,'observed boundary veto')

  def test_accel_slew_and_speed_limit(self):
    c,out=self.run_steps(.05,.02)
    self.assertLessEqual(max(abs(b-a)*25 for a,b in zip(out,out[1:])),.006001)
    for speed in (0.,1.,25*.44704,30.):
      self.assertEqual(c.update(.05,.02,speed,model(),plan(),enabled=True,active=True,healthy=True,overriding=False,now=0.),.05)

  def test_bad_geometry_and_numeric_values(self):
    c=DynamicTurnTracking();m=model();m.position.x[2]=float('nan')
    self.assertEqual(c.update(.05,.02,5.,m,plan(),enabled=True,active=True,healthy=True,overriding=False,now=0.),.05)

  def test_unknown_key_is_off(self):
    class Params:
      def get_bool(self,key):raise RuntimeError('unknown key')
    self.assertFalse(read_enabled(Params()))


if __name__=='__main__':
  unittest.main()
