import unittest
from types import SimpleNamespace as N
from openpilot.selfdrive.controls.lib.lane_position_coordinator import LanePositionCoordinator
from openpilot.selfdrive.controls.lib.lane_centering import LaneCenteringAssist
from openpilot.selfdrive.controls.lib.lane_clearance_guard import LaneClearanceGuard


def curve(y):
  return N(x=[0.,5.,10.,20.,30.,40.,60.],y=[y]*7)


def model(path=-.3,left=-1.75,right=1.75,confidence=.99,frame=1):
  return N(frameId=frame,position=curve(path),laneLines=[curve(-4),curve(left),curve(right)],
           laneLineProbs=[.1,confidence,confidence],
           meta=N(laneChangeState='off',desireState=[1.,0.,0.,0.,0.,0.,0.,0.]),leadsV3=[])


def update(c,m,**kw):
  args=dict(centering_enabled=True,guard_enabled=True,active=True,healthy=True,
            overriding=False,maneuver=False,strength=2,offset_setting=1,dt=.01)
  args.update(kw)
  return c.update(m,15.,0.,**args)


class LanePositionCoordinationTests(unittest.TestCase):
  def steady(self,c,m=None,**kw):
    m=m or model();values=[]
    for i in range(600):
      m.frameId=i//5+1;values.append(update(c,m,**kw))
    return values

  def test_centering_survives_guard_and_is_not_added_twice(self):
    c=LanePositionCoordinator();v=self.steady(c)
    self.assertGreater(v[-1],0.)
    self.assertLessEqual(abs(v[-1]*225-c.centering.accel),.005001)
    self.assertAlmostEqual(v[-1]*225,c.guard.accel)
    self.assertLessEqual(max(abs(x)*225 for x in v),.15+1e-9)
    self.assertLessEqual(max(abs(a-b)*225/.01 for a,b in zip(v,v[1:])),.100001)

  def test_clearance_overrides_preference_in_narrow_lane(self):
    c=LanePositionCoordinator();v=self.steady(c,model(path=.1,left=-1.3,right=1.3),offset_setting=3)
    self.assertGreater(c.centering.accel,0.)
    self.assertLess(v[-1],0.)
    self.assertTrue(c.guard.preference_constrained)
    self.assertLessEqual(max(abs(x)*225 for x in v),.35+1e-9)
    self.assertLessEqual(max(abs(a-b)*225/.01 for a,b in zip(v,v[1:])),.600001)

  def test_existing_strength_and_offset_remain_effective(self):
    vals=[]
    for offset in (-1,0,1):
      c=LanePositionCoordinator();v=self.steady(c,model(path=0.),offset_setting=offset)
      vals.append(v[-1])
    self.assertLess(vals[0],0.);self.assertEqual(vals[1],0.);self.assertGreater(vals[2],0.)
    a=LanePositionCoordinator();b=LanePositionCoordinator()
    self.assertLess(self.steady(a,strength=1)[-1],self.steady(b,strength=3)[-1])

  def test_centering_own_confidence_band_is_preserved(self):
    c=LanePositionCoordinator();v=self.steady(c,model(confidence=.88))
    self.assertGreater(v[-1],0.)
    self.assertAlmostEqual(v[-1]*225,c.centering.accel)
    self.assertTrue(c.guard.preferred_fallback)

  def test_low_confidence_never_bypasses_centering_gate(self):
    c=LanePositionCoordinator();v=self.steady(c,model(confidence=.70))
    self.assertEqual(v,[0.]*600)

  def test_displaced_lead_veto_cannot_be_bypassed_by_centering(self):
    m=model();m.leadsV3=[N(prob=.9,x=[20.],y=[1.])]
    c=LanePositionCoordinator();v=self.steady(c,m)
    self.assertGreater(c.centering.accel,0.)
    self.assertEqual(v[-1],0.)
    self.assertEqual(c.guard.reason,'displaced lead')

  def test_low_confidence_lead_veto_has_priority(self):
    m=model(confidence=.88);m.leadsV3=[N(prob=.9,x=[20.],y=[1.])]
    c=LanePositionCoordinator();v=self.steady(c,m)
    self.assertGreater(c.centering.accel,0.)
    self.assertEqual(v[-1],0.)
    self.assertEqual(c.guard.reason,'displaced lead')
    self.assertFalse(c.guard.preferred_fallback)

  def test_turn_override_and_health_reset_both_helpers(self):
    for kw in (dict(maneuver=True),dict(overriding=True),dict(active=False),dict(healthy=False)):
      c=LanePositionCoordinator();self.steady(c)
      self.assertEqual(update(c,model(frame=1000),**kw),0.)
      self.assertEqual(c.centering.accel,0.)
      self.assertEqual(c.guard.accel,0.)

  def test_both_off_is_exact_zero(self):
    c=LanePositionCoordinator()
    self.assertEqual(self.steady(c,centering_enabled=False,guard_enabled=False),[0.]*600)

  def test_centering_only_matches_existing_controller(self):
    c=LanePositionCoordinator();old=LaneCenteringAssist();m=model()
    for i in range(200):
      m.frameId=i//5+1
      a=update(c,m,guard_enabled=False)
      b=old.update(m,15.,0.,enabled=True,active=True,healthy=True,overriding=False,strength=2,offset_setting=1)
      self.assertEqual(a,b)

  def test_guard_only_matches_default_preference_api(self):
    c=LanePositionCoordinator();old=LaneClearanceGuard();m=model(path=-.6)
    for i in range(200):
      m.frameId=i//5+1
      a=update(c,m,centering_enabled=False)
      b=old.update(m,15.,0.,enabled=True,active=True,healthy=True,overriding=False)
      self.assertEqual(a,b)

  def test_stale_and_out_of_order_never_reactivate_preference(self):
    c=LanePositionCoordinator();self.steady(c)
    m=model(frame=120)
    for _ in range(100):update(c,m)
    self.assertEqual(c.guard.accel,0.)
    for _ in range(100):self.assertEqual(update(c,model(frame=119)),0.)

  def test_turn_handoff_requalifies_gently(self):
    c=LanePositionCoordinator();m=model(frame=1)
    self.assertEqual(update(c,m,maneuver=True),0.)
    for i in range(40):
      m.frameId=i//5+2;self.assertEqual(update(c,m),0.)
    v=self.steady(c,model(frame=2))
    self.assertGreater(v[-1],0.)


  def test_real_turn_plan_yields_lanes_to_turn_tracking(self):
    from openpilot.selfdrive.controls.lib.city_turn_plan import CityTurnPlan, paired_turn_plan
    from openpilot.selfdrive.controls.lib.lane_position_coordinator import turn_maneuver_active
    from openpilot.selfdrive.controls.lib.dynamic_turn_tracking import DynamicTurnTracking
    from openpilot.selfdrive.controls.tests.test_dynamic_turn_tracking import model as turn_model
    cs=N(vEgo=6.,canValid=True,steeringPressed=False,steeringDisengage=False,
         leftBlinker=False,rightBlinker=True,leftBlindspot=False,rightBlindspot=False,gearShifter='drive')
    intent=N(phase='TURN',blocked=False,started=0.,physical_turn_started=False,
             intent_path_acquired=True,turn_locked=True,last_gates={'path_credible':True},
             heading=0.,queue_waiting=False,stop_armed=False,reason='TURN_IN_PROGRESS')
    producer=CityTurnPlan();lanes=LanePositionCoordinator();tracking=DynamicTurnTracking()
    for i,(phase,physical,expected) in enumerate((('TURN',False,'APPROACH'),('TURN',True,'TURN'),('EXIT',True,'EXIT'),('COMPLETE',True,'HANDOFF'))):
      now=1.+i*.05;m=turn_model(.016,.99,i+1)
      intent.phase=phase;intent.physical_turn_started=physical
      plan=producer.update(intent=intent,model=m,cs=cs,now=now,enabled=True,inputs_valid=True,controller='controller',direction=2,owner='driver')
      paired=paired_turn_plan({'city_turn_plan':plan},m,now)
      self.assertEqual(paired['phase'],expected)
      self.assertTrue(turn_maneuver_active(paired))
      self.assertEqual(update(lanes,m,maneuver=turn_maneuver_active(paired)),0.)
      result=tracking.update(.016,.010,6.,m,paired,enabled=True,active=True,healthy=True,overriding=False,now=now)
      if expected=='HANDOFF':self.assertEqual(result,.016)
      else:self.assertGreater(result,.016)


if __name__=='__main__':
  unittest.main()
