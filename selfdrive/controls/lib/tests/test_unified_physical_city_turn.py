"""Offline lifecycle -> published plan -> bounded executor regression tests."""
import math
import random
import unittest
from types import SimpleNamespace as N
from test_intersection_entry_replay import _install_stubs, make_model
_install_stubs()

from openpilot.selfdrive.controls.lib.navigation_turn_commit import ManualTurnEntry, CityTurnIntent
from openpilot.selfdrive.controls.lib.unified_city_turn import UnifiedCityTurnIntent, UnifiedTurnExecutor
from openpilot.selfdrive.controls.lib.city_turn_plan import CityTurnPlan

def curve(i,sign=-1,k=.065,raw=.014,straight=False,lanes=.8):
  ts=[0.,.2,.5,.8,1.,1.5,2.,2.5,3.]
  d=[3.5*t for t in ts]
  return N(frameId=i,position=N(t=ts,x=d if straight else [math.sin(k*s)/k for s in d],
    y=[0.]*len(d) if straight else [sign*(1-math.cos(k*s))/k for s in d]),
    orientation=N(z=[0.]*len(d) if straight else [sign*k*s for s in d]),
    action=N(desiredCurvature=0. if straight else sign*raw),
    laneLineProbs=[lanes]*4)

def car(sign=-1,speed=4.5):
  return N(vEgo=speed,leftBlinker=sign<0,rightBlinker=sign>0,
           steeringPressed=False,steeringDisengage=False,canValid=True,gearShifter='drive',
           steerFaultTemporary=False,steerFaultPermanent=False,
           leftBlindspot=False,rightBlindspot=False)

class Harness:
  def __init__(self,sign=-1):
    self.intent=ManualTurnEntry();self.plan=CityTurnPlan();self.executor=UnifiedTurnExecutor()
    self.sign=sign;self.direction=1 if sign<0 else 2
  def step(self,i,*,speed=4.5,straight=False,raw=.014,actual=None,authorized=True,
           driver_override=False,lanes=.8,stale=False):
    t=100+i*.05;model=curve(i,self.sign,raw=raw,straight=straight,lanes=lanes)
    c=car(self.sign,speed);c.steeringPressed=driver_override
    cue=self.intent.update(model,self.direction,speed,authorized,t,
      actual_curvature=self.sign*.06 if actual is None else actual,
      driver_assisting=driver_override,transient_unavailable=stale)
    p=self.plan.update(intent=self.intent,model=model,cs=c,now=t,enabled=True,
       inputs_valid=not stale and authorized,controller='physical_stalk',direction=self.direction,owner='driver')
    decision=dict(city_turn_plan=p,received_mono=t,frame_id=i,model_evaluated=True,
      city_turns_enabled=True,signal_owner='driver',tap_signal_active=False,
      synthetic_indicator_request='none',source='driver_desire_helper',manual_turn_direction=self.direction,
      manual_turn_phase=self.intent.phase,manual_turn_blocked=self.intent.blocked,
      manual_turn_continuing=self.intent.started is not None,
      final_desire=('turnLeft' if self.direction==1 else 'turnRight') if cue else 'none')
    result=self.executor.update(model.action.desiredCurvature,c,True,decision,model,True,t)
    # Final guard is applied once at the downstream boundary.
    final=0. if self.executor.direction_guard and self.sign*result<0. else result
    return N(cue=cue,p=p,decision=decision,c=c,m=model,t=t,result=result,final=final,state=self.intent.state)

class UnifiedPhysical(unittest.TestCase):
  def test_actual_runtime_alias_is_unified_not_navigation(self):
    self.assertIs(ManualTurnEntry,UnifiedCityTurnIntent)
    self.assertIsNot(ManualTurnEntry,CityTurnIntent)
    self.assertFalse(hasattr(ManualTurnEntry(),'entry_monitor'))

  def test_approach_entry_turn_exit_one_identity(self):
    for sign in (-1,1):
      h=Harness(sign);states=[];ids=set()
      for i in range(15):
        r=h.step(i,straight=True,speed=8-i*.1,actual=0.)
        self.assertFalse(r.cue);self.assertEqual(r.final,0.);states.append(r.state)
      for i in range(15,45):
        r=h.step(i)
        states.append(r.state)
        if r.p.get('id') is not None:ids.add(r.p['id'])
      self.assertTrue(h.intent.model_owned); self.assertIn('ENTRY',states); self.assertIn('TURN',states)
      for i in range(45,54):
        r=h.step(i,straight=True,actual=0.)
        states.append(r.state);self.assertFalse(r.cue)
      self.assertIn('EXIT',states)
      self.assertEqual(h.intent.state,'COMPLETE');self.assertEqual(len(ids),1)
      self.assertFalse(h.step(54).cue)

  def test_no_cue_or_steering_on_straight_rolling_or_red_light(self):
    h=Harness()
    for i in range(120):
      r=h.step(i,straight=True,speed=max(0.,9-i*.12),actual=0.)
      self.assertFalse(r.cue);self.assertEqual(r.final,0.);self.assertFalse(h.executor.active)
    self.assertEqual(h.intent.state,'WAITING')
    self.assertFalse(h.step(120,speed=1.4,straight=True,actual=0.).cue)

  def test_verified_stop_wait_no_seed_then_roll(self):
    h=Harness()
    for i in range(12):
      r=h.step(i,speed=0.,actual=0.,raw=.001)
      self.assertEqual(r.result,-.001);self.assertEqual(h.executor.floor,0.)
    self.assertEqual(h.intent.state,'WAITING');self.assertTrue(r.cue)
    self.assertTrue(h.step(12,speed=1.5,raw=.001,actual=0.).cue)
    self.assertEqual(h.intent.state,'ENTRY')

  def test_long_stop_after_verified_approach_keeps_identity_without_stale_seed(self):
    h=Harness()
    for i in range(10):r=h.step(i,speed=2.,raw=.001,actual=0.)
    self.assertTrue(r.cue);identity=h.intent.maneuver_id
    # A stop longer than the moving search budget cannot spend it or create
    # a turn cue from stale geometry when the path disappears.
    for i in range(10,250):
      r=h.step(i,speed=0.,straight=True,actual=0.)
      self.assertFalse(r.cue);self.assertEqual(h.executor.floor,0.)
    self.assertEqual(h.intent.maneuver_id,identity)
    self.assertFalse(h.intent.blocked)
    for i in range(250,254):
      self.assertFalse(h.step(i,speed=1.4,raw=.001,actual=0.).cue)
    self.assertTrue(h.step(254,speed=1.4,raw=.001,actual=0.).cue)

  def test_model_path_ownership_latches_across_dip(self):
    h=Harness()
    for i in range(20):
      r=h.step(i,speed=1.45)
      self.assertAlmostEqual(r.result,-.014)
    self.assertTrue(h.intent.model_owned)
    for i in range(20,30):
      r=h.step(i,speed=1.45,raw=.001)
      self.assertAlmostEqual(r.result,-.001)
      self.assertFalse(r.p['execution']['seed'])

  def test_single_entry_seed_bounded_then_yield(self):
    for sign in (-1,1):
      h=Harness(sign);prior=0.;grew=False
      for i in range(20):
        r=h.step(i,speed=1.4,raw=.001,actual=0.)
        k=sign*r.result
        self.assertLessEqual(k,.032+1e-9)
        self.assertLessEqual(k-prior,.032*.05/.25+.001+1e-9)
        grew|=k>.001+1e-6
        prior=k
      self.assertTrue(grew)
      self.assertAlmostEqual(h.step(20,speed=1.4,raw=.014,actual=0.).result,sign*.014)
      self.assertAlmostEqual(h.step(21,speed=1.4,raw=.001,actual=0.).result,sign*.001)

  def test_stale_or_unpaired_contract_and_driver_override_withdraw_seed(self):
    h=Harness()
    for i in range(12):r=h.step(i,speed=1.4,raw=.001,actual=0.)
    self.assertNotEqual(r.result,-.001)
    self.assertEqual(h.executor.update(-.001,r.c,True,r.decision,r.m,True,r.t+1.),-.001)
    self.assertEqual(h.executor.floor,0.)
    self.assertFalse(h.step(12,driver_override=True).cue)
    self.assertEqual(h.intent.state,'ABORT')
    self.assertFalse(h.step(13).cue)

  def test_blindspot_driver_cancel_and_missing_contract_fail_closed(self):
    for failure in ('blindspot','driver','no_contract','bad_frame','health','opposite'):
      h=Harness()
      for i in range(10):r=h.step(i,speed=1.4,raw=.001,actual=0.)
      d=dict(r.decision);c=r.c;healthy=True;m=r.m
      if failure=='blindspot':c.leftBlindspot=True
      elif failure=='driver':c.steeringPressed=True
      elif failure=='no_contract':d.pop('city_turn_plan')
      elif failure=='bad_frame':m.frameId+=6
      elif failure=='health':healthy=False
      else:c.leftBlinker=False;c.rightBlinker=True
      self.assertEqual(h.executor.update(-.001,c,True,d,m,healthy,r.t+.01),-.001)
      self.assertEqual(h.executor.floor,0.);self.assertFalse(h.executor.direction_guard)

  def test_no_opposite_boost_and_final_guard_only_during_owner_turn(self):
    h=Harness()
    for i in range(20):r=h.step(i,actual=-.06)
    # Keep the last accepted owner contract, but current model disagrees.
    r.m.action.desiredCurvature=.006
    out=h.executor.update(.006,r.c,True,r.decision,r.m,True,r.t+.01)
    self.assertEqual(out,.006)
    self.assertTrue(h.executor.direction_guard)
    self.assertEqual(0. if h.executor.direction_guard and out>0 else out,0.)
    h2=Harness();r=h2.step(0,straight=True,actual=0.)
    self.assertFalse(h2.executor.direction_guard)

  def test_high_speed_and_wrong_way_physical_motion(self):
    h=Harness()
    for i in range(20):self.assertFalse(h.step(i,speed=14.).cue)
    h=Harness()
    for i in range(30):r=h.step(i,speed=4.5,actual=.06)
    self.assertEqual(h.intent.state,'ABORT');self.assertFalse(r.cue)

  def test_duplicate_and_regressed_frames_cannot_requalify(self):
    h=Harness()
    r=h.step(0)
    self.assertFalse(r.cue)
    self.assertFalse(h.intent.update(r.m,h.direction,4.5,True,r.t+.02,actual_curvature=-.06))
    self.assertEqual(h.intent.entry_frames,1)
    for i in range(1,7):h.step(i)
    self.assertFalse(h.intent.update(r.m,h.direction,4.5,True,r.t+.31,actual_curvature=-.06))
    self.assertTrue(h.intent.blocked)

  def test_short_remaining_path_keeps_cue_without_new_seed(self):
    h=Harness()
    for i in range(25):r=h.step(i)
    self.assertTrue(h.intent.physical_turn_started)
    m=curve(25,k=.018,raw=.010)
    self.assertTrue(h.intent.update(m,1,4.5,True,101.25,actual_curvature=-.03))
    self.assertFalse(h.intent.seed_allowed)
    self.assertEqual(h.intent.state,'TURN')

  def test_opposite_raw_dip_during_measured_turn_keeps_direction_not_boost(self):
    h=Harness()
    for i in range(25):r=h.step(i)
    self.assertTrue(h.intent.physical_turn_started)
    r=h.step(25,raw=-.006,actual=-.05)
    self.assertTrue(r.cue)
    self.assertFalse(r.p['execution']['seed'])
    self.assertEqual(r.final,0.)

  def test_opposing_predicted_path_revokes_accepted_turn(self):
    h=Harness()
    for i in range(25):r=h.step(i)
    m=curve(25,sign=1)
    self.assertFalse(h.intent.update(m,1,4.5,True,101.25,actual_curvature=-.05))
    self.assertTrue(h.intent.blocked)

  def test_runtime_wrapper_never_falls_back_to_legacy_manual(self):
    from openpilot.selfdrive.controls.lib.navigation_turn_commit import NavigationTurnCommit
    h=Harness()
    for i in range(12):r=h.step(i,speed=1.4,raw=.001,actual=0.)
    wrapper=NavigationTurnCommit();wrapper.city_enabled=True;wrapper._refresh=lambda now:None
    def forbidden(*args,**kwargs):raise AssertionError('legacy manual executor invoked')
    wrapper.manual.update=forbidden
    wrapper.decision=r.decision
    wrapper.update(-.001,r.c,True,now=r.t,model=r.m,healthy=True)
    self.assertEqual(wrapper.state,'UNIFIED ENTRY SEED')
    wrapper.decision=dict(r.decision);wrapper.decision.pop('city_turn_plan')
    self.assertEqual(wrapper.update(-.001,r.c,True,now=r.t+.01,model=r.m,healthy=True),-.001)
    self.assertFalse(wrapper.active)

  def test_500_random_straight_approaches_no_premature_cues(self):
    rng=random.Random(42);qual=0
    for trial in range(500):
      h=Harness(rng.choice((-1,1)));go=rng.random()<.83;start=rng.randint(20,60);anycue=False
      for i in range(100):
        r=h.step(i,speed=max(2.5,9-i*.045),straight=(not go or i<start),actual=0.)
        if not go or i<start:self.assertFalse(r.cue)
        anycue|=r.cue
      qual+=anycue
    self.assertGreater(qual,350)

if __name__=='__main__':unittest.main(verbosity=2)
