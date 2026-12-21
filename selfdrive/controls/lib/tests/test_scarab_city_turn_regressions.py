"""Pure component regressions; no cereal, real vehicle, or hardware required."""
import ast
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace as N
import unittest

source = Path(__file__).resolve().parents[1] / 'scarab_city_turn.py'
spec = importlib.util.spec_from_file_location('scarab_test', source)
sc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sc)

def model(frame, curvature=0., path_k=0.):
  ds = [i * .5 for i in range(33)]
  return N(frameId=frame, action=N(desiredCurvature=curvature),
           position=N(x=[math.sin(path_k*d)/path_k if path_k else d for d in ds],
                      y=[(1-math.cos(path_k*d))/path_k if path_k else 0. for d in ds],
                      t=[i*.1 for i in range(len(ds))]))

class CityTurns(unittest.TestCase):
  def test_stopped_wait_is_latched_and_launch_is_not_queue_at_3_mph(self):
    c=sc.ScarabCityTurnIntent()
    for i in range(700):
      self.assertTrue(c.update(model(i),1,0.,False,i*.05,stationary_wait=True))
    self.assertTrue(c.queue_waiting)
    self.assertTrue(c.update(model(700,-.01,-.02),1,1.4,True,35.,actual_curvature=-.01))
    self.assertFalse(c.queue_waiting)

  def test_rolling_cue_without_early_acquisition(self):
    for direction in (1,2):
      c=sc.ScarabCityTurnIntent()
      self.assertTrue(c.update(model(0),direction,8.,True,0.,actual_curvature=0.))
      self.assertEqual(c.phase,'CANDIDATE')
      self.assertFalse(c.turn_locked)
      sign=-1 if direction==1 else 1
      self.assertTrue(c.update(model(1,sign*.02,sign*.04),direction,8.,True,.05,actual_curvature=sign*.01))
      self.assertEqual(c.phase,'CANDIDATE')
      self.assertTrue(c.update(model(2,sign*.02,sign*.04),direction,8.,True,.1,actual_curvature=sign*.01))
      self.assertEqual(c.phase,'TURN')

  def test_far_or_wrong_way_path_cannot_acquire(self):
    c=sc.ScarabCityTurnIntent()
    for i in range(8):
      self.assertTrue(c.update(model(i,-.03,-.04),2,7.,True,i*.05,actual_curvature=0.))
      self.assertEqual(c.phase,'CANDIDATE')

  def test_stale_repeated_frame_does_not_extend_timestamp(self):
    c=sc.ScarabCityTurnIntent()
    self.assertTrue(c.update(model(1),1,0.,True,0.))
    self.assertTrue(c.update(model(1),1,0.,True,.1))
    self.assertFalse(c.update(model(1),1,0.,True,.16))
    self.assertTrue(c.blocked)
    self.assertFalse(c.update(model(2),1,0.,True,.2))

  def test_invalid_action_and_time_gap(self):
    for bad_model,bad_time in ((model(2,float('nan')),0.05),(model(2),.5)):
      c=sc.ScarabCityTurnIntent()
      self.assertTrue(c.update(model(1),2,0.,True,0.))
      self.assertFalse(c.update(bad_model,2,0.,True,bad_time))
      self.assertTrue(c.blocked)

  def test_driver_disengage_blocks_until_signal_reset(self):
    c=sc.ScarabCityTurnIntent()
    self.assertTrue(c.update(model(0),1,0.,True,0.))
    self.assertFalse(c.update(model(1),1,0.,False,.05,steering_disengage=True))
    self.assertFalse(c.update(model(2),1,0.,True,.1))
    c.reset()
    self.assertTrue(c.update(model(3),1,0.,True,.15))

  def test_override_retires_turn_even_on_duplicate_or_unavailable_frame(self):
    for direction, sign in ((1,-1),(2,1)):
      for frame, unavailable in ((3,False),(2,False),(3,True)):
        c=sc.ScarabCityTurnIntent()
        for i in range(3):
          self.assertTrue(c.update(model(i,sign*.02,sign*.04),direction,4.,True,i*.05))
        old=c.maneuver_id
        self.assertFalse(c.update(model(frame),direction,4.,False,.15,
                                  driver_assisting=True,transient_unavailable=unavailable))
        self.assertEqual(c.reason,'DRIVER_OVERRIDE')
        self.assertTrue(c.blocked)
        self.assertFalse(c.turn_locked or c.cue_allowed or c.intent_path_acquired)
        for i in range(4,44):
          self.assertFalse(c.update(model(i,sign*.02,sign*.04),direction,4.,True,i*.05))
        c.reset()
        self.assertTrue(c.update(model(44),direction,4.,True,2.2))
        self.assertNotEqual(old,c.maneuver_id)

  def test_missing_actual_curvature_not_completion(self):
    c=sc.ScarabCityTurnIntent()
    for i in range(45):
      c.update(model(i,.05,.05),2,7.,True,i*.05,actual_curvature=.05)
    self.assertGreater(c.heading,math.radians(35))
    for i in range(45,60):
      self.assertTrue(c.update(model(i),2,6.,True,i*.05,actual_curvature=None))
    for i in range(60,70):
      c.update(model(i),2,6.,True,i*.05,actual_curvature=0.)
    self.assertEqual(c.phase,'COMPLETE')

  def test_independent_authority_loss_does_not_resume(self):
    c=sc.ScarabCityTurnIntent()
    self.assertTrue(c.update(model(0),2,6.,True,0.))
    self.assertFalse(c.update(model(1),2,6.,False,.05))
    self.assertFalse(c.update(model(2),2,6.,True,.1))

class Longitudinal(unittest.TestCase):
  def call(self, c, **overrides):
    args=dict(enabled=True,experimental_mode=False,active_long=True,model=model(1,.06,.06),
              v_ego=8.,driver_cruise=12.,left_blinker=False,right_blinker=True,
              actual_curvature=.06,gas_pressed=False,brake_pressed=False,now=0.,turn_authorized=True)
    args.update(overrides)
    return c.update(**args)

  def test_corner_speed_authority_and_exp_deferral(self):
    for extra in ({'turn_authorized':False},{'experimental_mode':True},{'gas_pressed':True},
                  {'brake_pressed':True},{'left_blinker':True},{'active_long':False}):
      c=sc.ScarabCityTurnLongitudinal()
      self.assertEqual(self.call(c,**extra),(None,None))
      self.assertFalse(c.active)

  def test_blinker_only_straight_path_no_speed_reduction(self):
    self.assertEqual(self.call(sc.ScarabCityTurnLongitudinal(),model=model(1),actual_curvature=0.),(None,None))

  def test_lateral_accel_at_comfort_limit_has_no_positive_allowance(self):
    cap,upper=self.call(sc.ScarabCityTurnLongitudinal())
    self.assertLessEqual(cap,12.)
    self.assertEqual(upper,0.)

  def test_low_driver_cruise_and_gas_reset(self):
    c=sc.ScarabCityTurnLongitudinal()
    self.assertLessEqual(self.call(c,driver_cruise=1.)[0],1.)
    self.assertEqual(self.call(c,gas_pressed=True,now=.05),(None,None))
    self.assertIsNone(c.speed_cap)

  def test_restrictive_arbiter_preserves_weak_and_strong_braking(self):
    for m in (-3.,-.14,0.,.20,1.):
      for mpc in (-3.,-.05,.1,1.):
        for permitted in (False,True):
          for stop in (False,True):
            a=sc.scarab_target(m,mpc,True,permitted,stop,False)
            self.assertLessEqual(a,min(m,mpc))
            if stop or not permitted:self.assertLessEqual(a,0.)
    self.assertEqual(sc.scarab_target(float('nan'),.5,False,True,False,False),0.)
    self.assertEqual(sc.scarab_target(-1.,float('nan'),True,True,False,False),-1.)

  def test_one_sided_capture_never_raises_request(self):
    for previous in (-1.,0.,.15,.7):
      for req in (-3.,-.01,0.,.1,1.):
        result=sc.scarab_capture_rise(req,previous,.05,True)
        self.assertLessEqual(result,req)
        if req<=0.:self.assertEqual(result,req)
        self.assertEqual(sc.scarab_capture_rise(req,previous,.05,False),req)
    self.assertAlmostEqual(sc.scarab_capture_rise(.5,0.,.05,True),.0175)

  def test_capture_trim_is_local_continuous_and_never_enlarges(self):
    self.assertAlmostEqual(sc.scarab_capture_trim_limit(.1,10.,10.,.6),.15)
    self.assertEqual(sc.scarab_capture_trim_limit(.1,10.,12.,.6),.6)
    self.assertEqual(sc.scarab_capture_trim_limit(-1.,10.,10.,.6),.6)
    for target in (-1.,-.1,0.,.1,1.):
      for delta in (-2.,-.75,0.,.75,2.):
        self.assertLessEqual(sc.scarab_capture_trim_limit(target,10.,10.+delta,.6),.6)

class Wiring(unittest.TestCase):
  def test_corner_governor_is_wired_to_normal_mode(self):
    tree=ast.parse((source.parent / 'longitudinal_planner.py').read_text())
    calls=[n for n in ast.walk(tree) if isinstance(n,ast.Call)
           and isinstance(n.func,ast.Attribute) and n.func.attr=='update'
           and isinstance(n.func.value,ast.Attribute) and n.func.value.attr=='scarab_city_turn_long']
    self.assertEqual(len(calls),1)
    args={k.arg:k.value for k in calls[0].keywords}
    self.assertIs(args['experimental_mode'].value,False)
    self.assertIn('turn_authorized',args)
    text=(source.parent / 'longitudinal_planner.py').read_text()
    self.assertNotIn('open_road_floor',text)
    self.assertIn('scarab_capture_rise(output_a_target',text)

  def test_controls_does_not_overwrite_guarded_curvature_with_raw(self):
    text=(source.parent.parent / 'controlsd.py').read_text()
    self.assertNotIn('scarab_raw_curvature',text)
    self.assertNotIn('scarab_city_active',text)
    ast.parse(text)
    self.assertIn('new_desired_curvature = self.low_speed_turn_geometry.constrain_rolling_entry(new_desired_curvature)',text)

if __name__=='__main__':
  unittest.main()
