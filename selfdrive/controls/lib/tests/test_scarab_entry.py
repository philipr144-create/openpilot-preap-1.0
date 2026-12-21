"""Physical-stalk entry and speed-ownership regressions. No vehicle services."""
import math
from types import SimpleNamespace as N
import unittest

from openpilot.selfdrive.controls.lib.scarab_city_turn import ScarabCityTurnIntent, ScarabCityTurnLongitudinal
from openpilot.selfdrive.controls.lib.unified_city_turn import soften_city_entry
from openpilot.selfdrive.controls.lib.city_turn_plan import CityTurnPlan, paired_turn_plan
from openpilot.selfdrive.controls.lib.turn_instruction_refresh import TurnInstructionRefresh


def frame(i, sign=1):
  k = .06 * sign
  ds = [j * .5 for j in range(33)]
  return N(frameId=i, action=N(desiredCurvature=k),
           position=N(t=[j*.1 for j in range(33)], x=[math.sin(d*k)/k for d in ds],
                      y=[(1.-math.cos(d*k))/k for d in ds]))


def plan(side=2, mode='rolling', distance=0., heading=0.):
  return dict(owner='driver', phase='TURN', direction=side, acquired=True,
              geometry_status='CURRENT', measured_heading_deg=heading,
              execution=dict(state='TURN', model_owned=True, seed=False, physical_turn_started=False,
                             entry_mode=mode, entry_distance_m=distance))


def shape(request, prior, speed, p, preview=45.):
  return soften_city_entry(request, prior, speed, p, preview)


class Entry(unittest.TestCase):
  def test_weak_or_invalid_preview_retains_model_curvature(self):
    for heading in (float('nan'), -28., 0., 12., 20., 121.):
      self.assertEqual(shape(.034, .015, 2.2, plan(), heading), .034)
    self.assertGreater(shape(.034, .015, 2.2, plan(), 24.), shape(.034, .015, 2.2, plan(), 32.))

  def test_creep_is_not_a_stop_or_launch_refresh(self):
    for side in (1, 2):
      c, refresh = ScarabCityTurnIntent(), TurnInstructionRefresh()
      for i, speed in enumerate([.38, .31, .30, .29, .27, .26, .09, .03, .01, .02, .1, .3, .4] + [.9]*9):
        self.assertTrue(c.update(frame(i, -1 if side == 1 else 1), side, speed, True, i*.05,
                                 raw_speed=speed, actual_curvature=0.))
        self.assertEqual(c.mode, 'rolling')
        self.assertFalse(c.stop_armed or c.queue_waiting)
        self.assertFalse(refresh.update(side,'test',True,c.queue_waiting,speed,i*.05,
                                        phase=c.phase,physical_turn_started=False))
      self.assertEqual(c.waiting_elapsed, 0.)
      self.assertEqual(c.entry_distance, 0.)

  def test_creep_does_not_publish_or_hold_a_propulsion_profile(self):
    c, shared = ScarabCityTurnIntent(), CityTurnPlan()
    cs = N(leftBlinker=False, rightBlinker=True, canValid=True, steeringPressed=False,
           gearShifter='drive', leftBlindspot=False, rightBlindspot=False)
    for j, v in enumerate((.5, .5, .3, .27, .12, .45)):
      cs.vEgo = v
      m = frame(j)
      c.update(m, 2, v, True, j*.05, raw_speed=v, actual_curvature=.004)
      p = shared.update(intent=c, model=m, cs=cs, now=j*.05, enabled=True, inputs_valid=True,
                        controller='stalk', direction=2, owner='driver')
      self.assertEqual(c.mode, 'rolling')
      self.assertEqual(bool(p['profile']), j in (1,5))
      self.assertNotEqual(p['geometry_status'], 'HELD_CEILING')

  def test_true_stop_launch_and_restop(self):
    c = ScarabCityTurnIntent()
    for i, (speed, raw, waiting) in enumerate([(.28,.28,False),(.04,0.,False),(.01,0.,True),
                                               (0.,0.,True),(.02,.03,False),(.6,.65,False),(0.,0.,True)]):
      c.update(frame(i), 2, speed, True, i*.05, raw_speed=raw, actual_curvature=.005)
      self.assertEqual(c.queue_waiting, waiting)
      self.assertEqual(c.state=='WAITING', waiting)
      self.assertEqual(c.maneuver_id, 1)
      if i>=2:
        self.assertEqual(c.mode, 'stopped')
        if waiting:
          self.assertEqual(c.entry_distance, 0.)
    c.reset()
    self.assertFalse(c.stop_armed or c.queue_waiting)

  def test_filtered_zero_with_raw_motion_cannot_use_inactive_wait_exception(self):
    for raw in (.001, .28, -1., True, float('nan'), float('inf')):
      c = ScarabCityTurnIntent()
      self.assertFalse(c.update(frame(1), 2, 0., False, 1., stationary_wait=True, raw_speed=raw))
      self.assertFalse(c.stop_armed or c.cue_allowed)

  def test_stopped_and_rolling_right_share_shape_only(self):
    for mode in ('stopped','rolling'):
      out = [shape(.06,.01,2.,plan(mode=mode, distance=d)) for d in (0.,1.,2.,3.,4.,5.,7.)]
      self.assertEqual(out, sorted(out))
      self.assertAlmostEqual(out[0],.051)
      self.assertEqual(out[-1],.06)
    self.assertEqual(shape(.06,0.,4.5,plan()),.06)

  def test_rolling_left_only_and_release(self):
    self.assertLess(abs(shape(-.009,-.003,10.,plan(1))), .009)
    for p in (plan(1,'stopped'), plan(1,distance=8.), plan(1,heading=10.)):
      self.assertEqual(shape(-.05,0.,6.,p),-.05)
    self.assertEqual(shape(-.05,0.,2.,plan(1)),-.05)

  def test_unwind_opposite_and_partial_wind_in(self):
    self.assertEqual(shape(.04,.05,1.,plan()),.04)
    self.assertEqual(shape(-.02,.04,1.,plan()),-.02)
    self.assertEqual(shape(.04,-.01,1.,plan()),.04)
    self.assertGreaterEqual(shape(.04,.039,1.,plan()),.039)

  def test_pass_through_without_current_manual_evidence(self):
    for edit in (dict(phase='WAITING'),dict(phase='ACQUIRE'),dict(phase='EXIT'),dict(owner='navigation'),
                 dict(geometry_status='HELD_CEILING'),dict(acquired=False),dict(execution=None),
                 dict(measured_heading_deg=float('nan')),dict(direction=True)):
      self.assertEqual(shape(.04,0.,1.,dict(plan(),**edit)),.04)
    for edit in (dict(seed=True),dict(model_owned=False),dict(entry_distance_m=-1.),
                 dict(entry_mode=None),dict(physical_turn_started=True),dict(entry_distance_m=float('nan'))):
      p=plan()
      p['execution'].update(edit)
      self.assertEqual(shape(.04,0.,1.,p),.04)
    for v in (0.,.3,20.,float('inf')):
      self.assertEqual(shape(.04,0.,v,plan()),.04)

  def test_actual_owner_plan_pair_and_driver_takeover(self):
    c, shared = ScarabCityTurnIntent(), CityTurnPlan()
    cs = N(vEgo=2.,leftBlinker=False,rightBlinker=True,canValid=True,steeringPressed=False,
           gearShifter='drive',leftBlindspot=False,rightBlindspot=False)
    for i in range(4):
      now=i*.05
      m=frame(i)
      cs.steeringPressed = i==2
      c.update(m,2,2.,True,now,actual_curvature=.01,driver_assisting=cs.steeringPressed)
      p=shared.update(intent=c,model=m,cs=cs,now=now,enabled=True,inputs_valid=True,
                      controller='stalk',direction=2,owner='driver')
      d=dict(city_turn_plan=p)
      out=shape(.06,.01,2.,paired_turn_plan(d,m,now))
      self.assertEqual(out<.06, i==1)
      self.assertIsNone(paired_turn_plan(d,m,now+.16))
      self.assertIsNone(paired_turn_plan(d,frame(i+3),now))
    self.assertTrue(c.blocked)

  def test_original_long_preview_preserved(self):
    for side, speed in ((1,7.), (2,2.)):
      sign=-1 if side==1 else 1
      m=frame(1,sign)
      raw=m.action.desiredCurvature
      def cap():
        return ScarabCityTurnLongitudinal().update(enabled=True,experimental_mode=False,
          active_long=True,model=m,v_ego=speed,driver_cruise=12.,left_blinker=side==1,
          right_blinker=side==2,actual_curvature=.01*sign,gas_pressed=False,
          brake_pressed=False,now=1.,turn_authorized=True)
      original=cap()
      self.assertLess(abs(shape(raw,0.,speed,plan(side))),abs(raw))
      self.assertEqual(raw,m.action.desiredCurvature)
      self.assertEqual(cap(),original)
