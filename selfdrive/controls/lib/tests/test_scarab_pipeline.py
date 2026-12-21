"""Integration regressions for the installed physical-stalk producer and consumers."""
from copy import deepcopy
import math
from types import SimpleNamespace as N
import unittest
from unittest.mock import patch

from openpilot.selfdrive.controls.lib import desire_helper
from openpilot.selfdrive.controls.lib.city_turn_plan import CityTurnPlan
from openpilot.selfdrive.controls.lib.unified_city_turn import UnifiedTurnExecutor


class TestScarabPipeline(unittest.TestCase):
  def setUp(self):
    with patch.object(desire_helper, 'Params', return_value=N(get=lambda key: True)):
      self.dh = desire_helper.DesireHelper()
    self.dh.manual_entry.spatial_preview_enabled = True
    self.shared = CityTurnPlan()
    self.cs = N(vEgo=4., leftBlinker=True, rightBlinker=False, steeringPressed=False,
                steeringDisengage=False, canValid=True, gearShifter='drive',
                leftBlindspot=False, rightBlindspot=False, steerFaultTemporary=False,
                steerFaultPermanent=False)

  def step(self, frame, *, curve=True, valid=True, controller='test'):
    cs = self.cs
    direction = 1 if cs.leftBlinker else 2 if cs.rightBlinker else 0
    k = (-.06 if direction == 1 else .06) if curve else 0.
    ts = [i*.1 for i in range(33)]
    x = [math.sin(k*5*t)/k if k else 5*t for t in ts]
    y = [(1-math.cos(k*5*t))/k if k else 0. for t in ts]
    m = N(frameId=frame, action=N(desiredCurvature=k), position=N(x=x, y=y, t=ts),
          orientation=N(z=[k*5*t for t in ts]), laneLineProbs=[.8]*4)
    t = 100 + frame*.05
    self.dh.update(cs, True, 0., manual_turn_direction=direction if valid else 0,
                   manual_turn_request_valid=valid, manual_turn_request_controller=controller,
                   physical_direction=direction if valid else 0, model=m, inputs_valid=True,
                   now=t, actual_curvature=k)
    i = self.dh.manual_entry
    p = self.shared.update(intent=i, model=m, cs=cs, now=t, enabled=True,
                           inputs_valid=all(self.dh.manual_turn_gates.values()), controller=controller,
                           direction=self.dh.manual_turn_direction, owner='driver')
    p['coordination_version'] = 1
    d = dict(city_turn_plan=p, received_mono=t, frame_id=frame+1, model_evaluated=True,
             signal_owner='driver', tap_signal_active=False, synthetic_indicator_request='none',
             source='driver_desire_helper', manual_turn_direction=direction, city_turns_enabled=True,
             manual_turn_blocked=i.blocked, manual_turn_phase=i.phase,
             final_desire=('turnLeft' if direction==1 else 'turnRight') if i.cue_allowed else 'none')
    return m, d, t

  def test_override_needs_valid_signal_release(self):
    self.step(0)
    self.step(1)
    old = self.dh.manual_entry.maneuver_id
    self.cs.steeringPressed = True
    self.step(2)
    self.cs.steeringPressed = False
    self.dh.suspend_for_navigation(self.cs)
    self.cs.rightBlinker = True
    self.step(3)
    self.cs.canValid = self.cs.leftBlinker = self.cs.rightBlinker = False
    self.step(4)
    self.cs.canValid = self.cs.leftBlinker = True
    for i in range(5, 15):
      self.step(i)
      self.assertTrue(self.dh.manual_entry.blocked)
      self.assertFalse(self.dh.manual_turn_command_active)
    self.cs.leftBlinker = False
    self.step(15)
    self.cs.leftBlinker = True
    self.step(16)
    self.step(17)
    self.assertTrue(self.dh.manual_turn_command_active)
    self.assertNotEqual(old, self.dh.manual_entry.maneuver_id)

  def test_coordinated_approach_never_invents_preview(self):
    _, d, _ = self.step(0, curve=False)
    p = d['city_turn_plan']
    self.assertEqual(p['phase'], 'ACQUIRE')
    self.assertNotIn('approach_prepare', p)
    self.assertIsNone(p['profile'])

  def test_two_matching_frames_publish_profile_without_steering_seed(self):
    for left in (True, False):
      self.cs.leftBlinker, self.cs.rightBlinker = left, not left
      self.dh.manual_entry.reset()
      self.shared.clear()
      self.assertIsNone(self.step(0)[1]['city_turn_plan']['profile'])
      m, d, t = self.step(1)
      p = d['city_turn_plan']
      self.assertTrue(p['acquired'] and p['profile'])
      self.assertFalse(p['execution']['seed'])
      ex = UnifiedTurnExecutor()
      self.assertEqual(ex.update(m.action.desiredCurvature, self.cs, True, d, m, True, t), m.action.desiredCurvature)
      self.assertTrue(ex.active)
      self.assertFalse(self.step(2, curve=False)[1]['city_turn_plan']['acquired'])

  def test_lost_request_revokes_held_signal(self):
    self.step(0)
    self.step(1)
    _, d, _ = self.step(2, valid=False)
    self.assertTrue(d['manual_turn_blocked'])
    self.assertEqual(d['final_desire'], 'none')
    self.assertEqual(self.step(3)[1]['final_desire'], 'none')

  def test_controller_change_drops_authority(self):
    self.step(0)
    self.assertTrue(self.step(1, controller='replacement')[1]['manual_turn_blocked'])

  def test_driver_touch_cannot_resume_on_new_evidence(self):
    self.step(0)
    self.step(1)
    self.cs.steeringPressed = True
    self.assertEqual(self.step(2)[1]['final_desire'], 'none')
    self.cs.steeringPressed = False
    self.assertEqual(self.step(3)[1]['final_desire'], 'none')
    self.assertEqual(self.step(4)[1]['final_desire'], 'none')
    self.assertEqual(self.dh.manual_entry.reason, 'DRIVER_OVERRIDE')

  def test_inconsistent_execution_withdraws_existing_authority(self):
    self.step(0)
    m, d, t = self.step(1)
    for change in ({'source_frame': 0}, {'state': 'EXIT'}, {'version': True}, {'cue': False}, {'seed': True}, {'model_owned': None}, None):
      ex = UnifiedTurnExecutor()
      ex.update(-.06, self.cs, True, d, m, True, t)
      self.assertTrue(ex.active)
      bad = deepcopy(d)
      if change is None:
        bad['city_turn_plan'].pop('execution')
      else:
        bad['city_turn_plan']['execution'].update(change)
      self.assertEqual(ex.update(-.06, self.cs, True, bad, m, True, t+.01), -.06)
      self.assertFalse(ex.active or ex.direction_guard)

  def test_stopped_and_signal_cancel(self):
    self.cs.vEgo = 0.
    self.assertEqual(self.step(0, curve=False)[1]['city_turn_plan']['phase'], 'WAITING')
    self.cs.leftBlinker = False
    self.assertEqual(self.step(1)[1]['final_desire'], 'none')
    self.assertFalse(self.dh.manual_entry.cue_allowed)

  def test_limit_exhaustion_is_not_a_successful_handoff(self):
    self.step(0, curve=False)
    self.dh.manual_entry.intent_distance = 85.
    _, d, _ = self.step(1, curve=False)
    self.assertEqual(d['manual_turn_phase'], 'CANCELLED')
    self.assertEqual(d['city_turn_plan']['phase'], 'ABORT')
    self.assertEqual(self.step(2)[1]['final_desire'], 'none')
