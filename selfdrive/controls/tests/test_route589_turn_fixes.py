"""Regression tests covering route 00000589 turn initiation and 5s refresh fixes."""
import unittest
from types import SimpleNamespace as N
from unittest.mock import Mock
import numpy as np

from cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.navigation_turn_commit import CityTurnIntent, ManualTurnCommit
from openpilot.selfdrive.controls.lib.turn_instruction_refresh import TurnInstructionRefresh
from openpilot.selfdrive.modeld.modeld import ModelState


class PolicyReached(Exception):
  pass


def straight_model(frame_id=1):
  return N(
    frameId=frame_id,
    position=N(t=[0., 1., 2., 3., 4.], x=[0., 4., 8., 12., 16.], y=[0., 0., 0., 0., 0.]),
    orientation=N(z=[0., 0., 0., 0., 0.]),
    action=N(desiredCurvature=0.0),
  )


class Route589TurnInitiationTests(unittest.TestCase):
  def setUp(self):
    self.helper = DesireHelper()
    self.helper.params = N(get=lambda k: True, get_bool=lambda k: True)
    self.now = 100.0
    self.model = straight_model(frame_id=1)
    self.cs = N(
      vEgo=29.0 * CV.MPH_TO_MS,
      canValid=True,
      gearShifter='drive',
      steeringPressed=False,
      steeringDisengage=False,
      leftBlindspot=False,
      rightBlindspot=False,
      leftBlinker=True,
      rightBlinker=False,
      brakePressed=False,
      gasPressed=False,
    )

  def tick(self, v_mph=None, blinker=True, direction=1, dt=0.05, model=None):
    self.now += dt
    if v_mph is not None:
      self.cs.vEgo = v_mph * CV.MPH_TO_MS
    self.cs.leftBlinker = bool(blinker and direction == 1)
    self.cs.rightBlinker = bool(blinker and direction == 2)
    m = model or self.model
    m.frameId += 1
    self.helper.update(
      self.cs,
      True,
      0.0,
      manual_turn_direction=direction if blinker else 0,
      manual_turn_request_valid=blinker,
      manual_turn_request_controller='ctrl',
      physical_direction=direction if blinker else 0,
      model=m,
      inputs_valid=True,
      now=self.now,
    )
    return self.helper.desire

  def test_rolling_approach_admits_below_25mph_with_unconditioned_straight_model(self):
    # Decelerate from 29 mph through 24 mph with unconditioned straight path.
    for i in range(40):
      mph = 29.0 - 5.5 * (i / 39.0)  # 29.0 -> 23.5 mph over 2.0 s
      des = self.tick(v_mph=mph)
    # Dwell above 22 mph after dropping >1.0 m/s from 29 mph should now admit <25 mph.
    for _ in range(10):
      des = self.tick(v_mph=23.0)
    self.assertEqual(des, log.Desire.turnLeft)
    self.assertEqual(self.helper.manual_entry.intent_origin, 'physical_rolling_approach')

  def test_gentle_straight_drift_in_18_to_25mph_stays_gated(self):
    # Only 0.6 m/s (~1.3 mph) slowdown above 18 mph without corner geometry
    # should not trigger blind turn conditioning (lane-change protection).
    for _ in range(25):
      self.tick(v_mph=22.5)
    for _ in range(30):
      des = self.tick(v_mph=21.1)
      self.assertEqual(des, log.Desire.none)

  def test_coasting_pause_preserves_approach_held_until_rebound(self):
    # Slowing 24.5 -> 20.5 mph (Turn 2 pattern), then coasting steady for 1.8 s.
    for _ in range(20):
      self.tick(v_mph=24.5)
    for i in range(20):
      self.tick(v_mph=24.5 - 4.0 * (i / 19.0))
    for _ in range(36):  # 1.8 s coasting at 20.5 mph
      des = self.tick(v_mph=20.5)
    self.assertEqual(des, log.Desire.turnLeft)

    # Accelerating rebound cancels unstarted/new approach hold.
    self.helper.manual_entry.reset()
    for _ in range(20):
      self.tick(v_mph=24.0)
    for _ in range(20):
      self.tick(v_mph=21.5)
    for _ in range(6):
      self.tick(v_mph=23.5)
    self.assertFalse(self.helper.manual_entry.last_gates.get('approach_evidence_held', False))


class Route589RefreshTests(unittest.TestCase):
  def test_pre_expiry_refresh_keeps_creeping_turn_alive_past_5s(self):
    r = TurnInstructionRefresh()
    refreshes = []
    # 12 seconds of slow creeping pre-corner (e.g. Turn 5 / Turn 8 pattern)
    for i in range(240):
      t = 100.0 + i * 0.05
      speed = 1.4 - 0.02 * math.sin(i * 0.05) if i > 40 else 2.5
      if r.update(1, 'ctrl', valid=True, waiting=(speed < 2.0), speed=speed, now=t, actively_turning=False, phase="ARMED"):
        refreshes.append(round(t - 100.0, 2))
    # Must refresh before 5.0 s buffer expiry and continue refreshing past 10 s.
    self.assertGreaterEqual(len(refreshes), 2)
    self.assertLess(refreshes[0], 4.5)
    self.assertLess(refreshes[1] - refreshes[0], 4.5)

  def test_no_refresh_pulse_while_actively_curving(self):
    r = TurnInstructionRefresh()
    fired = False
    for i in range(160):  # 8.0 s
      t = 100.0 + i * 0.05
      # Active corner entry after 2 s
      turning = (i >= 40)
      if r.update(2, 'ctrl', valid=True, waiting=False, speed=6.0, now=t, actively_turning=turning, phase="TURN" if turning else "ARMED"):
        fired = True
    self.assertFalse(fired)

  def test_legacy_rollout_refresh_remains_compatible(self):
    r = TurnInstructionRefresh()
    t = 50.0
    for _ in range(10):
      t += 0.05
      self.assertFalse(r.update(1, 'ctrl', True, True, 0.0, t, phase="ARMED"))
    pulses = []
    for _ in range(15):
      t += 0.05
      pulses.append(r.update(1, 'ctrl', True, False, 1.0, t, phase="ARMED"))
    self.assertEqual(sum(pulses), 1)

  def test_modelstate_turn_desire_refresh_passes_turn_pulse_only(self):
    m = object.__new__(ModelState)
    m.prev_desire = np.zeros(8, dtype=np.float32)
    m.vision_input_names = ('img', 'big_img')
    m.frame_copy_size = 4
    m.frames = np.zeros((2, 4), dtype=np.uint8)
    m.npy = {
      'tfm': np.zeros((2, 3, 3), dtype=np.float32),
      'desire': np.zeros(8, dtype=np.float32),
      'traffic_convention': np.zeros(2, dtype=np.float32),
      'action_t': np.zeros(2, dtype=np.float32),
    }
    m.copy_inputs = Mock()
    m.warp_inputs = {}
    m.run_warp = Mock(return_value=Mock())
    m.input_queues = {}
    m.outputs = {}
    m.chestnut = False
    m.run_model = Mock(side_effect=PolicyReached)

    bufs = {'img': np.zeros(4, dtype=np.uint8), 'big_img': np.zeros(4, dtype=np.uint8)}
    tfms = {'img': np.eye(3, dtype=np.float32), 'big_img': np.eye(3, dtype=np.float32)}
    vec = np.zeros(8, dtype=np.float32)
    vec[1] = 1.0
    # Frame 1: initial pulse
    with self.assertRaises(PolicyReached):
      m.run(bufs, tfms, dict(desire_pulse=vec.copy(), turn_desire_refresh=False,
                             traffic_convention=np.zeros(2, dtype=np.float32),
                             action_t=np.zeros(2, dtype=np.float32)))
    self.assertEqual(m.npy['desire'][1], 1.0)
    # Frame 2: held without refresh -> 0
    with self.assertRaises(PolicyReached):
      m.run(bufs, tfms, dict(desire_pulse=vec.copy(), turn_desire_refresh=False,
                             traffic_convention=np.zeros(2, dtype=np.float32),
                             action_t=np.zeros(2, dtype=np.float32)))
    self.assertEqual(m.npy['desire'][1], 0.0)
    # Frame 3: held with refresh -> 1 again for turn index only
    with self.assertRaises(PolicyReached):
      m.run(bufs, tfms, dict(desire_pulse=vec.copy(), turn_desire_refresh=True,
                             traffic_convention=np.zeros(2, dtype=np.float32),
                             action_t=np.zeros(2, dtype=np.float32)))
    self.assertEqual(m.npy['desire'][1], 1.0)

  def test_blinker_only_straight_never_adds_steering_seed(self):
    c = ManualTurnCommit()
    cs = N(vEgo=8.0, canValid=True, gearShifter='drive', steeringPressed=False, steeringDisengage=False,
           leftBlindspot=False, rightBlindspot=False, leftBlinker=True, rightBlinker=False)
    m = straight_model(frame_id=10)
    for i in range(30):
      t = 100.0 + i * 0.05
      m.frameId += 1
      dec = dict(city_turns_enabled=True, signal_owner='driver', source='driver_desire_helper',
                 synthetic_indicator_request='none', manual_turn_direction=1, manual_turn_phase='TURN',
                 manual_turn_blocked=False, manual_turn_continuing=True, final_desire='turnLeft',
                 received_mono=t, frame_id=m.frameId, model_evaluated=True, tap_signal_active=False)
      out = c.update(0.0, cs, True, dec, m, True, 0.0, t)
      self.assertEqual(out, 0.0)


  def test_rolling_turn_recognizes_far_corner_with_gentle_slowing_and_minor_rebound(self):
    intent = CityTurnIntent()
    self.assertFalse(intent.spatial_preview_enabled)
    # Corner starts ~18m out (t=3.5s..4.5s) where 0.5..3.0s near path has only small curve,
    # then sweeps strongly right within 25m (k >= 0.008).
    far_corner_model = N(
      frameId=10,
      position=N(
        t=[0.0, 1.0, 2.0, 3.0, 3.8, 4.5],
        x=[0.0, 5.0, 10.0, 15.0, 19.0, 22.0],
        y=[0.0, 0.0, 0.05, 0.25, 1.4, 3.6],
      ),
      orientation=N(z=[0.0, 0.0, 0.01, 0.05, 0.35, 0.78]),
      action=N(desiredCurvature=0.002),
    )
    t = 100.0
    # Approach starts at 16 mph (7.15 m/s), coasts down gently by 0.50 m/s with a minor 0.35 m/s rebound
    speeds = [7.15] * 25 + [6.90] * 10 + [6.60] * 10 + [6.95] * 10 + [6.55] * 15
    activated = False
    for v in speeds:
      t += 0.05
      far_corner_model.frameId += 1
      if intent.update(far_corner_model, 2, v, True, t, actual_curvature=0.0):
        activated = True
    self.assertTrue(activated)

  def test_directional_entry_evidence_accepts_curved_rolling_approach(self):
    # First 1.2s is nearly straight, then sharp right corner develops across 1.5..3.0s
    m = N(
      frameId=1,
      position=N(
        t=[0.0, 0.6, 1.2, 1.8, 2.4, 3.0],
        x=[0.0, 3.0, 6.0, 8.8, 10.8, 11.8],
        y=[0.0, 0.01, 0.03, 0.55, 1.6, 3.2],
      ),
      orientation=N(z=[0.0, 0.002, 0.01, 0.14, 0.42, 0.85]),
      action=N(desiredCurvature=0.0),
    )
    self.assertTrue(ManualTurnCommit.directional_entry_evidence(m, 1, 5.0))


import math  # used in test_pre_expiry_refresh_keeps_creeping_turn_alive_past_5s


if __name__ == '__main__':
  unittest.main()
