"""Unit tests for the 4 morning-route steering/EPAS fixes."""
import math
import unittest
from types import SimpleNamespace as N
from unittest.mock import Mock, patch

from opendbc.car import Bus
from opendbc.car.car_helpers import interfaces
from opendbc.car.tesla.carcontroller import CarController
from opendbc.car.tesla.preap.carstate import update_preap
from opendbc.car.tesla.values import CarControllerParams
from openpilot.selfdrive.controls.lib.low_speed_path_fallback import (
  LowSpeedPathFallback,
  instant_curvature_from_model,
)


def _make_controller(speed_mps=4.0, left=True, right=False, torque=0.0):
  c = object.__new__(CarController)
  c.CP = N(openpilotLongitudinalControl=False)
  c.frame = 0
  c.apply_angle_last = 0.0
  c.VM = N(calc_curvature=lambda a, v, r: 0.0)
  c.params = N(get_bool=lambda k: True)
  c.low_speed_steering_rate_enabled = True
  c.tap_params = None
  c.tesla_can = Mock()
  c.stock_cc = N(update=Mock(return_value=[]), pcc_event=None)
  c.parked_signal_test = N(update=Mock(return_value=[]))
  c.tap_lane_change = N(update=Mock(return_value=[]))
  c.navigation_signal = N(update=Mock(return_value=[]))
  cs = N(
    hands_on_level=0,
    tap_stalk=N(),
    epas_eac_status="EAC_ACTIVE",
    epas_eac_error_code="EAC_ERROR_IDLE",
    out=N(
      vEgo=speed_mps,
      vEgoRaw=speed_mps,
      leftBlinker=left,
      rightBlinker=right,
      steeringPressed=False,
      steeringTorque=torque,
      canValid=True,
      steeringAngleDeg=0.0,
      steerFaultTemporary=False,
      steerFaultPermanent=False,
    ),
  )
  act = N(steeringAngleDeg=0.0, as_builder=lambda: N(steeringAngleDeg=0.0))
  cc = N(latActive=True, actuators=act)
  return c, cs, cc


def _make_model(k, v_ego=2.0, frame_id=1):
  return N(orientationRate=N(z=[k * max(v_ego, 1.0)]), frameId=frame_id)


class TestEPASRearmAndDetection(unittest.TestCase):
  def test_carstate_exposes_epas_status_and_maps_safety_codes(self):
    CarInterface = interfaces["TESLA_MODEL_S_PREAP"]
    CP = CarInterface.get_params("TESLA_MODEL_S_PREAP", {i: {} for i in range(8)}, [], alpha_long=False, is_release=False, docs=False)
    ci = CarInterface(CP)
    ci.update([])
    epas = ci.can_parsers[Bus.chassis].vl["EPAS_sysStatus"]
    # 0 = EAC_INHIBITED, 3 = HANDS_ON -> not a hard rack fault, but exposed on CS
    epas["EPAS_eacStatus"] = 0
    epas["EPAS_eacErrorCode"] = 3
    st = update_preap(ci.CS, ci.can_parsers)
    self.assertEqual(ci.CS.epas_eac_status, "EAC_INHIBITED")
    self.assertEqual(ci.CS.epas_eac_error_code, "EAC_ERROR_HANDS_ON")
    self.assertFalse(st.steerFaultTemporary)
    # 5 = EAR_ERROR_MAX_STEER_DELTA -> hard rack rejection
    epas["EPAS_eacErrorCode"] = 5
    st = update_preap(ci.CS, ci.can_parsers)
    self.assertTrue(st.steerFaultTemporary)
    # 11 = EAC_ERROR_HIGH_TORSION_SAFETY -> hard rack rejection
    epas["EPAS_eacErrorCode"] = 11
    st = update_preap(ci.CS, ci.can_parsers)
    self.assertTrue(st.steerFaultTemporary)
    # 4 = TMP_FAULT -> recovered via re-arm pulse, not instant hard fault popup
    epas["EPAS_eacErrorCode"] = 4
    st = update_preap(ci.CS, ci.can_parsers)
    self.assertFalse(st.steerFaultTemporary)

  def test_stuck_inhibited_triggers_type0_rearm_pulse_and_recovers(self):
    c, cs, cc = _make_controller(speed_mps=2.0)
    cs.epas_eac_status = "EAC_INHIBITED"
    cs.epas_eac_error_code = "EAC_ERROR_HANDS_ON"
    cs.out.steeringAngleDeg = 168.0
    cc.actuators.steeringAngleDeg = 120.0
    with patch("opendbc.car.tesla.carcontroller.apply_steer_angle_limits_vm", side_effect=lambda t, *a: t), \
         patch("opendbc.car.tesla.carcontroller.get_max_angle_vm", return_value=360.0):
      # First 9 send ticks (18 ctrl frames): still enabled
      for _ in range(18):
        c._update_preap(cc, cs)
      self.assertTrue(c.tesla_can.create_steering_control.call_args.args[2])
      # 10th send tick: pulse drops to False and syncs angle to measured 168.0
      c._update_preap(cc, cs)
      c._update_preap(cc, cs)
      args = c.tesla_can.create_steering_control.call_args.args
      self.assertFalse(args[2])
      self.assertAlmostEqual(args[1], 168.0)
      self.assertTrue(c.steering_recovery_needed)
      # Next 4 send ticks stay False (5 total = 0.10 s), then re-enables
      enables = []
      for _ in range(12):
        c._update_preap(cc, cs)
        if c.frame % 2 == 1:
          enables.append(c.tesla_can.create_steering_control.call_args.args[2])
      self.assertEqual(enables[:4], [False, False, False, False])
      self.assertTrue(enables[4])
      # Clearing to EAC_ACTIVE resets counter
      cs.epas_eac_status = "EAC_ACTIVE"
      cs.epas_eac_error_code = "EAC_ERROR_IDLE"
      c._update_preap(cc, cs)
      c._update_preap(cc, cs)
      self.assertEqual(c.epas_inhib_frames, 0)


class TestQuietHandoverDeadZone(unittest.TestCase):
  def test_low_speed_releases_at_2_9_nm_but_holds_at_3_8_nm(self):
    c, cs, cc = _make_controller(speed_mps=4.0, left=True, torque=0.0)  # ~9 mph -> threshold 5.0 -> quiet <= 3.5
    with patch("opendbc.car.tesla.carcontroller.apply_steer_angle_limits_vm", side_effect=lambda t, *a: t), \
         patch("opendbc.car.tesla.carcontroller.get_max_angle_vm", return_value=360.0):
      # Seed WheelMotion ready
      for _ in range(12):
        c._update_preap(cc, cs)
      # Trigger handover with brief >5 Nm pulse
      cs.out.steeringTorque = 5.5
      cs.out.steeringPressed = True
      c._update_preap(cc, cs)
      self.assertTrue(c.steering_handover.pending)
      # Torque drops to 2.9 Nm (the old dead zone that stalled 000005f9--4!)
      cs.out.steeringPressed = False
      cs.out.steeringTorque = 2.9
      for _ in range(55):
        c._update_preap(cc, cs)
      self.assertFalse(c.steering_handover.pending)
      # Re-trigger and hold at 3.8 Nm -> must stay latched!
      cs.out.steeringPressed = True
      cs.out.steeringTorque = 5.5
      c._update_preap(cc, cs)
      cs.out.steeringPressed = False
      cs.out.steeringTorque = 3.8
      for _ in range(60):
        c._update_preap(cc, cs)
      self.assertTrue(c.steering_handover.pending)


class TestAlignedTurnRateEnvelopes(unittest.TestCase):
  def test_non_blinker_never_slower_than_stock(self):
    captured = []
    def spy(target, prev, speed, meas, active, limits, vm):
      captured.append(limits.ANGLE_LIMITS.MAX_ANGLE_RATE)
      return target
    c, cs, cc = _make_controller(speed_mps=2.5, left=False, right=False)  # ~5.6 mph, no blinker
    with patch("opendbc.car.tesla.carcontroller.apply_steer_angle_limits_vm", side_effect=spy):
      c._update_preap(cc, cs)
    self.assertGreaterEqual(captured[-1], CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE)

  def test_turn_profile_aligned_20_22_mph_and_8_deg_release(self):
    rates = []
    def spy(target, prev, speed, meas, active, limits, vm):
      rates.append(limits.ANGLE_LIMITS.MAX_ANGLE_RATE)
      return target
    # At 19.5 mph with blinker: boosted turn profile active
    c, cs, cc = _make_controller(speed_mps=19.5 / 2.236936, left=True)
    with patch("opendbc.car.tesla.carcontroller.apply_steer_angle_limits_vm", side_effect=spy):
      c._update_preap(cc, cs)
      self.assertGreater(rates[-1], 7.0)
      self.assertEqual(c.low_speed_turn_exit_timer, 150)
      # Blinker cancels mid-turn at 12 deg -> exit timer stays alive (8 deg release!)
      cs.out.leftBlinker = False
      cs.out.steeringAngleDeg = 12.0
      cc.actuators.steeringAngleDeg = 12.0
      c._update_preap(cc, cs)
      self.assertGreater(c.low_speed_turn_exit_timer, 0)
      self.assertGreater(rates[-1], 7.0)
      # Angle drops below 8 deg -> releases cleanly
      cs.out.steeringAngleDeg = 7.5
      cc.actuators.steeringAngleDeg = 7.5
      c._update_preap(cc, cs)
      self.assertEqual(c.low_speed_turn_exit_timer, 0)
      # At 21.0 mph without prior latch: does NOT start new turn profile
      cs.out.vEgo = cs.out.vEgoRaw = 21.0 / 2.236936
      cs.out.leftBlinker = True
      c._update_preap(cc, cs)
      self.assertEqual(c.low_speed_turn_exit_timer, 0)
      self.assertEqual(rates[-1], CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE)


class TestLowSpeedPathFallback(unittest.TestCase):
  def test_instant_curvature_matches_yaw_rate_over_speed(self):
    m = _make_model(0.15, v_ego=3.0)
    k = instant_curvature_from_model(m, 3.0)
    self.assertAlmostEqual(k, 0.15, places=5)
    self.assertIsNone(instant_curvature_from_model(N(orientationRate=N(z=[])), 3.0))

  def test_rescues_lagging_and_wrong_way_turns(self):
    fb = LowSpeedPathFallback(confirm_frames=3)
    m = _make_model(0.18, v_ego=2.0)  # sharp right turn (ori_z = 0.36 rad/s)
    out = -0.012
    for fid in range(1, 5):
      m.frameId = fid
      for _ in range(5):
        out = fb.update(-0.012, 2.0, m, False, True, True, False, dt=0.01, enabled=True)
    self.assertGreater(out, 0.04)
    self.assertLessEqual(out, 0.20)
    # Run another 0.5 s -> converges cleanly to 0.18
    for fid in range(5, 16):
      m.frameId = fid
      for _ in range(5):
        out = fb.update(-0.012, 2.0, m, False, True, True, False, dt=0.01, enabled=True)
    self.assertAlmostEqual(out, 0.18, places=3)
    # Straight approach (ori_z = 0) stays completely quiet
    m_straight = _make_model(0.0, v_ego=2.0, frame_id=99)
    fb.reset()
    self.assertEqual(fb.update(0.01, 2.0, m_straight, False, True, True, False), 0.01)

  def test_inactive_on_stop_high_speed_no_blinker_override_wrong_sign(self):
    fb = LowSpeedPathFallback(confirm_frames=3)
    m = _make_model(0.20)
    # Stopped
    self.assertEqual(fb.update(0.01, 0.0, m, False, True, True, False), 0.01)
    # Above 12 mph
    self.assertEqual(fb.update(0.01, 6.0, m, False, True, True, False), 0.01)
    # No blinker
    self.assertEqual(fb.update(0.01, 2.5, m, False, False, True, False), 0.01)
    # Driver override
    self.assertEqual(fb.update(0.01, 2.5, m, False, True, True, True), 0.01)
    # Opposite sign (left blinker, right visual path)
    for fid in range(1, 10):
      m.frameId = fid
      self.assertEqual(fb.update(0.01, 2.5, m, True, False, True, False), 0.01)
    # Action already matching path (no lag)
    for fid in range(1, 10):
      m.frameId = fid
      self.assertEqual(fb.update(0.18, 2.5, m, False, True, True, False), 0.18)


if __name__ == "__main__":
  unittest.main()
