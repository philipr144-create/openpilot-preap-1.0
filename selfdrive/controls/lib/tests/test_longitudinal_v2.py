"""Longitudinal V2 regression, safety, and smoothness verification tests."""
import math
import unittest
from types import SimpleNamespace as N

from opendbc.car.tesla.preap.ff_table_default import ACCEL_BP, DEFAULT_TABLE, NEUTRAL_DI, SPEED_BP
from opendbc.car.tesla.preap.pitch_grade_assist import PitchGradeAssist
from openpilot.selfdrive.controls.lib.acceleration_handoff import (
  MovingEngagement,
  UnifiedCruiseSmoother,
  braking_priority,
  handoff_acceleration,
)
from openpilot.selfdrive.controls.lib.longcontrol import (
  preap_tracking_error,
)
from openpilot.selfdrive.controls.tests.test_preap_longcontrol import setup_controller


class TestFFCalibrationAndPitch(unittest.TestCase):
  def test_ff_table_monotonic_and_smooth_highway_slopes(self):
    i_neg02 = ACCEL_BP.index(-0.2)
    i_0 = ACCEL_BP.index(0.0)
    i_pos02 = ACCEL_BP.index(0.2)
    i_pos05 = ACCEL_BP.index(0.5)
    for si, v in enumerate(SPEED_BP):
      row = DEFAULT_TABLE[si]
      for ai in range(len(row) - 1):
        self.assertLessEqual(row[ai], row[ai + 1], f"non-monotonic at v={v}, idx={ai}")
      if 20.0 <= v <= 32.0:
        # -0.2 m/s^2 must enter regen cleanly below NEUTRAL_DI
        self.assertLess(row[i_neg02], NEUTRAL_DI[si], f"-0.2 should enter regen at v={v}")
        # Prevent excessive 0..+0.2 gain cliff (old v=26 bug had 29.35 DI/(m/s^2))
        slope = (row[i_pos02] - row[i_0]) / 0.2
        self.assertLess(slope, 18.0, f"slope spike at v={v}: {slope}")
        self.assertGreater(slope, 10.0)
        slope_hi = (row[i_pos05] - row[i_pos02]) / 0.3
        self.assertLess(slope_hi, 16.0)

  def test_pitch_grade_assist_requires_calibration_and_slews_on_disarm(self):
    import json
    import tempfile
    from pathlib import Path

    with tempfile.TemporaryDirectory() as td:
      ver = Path(td) / "nap_settings.json"
      ver.write_text(json.dumps({"pitch_assist_verified": False}))

      class FakeParams:
        def get_bool(self, k):
          return k == "NAPPredictiveGrade"
        def get(self, k, return_default=False):
          return 2 if k == "NAPPitchAssistMode" else 0

      pga = PitchGradeAssist(dt=0.02, params=FakeParams(), verification_file=str(ver))
      # Toggle alone must NOT arm unverified pitch compensation
      out = pga.update([0.0, 0.03, 0.0], 25.0, 0.0, allowed=True)
      self.assertFalse(pga.armed)
      self.assertEqual(out, 0.0)

      # Verified config slews up cleanly when steady, and slews down (no instant drop) when unsteady
      ver.write_text(json.dumps({"pitch_assist_verified": True, "pitch_reference_offset_rad": 0.016}))
      pga.refresh_settings(); pga.reset()
      self.assertTrue(pga.armed)
      for _ in range(400):
        out = pga.update([0.0, 0.05, 0.0], 25.0, 0.05, allowed=True)
      self.assertGreater(out, 0.05)
      # Unsteady accel (> 0.35): must slew down, not snap to 0.0 in 1 step
      out_next = pga.update([0.0, 0.05, 0.0], 25.0, 0.80, allowed=True)
      self.assertGreater(out_next, 0.0)
      self.assertLess(out - out_next, 0.01)


class TestUnifiedHandoffV2(unittest.TestCase):
  def test_ordinary_cruise_decel_does_not_bypass_smoothing(self):
    model = N(action=N(desiredAcceleration=0.0), velocity=N(t=[0., 1., 3., 6., 10.], x=[25.4] * 5))
    # Near set speed with negative request stays ORDINARY (previously triggered SPEED_CEILING)
    reason = braking_priority(
      model=model, speed=25.4, request=-0.15, mpc=-0.15,
      has_lead=False, stop=False, force_decel=False,
      effective_speed=25.5, driver_speed=25.5,
    )
    self.assertEqual(reason, "ORDINARY")

    # Genuine driver overspeed > driver_speed + 0.5 still triggers SPEED_CEILING
    reason_over = braking_priority(
      model=model, speed=26.1, request=-0.30, mpc=-0.30,
      has_lead=False, stop=False, force_decel=False,
      effective_speed=25.5, driver_speed=25.5,
    )
    self.assertEqual(reason_over, "SPEED_CEILING")

    # Lowered map/curve effective speed still triggers SPEED_CEILING
    reason_curve = braking_priority(
      model=model, speed=20.0, request=-0.30, mpc=-0.30,
      has_lead=False, stop=False, force_decel=False,
      effective_speed=18.0, driver_speed=25.5,
    )
    self.assertEqual(reason_curve, "SPEED_CEILING")

  def test_smooth_capture_taper_and_lead_soft_slew(self):
    smoother = UnifiedCruiseSmoother()
    prev = 0.25
    gaps = [0.6, 0.4, 0.2, 0.05]
    vals = []
    for g in gaps:
      val = smoother.update(0.6, prev, 0.05, 0, 25.0 - g, 25.0, 0.0, -3.5, 2.0)
      vals.append(val)
      prev = val
    # Progressive taper near set speed without abrupt cliff
    self.assertLess(vals[-1], vals[0])
    self.assertGreaterEqual(vals[-1], 0.0)

    # LEAD_SOFT slews cleanly at 3.0 m/s^3 while STOP and LEAD_BRAKING remain immediate
    soft = handoff_acceleration(-1.0, 0.0, 0.05, 0, -3.5, 2.0, "LEAD_SOFT")
    self.assertAlmostEqual(soft, -0.15)
    urgent = handoff_acceleration(-1.5, 0.0, 0.05, 0, -3.5, 2.0, "LEAD_BRAKING")
    self.assertEqual(urgent, -1.5)
    stop_val = handoff_acceleration(-2.5, 0.0, 0.05, 0, -3.5, 2.0, "STOP")
    self.assertEqual(stop_val, -2.5)


class TestLongControlV2(unittest.TestCase):
  def test_symmetric_tracking_error_and_step_protection(self):
    # Steady target: symmetric tracking outside deadband
    self.assertLess(preap_tracking_error(0.10, 0.30, 0.10), -0.15)
    self.assertGreater(preap_tracking_error(0.30, 0.10, 0.30), 0.15)
    # Rapid positive step: no positive P-spike ahead of drivetrain lag
    self.assertEqual(preap_tracking_error(0.50, 0.00, 0.00), 0.0)
    # Rapid negative braking step: no negative P-spike ahead of drivetrain lag
    self.assertEqual(preap_tracking_error(-1.50, 0.00, 0.00), 0.0)

  def test_sustained_opposite_error_unwinds_trapped_negative_trim(self):
    ctl, cs = setup_controller()
    ctl.pid.i = -0.35
    cs.vEgo = 25.0
    cs.aEgo = -0.30  # Real decel exceeds a_target=-0.05 -> positive error (+0.25)
    for _ in range(40):  # 0.40s -> >= 0.25s sustained confirm
      ctl.update(True, cs, -0.05, False, (-2.5, 2.5))
    self.assertGreater(ctl.pid.i, -0.26)


if __name__ == "__main__":
  unittest.main()
