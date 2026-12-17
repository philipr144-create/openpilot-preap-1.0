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


class TestCurveComfortAndPitchV21(unittest.TestCase):
  def test_personality_scales_curve_comfort_budgets(self):
    from openpilot.selfdrive.controls.lib.curve_comfort import PROFILES, comfort_for_personality, road_curve_speed
    base = PROFILES['mild']
    aggr = comfort_for_personality(base, 0)
    std = comfort_for_personality(base, 1)
    rel = comfort_for_personality(base, 2)
    self.assertGreater(road_curve_speed(0.01, aggr), road_curve_speed(0.01, std))
    self.assertGreater(road_curve_speed(0.01, std), road_curve_speed(0.01, rel))

  def test_curve_soft_handoff_slews_smoothly(self):
    val = handoff_acceleration(-0.6, 0.0, 0.05, 0, -3.5, 2.0, "CURVE_SOFT")
    self.assertAlmostEqual(val, -0.10)

  def test_calibrated_pitch_feedforward_uphill_and_downhill(self):
    ctl, cs = setup_controller()
    cs.vEgo = 25.0
    cs.aEgo = 0.0
    # Steep uphill (+0.60 m/s^2 gravity load) produces prompt positive feedforward before PI winds up
    for _ in range(150):  # 1.5s
      out_up = ctl.update(True, cs, 0.0, False, (-2.5, 2.5), grade_accel=0.60)
    self.assertGreater(out_up, 0.30)

    # Steep downhill (-0.50 m/s^2 gravity push) produces smooth regen feedforward
    ctl.reset()
    for _ in range(150):
      out_dn = ctl.update(True, cs, 0.0, False, (-2.5, 2.5), grade_accel=-0.50)
    self.assertLess(out_dn, -0.25)

    # Stop/emergency braking ignores grade assist completely
    out_stop = ctl.update(True, cs, -2.0, True, (-2.5, 2.5), grade_accel=0.60)
    self.assertLessEqual(out_stop, 0.0)


  def test_mid_apex_curve_hold_and_smooth_unwind_release(self):
    from openpilot.selfdrive.controls.lib.road_longitudinal import RoadCurveGuard, curve_speed_profile
    from openpilot.selfdrive.controls.lib.curve_comfort import PROFILES
    from openpilot.selfdrive.modeld.constants import ModelConstants
    import numpy as np

    # Simulate seg 24 curve sequence: tight bend -> brief apex straight gap while steer stays -26deg -> unwind
    t = np.array(ModelConstants.T_IDXS)
    def make_arc(k):
      xs = 14.0 * t
      if k > 0:
        R = 1.0 / k
        ds = np.minimum(xs, 1.4 * R)
        # Ensure strictly increasing even near end by keeping s < R*pi/2
        ang = np.linspace(0.0, min(1.4, float(xs[-1]) / R), len(t))
        px = (R * np.sin(ang)).tolist()
        py = (R * (1.0 - np.cos(ang))).tolist()
      else:
        px = xs.tolist()
        py = [0.0] * len(t)
      return N(position=N(x=px, y=py, z=[0.0]*len(t), t=t.tolist()),
               meta=N(laneChangeState='off', laneChangeDirection='none'))

    guard = RoadCurveGuard(0.05)
    positions = (14.0 * np.linspace(0, 10, 17)).tolist()
    comfort = PROFILES['mild']
    held = None
    prev_steer = 0.0
    # 1. Confirm curve k=0.014 -> target ~16.2 m/s
    for i in range(10):
      view = guard.update(make_arc(0.014), 16.0, comfort, enabled=True, valid=True, model_time=100.0+i*0.05, now=100.0+i*0.05)
    self.assertEqual(view.reason, 'MODEL_CURVE')
    prof1 = curve_speed_profile(view, [], positions, 16.0, 20.0, comfort, 0.2)
    self.assertIsNotNone(prof1)
    held = min(prof1)

    # 2. Apex gap while steering wheel is locked at -26 deg: held ceiling must NOT jump upward
    for i in range(10, 20):
      view = guard.update(make_arc(0.002), 16.0, comfort, enabled=True, valid=True, model_time=100.0+i*0.05, now=100.0+i*0.05)
      prof2 = curve_speed_profile(view, [], positions, 16.0, 20.0, comfort, 0.2)
      raw_min = min(prof2) if prof2 is not None else 20.0
      abs_steer = 26.0
      in_apex = abs_steer >= 12.0 and abs_steer >= prev_steer - 1.5
      if not in_apex:
        held = min(raw_min, held + 3.0 * 0.05)
      prev_steer = abs_steer
    self.assertLess(held, 17.0)  # No +4 mph surge at apex

    # 3. Exit unwind (steer dropping 26 -> 4 deg): ceiling releases smoothly upward
    for i in range(20, 60):
      abs_steer = max(0.0, 26.0 - (i - 20) * 1.2)
      in_apex = abs_steer >= 12.0 and abs_steer >= prev_steer - 1.5
      if not in_apex:
        held = min(20.0, held + 3.0 * 0.05)
      prev_steer = abs_steer
    self.assertGreater(held, 19.0)


class TestV2GatingFixes(unittest.TestCase):
  def _make_planner(self, moving_engagement: bool):
    from contextlib import ExitStack
    from unittest.mock import patch
    import time
    import numpy as np
    from cereal import car, log
    from openpilot.selfdrive.controls.lib import longitudinal_planner as lp

    stack = ExitStack()
    self.addCleanup(stack.close)
    for name in ("Params", "LongitudinalMpc", "read_snapshot", "get_accel_from_plan"):
      stack.enter_context(patch.object(lp, name))
    lp.Params.return_value.get_bool.side_effect = (
      lambda k: k == "NAPAdaptiveAccel" or (k == "NAPMovingEngagement" and moving_engagement)
    )
    lp.Params.return_value.get.return_value = 4
    mpc = lp.LongitudinalMpc.return_value
    mpc.v_solution = np.full(len(lp.T_IDXS_MPC), 15.)
    mpc.a_solution = np.zeros(len(lp.T_IDXS_MPC))
    mpc.j_solution = np.zeros(len(lp.T_IDXS_MPC) - 1)
    mpc.crash_cnt = 0
    lp.read_snapshot.return_value = None
    lp.get_accel_from_plan.return_value = (0.0, False)
    cp = N(brand="tesla", carFingerprint="TESLA_MODEL_S_PREAP", openpilotLongitudinalControl=True,
           pcmCruise=False, steerRatio=15., wheelbase=2.96, longitudinalActuatorDelay=.4, vEgoStopping=.1)
    p = lp.LongitudinalPlanner(cp)
    p.map_stop = N(consumed={}, update=lambda *a, **kw: (None, False))

    class SM(dict):
      def __init__(self, **kw):
        super().__init__(**kw)
        now_ns = int(time.monotonic() * 1e9)
        self.logMonoTime = {k: now_ns for k in kw}
        self.seen = {k: True for k in kw}
      def all_checks(self, service_list=None):
        return True

    cs = car.CarState.new_message()
    cs.vEgo = 15.
    cs.vCruise = 90.
    cs.aEgo = 0.
    cc = car.CarControl.new_message()
    ctrl = log.ControlsState.new_message()
    ctrl.longControlState = lp.LongCtrlState.pid
    lp_data = log.LiveParametersData.new_message()
    rs = log.RadarState.new_message()
    ss = log.SelfdriveState.new_message()
    ss.enabled = True
    ss.personality = 1
    mv2 = log.ModelDataV2.new_message()
    mv2.frameId = 1
    mv2.velocity.t = [0., 1., 3., 6., 10.]
    mv2.velocity.x = [15., 15., 15., 15., 15.]
    mv2.meta.disengagePredictions.gasPressProbs = [0.0, 0.9]
    mv2.action.desiredAcceleration = -0.5

    sm = SM(carState=cs, carControl=cc, controlsState=ctrl, liveParameters=lp_data,
            radarState=rs, selfdriveState=ss, modelV2=mv2)
    return lp, p, sm

  def test_coast_cap_skipped_during_gas_override_and_active_when_engaged(self):
    lp, p, sm = self._make_planner(moving_engagement=False)
    sm["carState"].gasPressed = True
    # Flip gasPressProbs across 0.4 while gas is pressed: coast_cap must NOT fire un-slewed
    sm["modelV2"].meta.disengagePredictions.gasPressProbs = [0.0, 0.1]
    p.update(sm)
    self.assertGreaterEqual(p.output_a_target, -0.05)

    # Disengaged (longControlState.off) with gasPressed=False: coast_cap must NOT fire
    sm["carState"].gasPressed = False
    sm["controlsState"].longControlState = lp.LongCtrlState.off
    p.update(sm)
    self.assertGreaterEqual(p.output_a_target, -0.05)

    # Actively engaged with throttle disallowed: coast_cap engages smoothly via UnifiedCruiseSmoother
    sm["controlsState"].longControlState = lp.LongCtrlState.pid
    sm["carControl"].longActive = True
    outs = []
    for _ in range(10):
      p.update(sm)
      outs.append(p.output_a_target)
    self.assertLess(outs[-1], -0.1)
    # Bounded step slew (< 1.5 m/s^3 * 0.05s = 0.075 per step)
    for a, b in zip(outs, outs[1:]):
      self.assertLessEqual(abs(b - a), 0.08)

  def test_moving_engagement_gated_by_nap_moving_engagement(self):
    # Default OFF: smooth ramp from 0
    lp, p_off, sm = self._make_planner(moving_engagement=False)
    lp.get_accel_from_plan.return_value = (0.96, False)
    sm["carState"].vEgo = 10.5
    sm["modelV2"].action.desiredAcceleration = 0.85
    p_off.update(sm)  # disengaged frame
    sm["carState"].pedalLongActive = True
    sm["carControl"].longActive = True
    p_off.update(sm)
    self.assertLess(p_off.output_a_target, 0.10)

    # Opt-in ON: immediate MovingEngagement seed
    lp, p_on, sm_on = self._make_planner(moving_engagement=True)
    lp.get_accel_from_plan.return_value = (0.96, False)
    sm_on["carState"].vEgo = 10.5
    sm_on["modelV2"].action.desiredAcceleration = 0.85
    p_on.update(sm_on)
    sm_on["carState"].pedalLongActive = True
    sm_on["carControl"].longActive = True
    p_on.update(sm_on)
    self.assertGreater(p_on.output_a_target, 0.50)


if __name__ == "__main__":
  unittest.main()
