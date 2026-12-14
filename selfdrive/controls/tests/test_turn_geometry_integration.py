"""Unit and integration tests for low-speed swept-path shaping and end-to-end turn coordination."""
import math
import unittest
from types import SimpleNamespace as N
from unittest.mock import patch

from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.corner_assist import CornerAssist
from openpilot.selfdrive.controls.lib.navigation_turn_commit import CityTurnIntent
from openpilot.selfdrive.controls.lib.turn_geometry_shaping import (
  LowSpeedTurnGeometry,
  rear_offtrack_curvature_limit,
)
from openpilot.selfdrive.controls.lib.turn_propulsion import TurnPropulsionPlan


class TurnGeometryShapingTests(unittest.TestCase):
  def test_rear_offtrack_limits_for_model_s_wheelbase(self):
    k_right = rear_offtrack_curvature_limit(2.96, LowSpeedTurnGeometry.RIGHT_MAX_OFFTRACK_M)
    k_left = rear_offtrack_curvature_limit(2.96, LowSpeedTurnGeometry.LEFT_MAX_OFFTRACK_M)
    self.assertAlmostEqual(k_right, 0.10465, places=4)
    self.assertAlmostEqual(k_left, 0.09397, places=4)
    # Verify exact off-tracking identity R - sqrt(R^2 - L^2) == max_offtrack
    r_right = 1.0 / k_right
    self.assertAlmostEqual(r_right - math.sqrt(r_right**2 - 2.96**2), LowSpeedTurnGeometry.RIGHT_MAX_OFFTRACK_M, places=5)

  def test_left_turn_from_stop_delays_cut_in_and_unwinds_unrestricted(self):
    shaper = LowSpeedTurnGeometry(wheelbase=2.96)
    # Hold stopped at stop line with left blinker
    for _ in range(10):
      out = shaper.update(
        -0.015, v_ego=0.0, actual_curvature=0.0, steering_angle_deg=0.0,
        left_blinker=True, right_blinker=False, lat_active=True,
        steering_pressed=False, city_turn_path=True, dt=0.01,
      )
      self.assertLessEqual(abs(out), 0.032)
      self.assertLessEqual(out, 0.0)

    # Accelerate from stop while model immediately commands aggressive left cut (-0.107)
    outputs = []
    dist = 0.0
    v = 0.5
    curv = 0.0
    for step in range(250):  # 2.5 s rollout
      v = min(5.4, v + 0.025)
      dist += v * 0.01
      out = shaper.update(
        -0.107, v_ego=v, actual_curvature=curv, steering_angle_deg=-curv * 900.0,
        left_blinker=True, right_blinker=False, lat_active=True,
        steering_pressed=False, city_turn_path=True, dt=0.01,
      )
      curv = out
      outputs.append((dist, out))
      if dist < 1.2:
        self.assertGreater(out, -0.055, f'Cut left too sharply at dist={dist:.2f}m: {out}')
      if shaper.entry_release == 0.0:
        self.assertGreaterEqual(out, -0.095, f'Exceeded left entry rear-track limit: {out}')

    # Past stop bar and entry rotation, full requested apex curvature is released
    self.assertAlmostEqual(outputs[-1][1], -0.107, places=4)

    # Unwinding back toward 0 must NEVER be attenuated or delayed by entry shaper
    for target in (-0.060, -0.035, -0.010, 0.0):
      out = shaper.update(
        target, v_ego=6.5, actual_curvature=target, steering_angle_deg=-target * 900.0,
        left_blinker=True, right_blinker=False, lat_active=True,
        steering_pressed=False, city_turn_path=True, dt=0.01,
      )
      self.assertEqual(out, target)

  def test_right_turn_curb_offtrack_bound_and_passthrough_conditions(self):
    shaper = LowSpeedTurnGeometry(wheelbase=2.96)
    out = 0.0
    entry_outs = []
    for _ in range(300):
      out = shaper.update(
        0.150, v_ego=4.8, actual_curvature=out, steering_angle_deg=-out * 900.0,
        left_blinker=False, right_blinker=True, lat_active=True,
        steering_pressed=False, city_turn_path=False, dt=0.01,
      )
      if shaper.entry_release == 0.0:
        entry_outs.append(out)
    self.assertTrue(entry_outs)
    self.assertLessEqual(max(entry_outs), 0.106)
    self.assertAlmostEqual(out, 0.150, places=4)

    # Highway / override / no-blinker non-city pass through 1:1
    for kwargs in (
      dict(v_ego=25.0 * CV.MPH_TO_MS, left_blinker=False, right_blinker=True, steering_pressed=False),
      dict(v_ego=5.0, left_blinker=False, right_blinker=True, steering_pressed=True),
      dict(v_ego=5.0, left_blinker=False, right_blinker=False, steering_pressed=False, city_turn_path=False),
    ):
      s = LowSpeedTurnGeometry(wheelbase=2.96)
      res = s.update(0.05, actual_curvature=0.0, steering_angle_deg=0.0, lat_active=True, dt=0.01, **kwargs)
      self.assertEqual(res, 0.05)

  def test_stop_without_blinker_does_not_delay_later_rolling_turn(self):
    s = LowSpeedTurnGeometry(wheelbase=2.96)
    for _ in range(10):
      s.update(0.0, v_ego=0.0, actual_curvature=0.0, steering_angle_deg=0.0,
               left_blinker=False, right_blinker=False, lat_active=True, steering_pressed=False, dt=0.01)
    for i in range(100):
      s.update(0.0, v_ego=min(5.4, i * 0.06), actual_curvature=0.0, steering_angle_deg=0.0,
               left_blinker=False, right_blinker=False, lat_active=True, steering_pressed=False, dt=0.01)
    curv = 0.0
    for _ in range(12):
      curv = s.update(-0.085, v_ego=5.4, actual_curvature=curv, steering_angle_deg=-curv * 900.0,
                      left_blinker=True, right_blinker=False, lat_active=True,
                      steering_pressed=False, city_turn_path=True, dt=0.01)
    self.assertFalse(s.from_stop)
    self.assertLessEqual(curv, -0.080)

  def test_driver_assist_release_mid_turn_never_collapses_curvature(self):
    s = LowSpeedTurnGeometry(wheelbase=2.96)
    for _ in range(40):
      s.update(-0.075, v_ego=5.0, actual_curvature=-0.068, steering_angle_deg=165.0,
               left_blinker=True, right_blinker=False, lat_active=True,
               steering_pressed=True, city_turn_path=True, dt=0.01)
    out = s.update(-0.073, v_ego=5.4, actual_curvature=-0.068, steering_angle_deg=155.0,
                   left_blinker=True, right_blinker=False, lat_active=True,
                   steering_pressed=False, city_turn_path=True, dt=0.01)
    self.assertAlmostEqual(out, -0.073, places=4)


class TurnIntegrationTests(unittest.TestCase):
  def test_city_turn_intent_primes_model_at_stop_bar_without_delay(self):
    intent = CityTurnIntent()
    straight = N(
      frameId=1,
      position=N(t=[0., 1., 2., 3.], x=[0., 3., 6., 9.], y=[0., 0., 0., 0.]),
      orientation=N(z=[0., 0., 0., 0.]),
      action=N(desiredCurvature=0.0),
    )
    now = 100.0
    for i in range(12):
      straight.frameId = i + 1
      now += 0.05
      active = intent.update(straight, 1, 0.0, True, now, actual_curvature=0.0)
    self.assertTrue(active)
    self.assertTrue(intent.stop_armed)
    self.assertEqual(intent.reason, 'WAITING_FOR_TURN_ENTRY')

    # Rolling past stop bar transitions immediately into active turn
    straight.frameId = 13
    now += 0.05
    self.assertTrue(intent.update(straight, 1, 0.8, True, now, actual_curvature=0.0))
    self.assertIsNotNone(intent.started)

  def test_queue_creep_micro_steering_does_not_suspend_turn(self):
    intent = CityTurnIntent()
    m = N(
      frameId=1,
      position=N(t=[0., 1., 2., 3.], x=[0., 4., 8., 10.], y=[0., -.5, -2., -4.]),
      orientation=N(z=[0., -.1, -.3, -.6]),
      action=N(desiredCurvature=-0.02),
    )
    now = 100.0
    for i in range(10):
      m.frameId = i + 1
      now += 0.05
      intent.update(m, 1, 1.5, True, now, actual_curvature=-0.0085)
    self.assertIsNotNone(intent.started)
    # Slow to a stop at the line after < 10 deg alignment weave -> should stay armed, not suspend
    m.frameId = 20
    now += 0.05
    res = intent.update(m, 1, 0.1, True, now, actual_curvature=-0.001)
    self.assertTrue(res)
    self.assertFalse(intent.physical_turn_started)

  def test_corner_assist_approach_fallback_during_acquire(self):
    ca = CornerAssist()
    ca.config['corner_assist'] = True
    cs = N(
      canValid=True, steeringPressed=False, steeringDisengage=False,
      gasPressed=False, brakePressed=False, brake=0.0, gearShifter='drive',
      vEgo=12.0, steeringAngleDeg=0.0, leftBlinker=True, rightBlinker=False,
      leftBlindspot=False, rightBlindspot=False,
    )
    cc = N(latActive=True, longActive=True)
    model = N(
      frameId=10,
      position=N(t=[0., 1., 2., 3.], x=[0., 10., 18., 22.], y=[0., -0.5, -3.5, -9.0]),
      orientation=N(z=[0., -0.05, -0.35, -0.90]),
      action=N(desiredCurvature=-0.01),
    )
    class SM(dict):
      pass
    now = 100.0
    sm = SM(carState=cs, carControl=cc, modelV2=model)
    sm.valid = sm.alive = {k: True for k in sm}
    sm.logMonoTime = {k: int(now * 1e9) for k in sm}
    decision = {
      'version': 4, 'frame_id': 10, 'received_mono': now, 'city_turns_enabled': True,
      'signal_owner': 'driver', 'source': 'none', 'tap_signal_active': False,
      'synthetic_indicator_request': 'none', 'manual_turn_direction': 1,
      'model_evaluated': True, 'final_desire': 'none',
      'manual_turn_blocked': False, 'manual_turn_phase': 'TURN', 'turn_locked': True,
      'city_turn_plan': {'version': 1, 'id': 1, 'direction': 1, 'phase': 'ACQUIRE',
                         'owner': 'driver', 'profile': None, 'acquired': False,
                         'producer_mono': now, 'frame_id': 10},
    }
    cp = N(steerRatio=15.0, wheelbase=2.96)
    with patch('openpilot.selfdrive.controls.lib.corner_assist.time.monotonic', return_value=now):
      target = ca.prepare(sm, cp, False, 15.0, decision)
    self.assertIsNotNone(target)
    self.assertLess(target, 12.0)

  def test_turn_propulsion_launch_supports_gentle_l_entry_angle(self):
    tp = TurnPropulsionPlan()
    req = tp.update(
      0.0, speed=1.2, target=5.0, actual_curvature=0.002,
      mpc_accel=0.0, model_accel=0.0, upper_accel=1.5, now=100.0,
      ready=True, blocked=False, profile_owned=True,
      turn_assist_enabled=True, steer_angle_deg=18.0,
    )
    self.assertEqual(tp.diagnostic['reason'], 'LAUNCH_TURN_ASSIST')
    self.assertGreater(req, 0.08)
    self.assertLessEqual(req, 0.40)


  def test_rolling_right_turn_entry_rollout_and_curb_clearance(self):
    shaper = LowSpeedTurnGeometry(wheelbase=2.96)
    xs = [float(i) for i in range(10)]
    ys = [0.0 for _ in range(10)]
    tight_curb_model = N(
      position=N(x=xs, y=ys),
      roadEdges=[
        N(x=xs, y=[-3.0] * 10),
        N(x=xs, y=[1.45] * 10),
      ],
    )
    # Initial rolling right turn samples are rollout-shaped below full 0.145 request and capped by tight right edge
    outs = []
    for _ in range(25):
      outs.append(shaper.update(
        0.145, v_ego=5.0, actual_curvature=0.0, steering_angle_deg=0.0,
        left_blinker=False, right_blinker=True, lat_active=True,
        steering_pressed=False, city_turn_path=True, model=tight_curb_model, dt=0.01, enabled=True,
      ))
    self.assertLess(outs[0], 0.08)
    # 1.45 - (0.98 + 0.20) = 0.27m avail offtrack -> limit ~0.0613 m^-1
    self.assertLessEqual(max(outs), 0.065)

    # Unwinding is always unmodified
    unw = shaper.update(
      0.02, v_ego=5.0, actual_curvature=0.05, steering_angle_deg=40.0,
      left_blinker=False, right_blinker=True, lat_active=True,
      steering_pressed=False, city_turn_path=True, model=tight_curb_model, dt=0.01, enabled=True,
    )
    self.assertEqual(unw, 0.02)

    # Left turn is never capped by the right road edge
    shaper_left = LowSpeedTurnGeometry(wheelbase=2.96)
    for _ in range(120):
      left_out = shaper_left.update(
        -0.090, v_ego=5.0, actual_curvature=-0.06, steering_angle_deg=-90.0,
        left_blinker=True, right_blinker=False, lat_active=True,
        steering_pressed=False, city_turn_path=True, model=tight_curb_model, dt=0.01, enabled=True,
      )
    self.assertLessEqual(left_out, -0.088)


if __name__ == '__main__':
  unittest.main(verbosity=2)
