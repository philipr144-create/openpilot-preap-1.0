"""Run the existing geometry, tracking and dip-hold statements without CAN or a manager."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace as N
import unittest

from openpilot.selfdrive.controls.lib.dynamic_turn_tracking import DynamicTurnTracking
from openpilot.selfdrive.controls.lib.turn_geometry_shaping import LowSpeedTurnGeometry
from openpilot.selfdrive.controls.tests.test_dynamic_turn_tracking import model, plan


def pipeline():
  source = Path(__file__).resolve().parents[1] / 'controlsd.py'
  tree = ast.parse(source.read_text())
  body = next(node.body for node in ast.walk(tree) if isinstance(node, ast.FunctionDef)
              and any(isinstance(n, ast.Assign) and isinstance(n.value, ast.Call)
                      and ast.unparse(n.value.func) == 'clip_curvature' for n in node.body))
  start = next(i for i,n in enumerate(body) if 'self.low_speed_turn_geometry.update(' in ast.unparse(n))
  end = next(i for i,n in enumerate(body) if isinstance(n,ast.Assign) and isinstance(n.value,ast.Call)
             and ast.unparse(n.value.func) == 'clip_curvature')
  constants = [n for n in tree.body if isinstance(n,ast.Assign)
               and ast.unparse(n.targets[0]).startswith('NAP_TURN_RATE_')]
  snippet = ast.Module(body=constants+body[start:end], type_ignores=[])
  return compile(snippet, str(source), 'exec')


class RollingLimitTest(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.code = pipeline()

  def setUp(self):
    self.ctl = N(low_speed_turn_geometry=LowSpeedTurnGeometry(), dynamic_turn_tracking=DynamicTurnTracking(),
                 dynamic_turn_tracking_enabled=True, curvature=.01, desired_curvature=0.,
                 nap_turn_rate_assist_active=False, _midturn_dip_ticks=0,
                 CP=N(carFingerprint='TESLA_MODEL_S_PREAP'))
    self.ctl.sm = type('SM',(),dict(frame=1,all_checks=lambda *_:True,
                                  __getitem__=lambda *_:N(calStatus=1)))()

  def step(self,i,k=.12, *,city=True,pressed=False,speed=5.,gap=1.30,exit_seen=False):
    from openpilot.common.constants import CV
    m=model(k,.2,i+1)
    m.roadEdges=[m.laneLines[1],N(x=m.position.x,y=[gap]*41)]
    cs=N(vEgo=speed,steeringAngleDeg=-20.,leftBlinker=k<0,rightBlinker=k>0,steeringPressed=pressed,
         canValid=True,steerFaultTemporary=False,steerFaultPermanent=False,brakePressed=False,
         leftBlindspot=False,rightBlindspot=False)
    env=dict(self=self.ctl,CS=cs,CC=N(latActive=True),CV=CV,model_v2=m,city_turn_path=city,
             decision=None,new_desired_curvature=k,DT_CTRL=.01,lp=N(valid=True,roll=0.,angleOffsetDeg=0.),
             time=N(monotonic=lambda:i*.01),log=N(LiveCalibrationData=N(Status=N(calibrated=1))),
             paired_turn_plan=lambda *_:plan(i*.01,i+1,1 if k<0 else 2),
             one_blinker=True,manual_city_intent=False,math=math,
             ManualTurnCommit=N(turn_exit_evidence=lambda *_:exit_seen))
    self.ctl.VM=N(calc_curvature=lambda angle,*_: angle/35.)
    exec(self.code,env)
    return env['tracking_base'],env['new_desired_curvature']

  def test_tracking_cannot_add_back_curb_limit(self):
    for i in range(35):
      base,final=self.step(i)
    self.assertGreater(self.ctl.dynamic_turn_tracking.extra_accel,0.)
    self.assertLess(base,.03)
    self.assertEqual(final,base)

  def test_hold_cannot_restore_tighter_request_than_rolling_limit(self):
    self.ctl.desired_curvature=.06
    base,final=self.step(0)
    self.assertEqual(self.ctl._midturn_dip_ticks,1)
    self.assertEqual(final,base)

  def test_clear_turn_keeps_tracking(self):
    for i in range(20):
      base,final=self.step(i,.015,gap=3.)
    self.assertGreater(final,base)

  def test_driver_override_resets_limit(self):
    self.step(0)
    base,final=self.step(1,.06,pressed=True)
    self.assertEqual((base,final),(.06,.06))

  def test_unwind_and_smaller_correction_pass_through(self):
    for i in range(35):
      self.step(i)
    self.ctl.curvature=.06
    self.ctl.dynamic_turn_tracking.reset('test')
    base,final=self.step(35,.012,exit_seen=True)
    self.assertEqual(base,.012)
    self.assertLess(final,base)

  def test_left_and_right_limits_only_reduce_same_direction(self):
    for sign in (-1,1):
      self.setUp()
      self.ctl.curvature=sign*.01
      base,final=self.step(0,.12*sign)
      g=self.ctl.low_speed_turn_geometry
      self.assertTrue(0 < sign*final <= sign*base)
      self.assertEqual(g.constrain_rolling_entry(base*2),base)
      for target in (base*.7,-base*2,0.):
        self.assertEqual(g.constrain_rolling_entry(target),target)
      self.step(1,.12*sign,city=False)
      self.assertIsNone(g.rolling_entry_limit)

  def test_stop_origin_exempt_after_eight_metres(self):
    self.step(0,.012,speed=0.)
    for i in range(1,170):
      self.step(i,.012)
    self.step(170,.12)
    g=self.ctl.low_speed_turn_geometry
    self.assertFalse(g.from_stop)
    self.assertTrue(g.started_stopped)
    self.assertIsNone(g.rolling_entry_limit)

  def test_cancel_and_high_speed_clear_the_bound(self):
    for gate in (dict(city=False),dict(pressed=True),dict(speed=12.)):
      self.step(0)
      self.assertIsNotNone(self.ctl.low_speed_turn_geometry.rolling_entry_limit)
      self.step(1,**gate)
      self.assertIsNone(self.ctl.low_speed_turn_geometry.rolling_entry_limit)

  def test_unsignaled_city_reversal_after_stop_rollout_clears_started_stopped(self):
    g = self.ctl.low_speed_turn_geometry
    g.update(-0.012, v_ego=0.0, actual_curvature=0.0, steering_angle_deg=0.0,
             left_blinker=True, right_blinker=False, lat_active=True,
             steering_pressed=False, city_turn_path=True, dt=0.01, enabled=True)
    self.assertTrue(g.started_stopped)
    for _ in range(170):
      g.update(-0.012, v_ego=5.0, actual_curvature=-0.012, steering_angle_deg=0.0,
               left_blinker=False, right_blinker=False, lat_active=True,
               steering_pressed=False, city_turn_path=True, dt=0.01, enabled=True)
    self.assertFalse(g.from_stop)
    g.update(0.12, v_ego=5.0, actual_curvature=0.01, steering_angle_deg=0.0,
             left_blinker=False, right_blinker=False, lat_active=True,
             steering_pressed=False, city_turn_path=True, dt=0.01, enabled=True)
    self.assertFalse(g.started_stopped)

  def test_rolling_entry_phase_rate_shaped_then_releases(self):
    from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
    # Rolling left entry at 6.5 m/s builds up gently (~0.06 rad/m/s initially) instead of
    # snapping at full speed, then ramps toward NAP_TURN_RATE_IN (0.32) past initial yaw/dist.
    early_steps = []
    self.ctl.desired_curvature = 0.0
    self.ctl.curvature = 0.0
    for i in range(30):
      base, final = self.step(i, -0.045, speed=6.5, gap=3.0)
      clipped, _ = clip_curvature(
        6.5, self.ctl.desired_curvature, final, 0.0,
        max_curvature_rate_override=self.ctl.low_speed_turn_geometry.rolling_entry_rate(6.5, 0.32),
        allow_below_stock_rate=True,
      )
      self.ctl.desired_curvature = clipped
      self.ctl.curvature = clipped
      early_steps.append(abs(clipped))
    # First tick starts well below full -0.045 and below stock 5.0/6.5^2 (~0.118/s -> 0.00118/tick)
    self.assertLess(early_steps[0], 0.0010)
    self.assertGreater(early_steps[0], 0.0005)
    # After sufficient travel and rotation, phase rate ramps up and reaches the full turn request
    for i in range(30, 150):
      _, final = self.step(i, -0.045, speed=6.5, gap=3.0)
      clipped, _ = clip_curvature(
        6.5, self.ctl.desired_curvature, final, 0.0,
        max_curvature_rate_override=self.ctl.low_speed_turn_geometry.rolling_entry_rate(6.5, 0.32),
        allow_below_stock_rate=True,
      )
      self.ctl.desired_curvature = clipped
      self.ctl.curvature = clipped
    self.assertAlmostEqual(self.ctl.desired_curvature, -0.045, places=4)
    # Stop-bar launches and exit unwinds do not use rolling phase throttling
    stop_g = LowSpeedTurnGeometry()
    stop_g.update(0.02, v_ego=0.0, actual_curvature=0.0, steering_angle_deg=0.0,
                  left_blinker=False, right_blinker=True, lat_active=True,
                  steering_pressed=False, city_turn_path=True, dt=0.01)
    self.assertIsNone(stop_g.rolling_entry_rate(6.0))

    # Pre-intersection lane taper (>11 m at low curvature, <2 deg yaw) must not exhaust entry rate
    approach_g = LowSpeedTurnGeometry()
    for _ in range(200):  # ~14 m at 7 m/s with steering held nearly straight
      approach_g.update(0.010, v_ego=7.0, actual_curvature=0.0, steering_angle_deg=0.0,
                        left_blinker=False, right_blinker=True, lat_active=True,
                        steering_pressed=False, city_turn_path=True, dt=0.01)
    self.assertGreater(approach_g.turn_dist, 11.0)
    self.assertAlmostEqual(approach_g.rolling_entry_rate(7.0, 0.32), 0.06, places=4)

  def test_noisy_road_edge_dip_never_jerks_and_release_ramps_smoothly(self):
    g = self.ctl.low_speed_turn_geometry
    xs = [float(i) for i in range(10)]
    ys = [0.0 for _ in range(10)]
    clear_model = N(position=N(x=xs, y=ys), roadEdges=[N(x=xs, y=[-3.0]*10), N(x=xs, y=[3.0]*10)], roadEdgeStds=[0.8, 0.8])
    dip_model = N(position=N(x=xs, y=ys), roadEdges=[N(x=xs, y=[-3.0]*10), N(x=xs, y=[1.20]*10)], roadEdgeStds=[0.8, 1.45])

    # Build up to 0.037 m^-1 cleanly over 30 ticks, then feed a noisy mid-turn roadEdge dip
    curv = 0.0
    for _ in range(30):
      curv = g.update(0.037, v_ego=6.0, actual_curvature=curv, steering_angle_deg=-curv*900.0,
                      left_blinker=False, right_blinker=True, lat_active=True,
                      steering_pressed=False, city_turn_path=True, model=clear_model, dt=0.01)
    after_dip = g.update(0.040, v_ego=6.0, actual_curvature=curv, steering_angle_deg=-curv*900.0,
                         left_blinker=False, right_blinker=True, lat_active=True,
                         steering_pressed=False, city_turn_path=True, model=dip_model, dt=0.01)
    # High-std dip must not collapse curvature below prev_curvature
    self.assertGreaterEqual(after_dip, curv)

    # Even a confident tight curb clamp releases smoothly (<= 0.25 * dt per tick) once cleared
    g2 = LowSpeedTurnGeometry()
    tight_model = N(position=N(x=xs, y=ys), roadEdges=[N(x=xs, y=[-3.0]*10), N(x=xs, y=[1.30]*10)], roadEdgeStds=[0.6, 0.7])
    c = 0.0
    for _ in range(15):
      c = g2.update(0.060, v_ego=5.5, actual_curvature=c, steering_angle_deg=-c*900.0,
                    left_blinker=False, right_blinker=True, lat_active=True,
                    steering_pressed=False, city_turn_path=True, model=tight_model, dt=0.01)
    released = g2.update(0.060, v_ego=5.5, actual_curvature=c, steering_angle_deg=-c*900.0,
                         left_blinker=False, right_blinker=True, lat_active=True,
                         steering_pressed=False, city_turn_path=True, model=clear_model, dt=0.01)
    self.assertLessEqual(released - c, 0.25 * 0.01 + 1e-6)
