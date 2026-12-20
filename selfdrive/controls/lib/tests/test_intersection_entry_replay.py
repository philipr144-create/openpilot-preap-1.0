"""Offline unit tests and comparative replay for live IntersectionEntryMonitor.

Runs standalone without CAN, Panda, capnp, or vehicle hardware.
"""
import importlib.util
import math
import os
import random
import sys
import types
import unittest
from types import SimpleNamespace as N

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))


def _install_stubs():
  """Provide minimal package stubs so pure-Python modules import without capnp."""
  if 'openpilot' not in sys.modules:
    op = types.ModuleType('openpilot')
    op.__path__ = [REPO_ROOT]
    sys.modules['openpilot'] = op
  if 'openpilot.common' not in sys.modules:
    c = types.ModuleType('openpilot.common')
    c.__path__ = [os.path.join(REPO_ROOT, 'common')]
    sys.modules['openpilot.common'] = c
  if 'openpilot.common.constants' not in sys.modules:
    cc = types.ModuleType('openpilot.common.constants')
    cc.CV = types.SimpleNamespace(MPH_TO_MS=0.44704, MS_TO_MPH=1.0 / 0.44704, KPH_TO_MS=1.0 / 3.6)
    sys.modules['openpilot.common.constants'] = cc
  if 'openpilot.common.realtime' not in sys.modules:
    rt = types.ModuleType('openpilot.common.realtime')
    rt.DT_CTRL = 0.01
    rt.DT_MDL = 0.05
    sys.modules['openpilot.common.realtime'] = rt
  if 'openpilot.common.params' not in sys.modules:
    pm = types.ModuleType('openpilot.common.params')
    class _Params:
      def get(self, *a, **kw): return None
      def get_bool(self, *a, **kw): return False
    pm.Params = _Params
    sys.modules['openpilot.common.params'] = pm
  if 'openpilot.common.swaglog' not in sys.modules:
    sl = types.ModuleType('openpilot.common.swaglog')
    sl.cloudlog = types.SimpleNamespace(info=lambda *a, **kw: None, warning=lambda *a, **kw: None, error=lambda *a, **kw: None, debug=lambda *a, **kw: None)
    sys.modules['openpilot.common.swaglog'] = sl


_install_stubs()
from openpilot.selfdrive.controls.lib.intersection_entry import (
  EntryObservation, EntryState, IntersectionEntryMonitor,
)
from openpilot.selfdrive.controls.lib.navigation_turn_commit import CityTurnIntent


def make_model(frame, *, side=-1, turning=False, straight_exit=False, curv=None):
  if straight_exit:
    ys = [0.0, 0.0, 0.0, 0.0, 0.0]
    zs = [0.0, 0.0, 0.0, 0.0, 0.0]
    c = 0.0
  elif turning:
    ys = [0.0, side * 0.25, side * 0.65, side * 2.2, side * 4.5]
    zs = [0.0, side * 0.06, side * 0.14, side * 0.34, side * 0.62]
    c = side * 0.032 if curv is None else curv
  else:
    ys = [0.0, 0.0, 0.0, 0.0, 0.0]
    zs = [0.0, 0.0, 0.0, 0.0, 0.0]
    c = 0.0 if curv is None else curv
  return N(
    frameId=frame,
    position=N(t=[0.0, 0.5, 1.0, 2.0, 3.0], x=[0.0, 2.5, 5.0, 10.0, 15.0], y=ys),
    orientation=N(z=zs),
    action=N(desiredCurvature=c),
  )


def run_dec18_seg3_replay(*, entry_gating: bool):
  """Replay Dec 18 seg 3 timeline: 20.15 mph slowing approach, path at +1.943 s."""
  intent = CityTurnIntent()
  intent.intersection_entry_gating = entry_gating
  dt = 0.05
  t_path = 2.0  # credible path acquired ~2.0 s after slowing approach begins
  first_cue_t = None
  premature_frames = 0
  verified_frames = 0
  total_cue_frames = 0
  completed = False
  heading_curv = 0.0

  for i in range(180):  # 9.0 seconds @ 20 Hz
    t = i * dt
    frame = 3856 + i
    if t < t_path:
      # Decelerating from 20.15 mph (~9.0 m/s) to ~14 mph (~6.25 m/s) on straight road
      speed = max(6.25, 9.01 - 1.38 * t)
      model = make_model(frame, side=-1, turning=False)
      actual_curv = 0.0
    elif t < 6.2:
      speed = max(4.5, 6.25 - 0.5 * (t - t_path))
      model = make_model(frame, side=-1, turning=True)
      actual_curv = -0.055 if t >= t_path + 0.4 else -0.015
    else:
      speed = 5.5
      model = make_model(frame, side=-1, straight_exit=True)
      actual_curv = 0.0

    cue = intent.update(model, 1, speed, True, 100.0 + t, actual_curvature=actual_curv)
    if cue:
      total_cue_frames += 1
      if first_cue_t is None:
        first_cue_t = t
      if t < t_path:
        premature_frames += 1
      else:
        verified_frames += 1
    if intent.phase == 'COMPLETE':
      completed = True
      break

  return {
    'first_cue_t': first_cue_t,
    'premature_frames': premature_frames,
    'verified_frames': verified_frames,
    'total_cue_frames': total_cue_frames,
    'completed': completed,
    'final_phase': intent.phase,
    'final_reason': intent.reason,
  }


def run_red_light_stop_replay(*, entry_gating: bool):
  """Approach 18 mph -> full stop for 6 s -> launch into left turn."""
  intent = CityTurnIntent()
  intent.intersection_entry_gating = entry_gating
  dt = 0.05
  premature_frames = 0
  cue_during_turn = 0
  first_cue_t = None
  for i in range(280):  # 14.0 s
    t = i * dt
    frame = 5000 + i
    if t < 3.0:
      speed = max(0.0, 8.05 - 2.7 * t)
      model = make_model(frame, side=-1, turning=False)
      actual = 0.0
    elif t < 9.0:
      speed = 0.0
      model = make_model(frame, side=-1, turning=False)
      actual = 0.0
    elif t < 12.2:
      speed = min(5.0, (t - 9.0) * 2.0)
      model = make_model(frame, side=-1, turning=True)
      actual = -0.06 if t > 9.4 else -0.01
    else:
      speed = 5.5
      model = make_model(frame, side=-1, straight_exit=True)
      actual = 0.0
    cue = intent.update(model, 1, speed, True, 200.0 + t, actual_curvature=actual)
    if cue:
      if first_cue_t is None:
        first_cue_t = t
      if t < 9.0:
        premature_frames += 1
      else:
        cue_during_turn += 1
  return {'first_cue_t': first_cue_t, 'premature_frames': premature_frames, 'cue_during_turn': cue_during_turn, 'phase': intent.phase}


class TestIntersectionEntryMonitor(unittest.TestCase):
  def obs(self, **kw):
    base = dict(
      frame_id=1, now=10.0, direction=1, speed_mps=8.0,
      path_credible=False, entry_geometry_ok=False,
      signed_heading_deg=0.0, signed_model_curvature=0.0,
      actual_curvature=0.0, measured_turn_heading_deg=0.0,
      decelerating=False, stationary_or_creep=False,
      nav_distance_m=None, exit_evidence=False, driver_override=False, model_valid=True,
    )
    base.update(kw)
    return EntryObservation(**base)

  def test_full_state_progression(self):
    m = IntersectionEntryMonitor()
    self.assertEqual(m.update(self.obs(direction=0)), EntryState.APPROACH)
    self.assertEqual(m.update(self.obs(frame_id=2, now=10.05)), EntryState.SIGNALLED)
    self.assertFalse(m.allow_desire_cue)
    self.assertEqual(m.update(self.obs(frame_id=3, now=10.10, decelerating=True)), EntryState.DECELERATING)
    self.assertFalse(m.allow_desire_cue)
    self.assertEqual(m.update(self.obs(frame_id=4, now=10.15, speed_mps=0.0, stationary_or_creep=True)), EntryState.WAITING)
    self.assertFalse(m.allow_desire_cue)
    # Dwell 2 frames / >= 0.08s with corroborated turning geometry
    for k in range(2):
      st = m.update(self.obs(
        frame_id=5 + k, now=10.20 + k * 0.05, speed_mps=3.5,
        path_credible=True, entry_geometry_ok=True, signed_heading_deg=12.0, signed_model_curvature=0.004,
      ))
    self.assertEqual(st, EntryState.ENTRY_VERIFIED)
    self.assertTrue(m.allow_desire_cue)
    # Model lag triggers bounded assist
    self.assertEqual(m.update(self.obs(
      frame_id=10, now=10.45, speed_mps=4.0, path_credible=False, entry_geometry_ok=False,
    )), EntryState.ASSIST_REQUIRED)
    self.assertTrue(m.allow_steering_assist)
    # Once model supplies turning curvature, Scarab owns it
    self.assertEqual(m.update(self.obs(
      frame_id=11, now=10.50, speed_mps=4.5, path_credible=True, entry_geometry_ok=True,
      signed_heading_deg=20.0, signed_model_curvature=0.025,
    )), EntryState.MODEL_TURNING)
    self.assertFalse(m.allow_steering_assist)
    # Apex
    self.assertEqual(m.update(self.obs(
      frame_id=12, now=10.55, speed_mps=4.5, path_credible=True, entry_geometry_ok=True,
      signed_heading_deg=25.0, signed_model_curvature=0.030, measured_turn_heading_deg=40.0,
    )), EntryState.APEX)
    self.assertFalse(m.allow_steering_assist)
    # Exit dwell >= 0.25s
    for k in range(6):
      st = m.update(self.obs(
        frame_id=13 + k, now=10.60 + k * 0.05, speed_mps=5.5,
        measured_turn_heading_deg=75.0, exit_evidence=True,
      ))
    self.assertEqual(st, EntryState.COMPLETE)
    self.assertFalse(m.allow_desire_cue)

  def test_nav_distance_blocks_midblock_signal(self):
    m = IntersectionEntryMonitor()
    for k in range(8):
      st = m.update(self.obs(
        frame_id=1 + k, now=10.0 + k * 0.05, nav_distance_m=55.0,
        path_credible=True, entry_geometry_ok=True, signed_heading_deg=10.0, signed_model_curvature=0.01,
      ))
    self.assertNotEqual(st, EntryState.ENTRY_VERIFIED)
    self.assertFalse(m.allow_desire_cue)

  def test_driver_override_latches_complete(self):
    m = IntersectionEntryMonitor()
    st = m.update(self.obs(frame_id=1, now=10.0, driver_override=True))
    self.assertEqual(st, EntryState.COMPLETE)
    self.assertFalse(m.allow_desire_cue)
    # Still latched while same direction held
    self.assertEqual(m.update(self.obs(frame_id=2, now=10.05, path_credible=True, entry_geometry_ok=True, signed_heading_deg=15.0)), EntryState.COMPLETE)
    # Clearing signal resets
    self.assertEqual(m.update(self.obs(frame_id=3, now=10.10, direction=0)), EntryState.APPROACH)

  def test_stale_gap_resets_entry_dwell(self):
    m = IntersectionEntryMonitor()
    m.update(self.obs(frame_id=1, now=10.0, path_credible=True, entry_geometry_ok=True, signed_heading_deg=12.0))
    st = m.update(self.obs(frame_id=2, now=10.60, path_credible=True, entry_geometry_ok=True, signed_heading_deg=12.0))
    self.assertNotEqual(st, EntryState.ENTRY_VERIFIED)
    self.assertEqual(m.entry_frames, 1)

  def test_open_intersection_crawl_breaks_scarab_deadlock(self):
    m = IntersectionEntryMonitor()
    # Straight road with lane lines present while rolling at 18 mph: must NOT verify.
    for k in range(5):
      st = m.update(self.obs(
        frame_id=1 + k, now=10.0 + k * 0.05, speed_mps=8.0,
        decelerating=True, max_lane_prob=0.85,
      ))
      self.assertFalse(m.allow_desire_cue)
    # Inside intersection box (lane lines gone) at crawl speed (<= 5 mph): must verify!
    for k in range(2):
      st = m.update(self.obs(
        frame_id=10 + k, now=10.30 + k * 0.05, speed_mps=1.5,
        stationary_or_creep=True, max_lane_prob=0.02,
      ))
    self.assertEqual(st, EntryState.ENTRY_VERIFIED)
    self.assertTrue(m.allow_desire_cue)

  def test_dec18_seg3_eliminates_premature_cue(self):
    baseline = run_dec18_seg3_replay(entry_gating=False)
    hybrid = run_dec18_seg3_replay(entry_gating=True)
    self.assertGreater(baseline['premature_frames'], 0)
    self.assertEqual(hybrid['premature_frames'], 0)
    self.assertGreater(hybrid['verified_frames'], 0)
    self.assertTrue(hybrid['completed'])

  def test_red_light_stop_no_premature_cue(self):
    baseline = run_red_light_stop_replay(entry_gating=False)
    hybrid = run_red_light_stop_replay(entry_gating=True)
    self.assertGreater(baseline['premature_frames'], 0)
    self.assertEqual(hybrid['premature_frames'], 0)
    self.assertGreater(hybrid['cue_during_turn'], 0)

  def test_highway_speed_no_cue(self):
    intent = CityTurnIntent()
    intent.intersection_entry_gating = True
    for i in range(60):
      model = make_model(9000 + i, side=1, turning=True, curv=0.015)
      self.assertFalse(intent.update(model, 2, 24.6, True, 50.0 + i * 0.05, actual_curvature=0.012))

  def test_500_synthetic_approaches_zero_premature(self):
    rng = random.Random(42)
    premature_total = 0
    cue_granted = 0
    withheld = 0
    for trial in range(500):
      intent = CityTurnIntent()
      intent.intersection_entry_gating = True
      direction = rng.choice((1, 2))
      side = -1 if direction == 1 else 1
      has_turn = rng.random() < 0.83
      turn_at = rng.uniform(1.0, 3.0) if has_turn else 999.0
      init_speed = rng.uniform(6.0, 11.2)
      decel = rng.uniform(0.3, 1.8)
      got_cue = False
      for i in range(100):  # 5.0 s
        t = i * 0.05
        speed = max(2.5, init_speed - decel * t)
        turning = t >= turn_at
        model = make_model(trial * 200 + i, side=side, turning=turning)
        cue = intent.update(model, direction, speed, True, 1000.0 + t, actual_curvature=side * 0.03 if turning else 0.0)
        if cue:
          got_cue = True
          if not turning:
            premature_total += 1
      if got_cue:
        cue_granted += 1
      else:
        withheld += 1
    self.assertEqual(premature_total, 0)
    self.assertGreater(cue_granted, 350)
    self.assertGreater(withheld, 50)


if __name__ == '__main__':
  print('=== COMPARATIVE REPLAY SUMMARY ===')
  print('Dec 18 Seg 3 Baseline:', run_dec18_seg3_replay(entry_gating=False))
  print('Dec 18 Seg 3 Hybrid:  ', run_dec18_seg3_replay(entry_gating=True))
  print('Red Light Baseline:   ', run_red_light_stop_replay(entry_gating=False))
  print('Red Light Hybrid:     ', run_red_light_stop_replay(entry_gating=True))
  print('==================================')
  unittest.main(verbosity=2)
