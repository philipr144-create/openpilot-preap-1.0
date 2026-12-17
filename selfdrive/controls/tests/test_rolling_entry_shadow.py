"""Tests for read-only rolling-entry shadow telemetry."""
import json
import math
from pathlib import Path
from types import SimpleNamespace as N
import unittest

from openpilot.selfdrive.controls.lib.rolling_entry_shadow import RollingEntryShadow


def _integrate_model(speeds, curvatures, dt=0.1, frame_id=1):
  x = y = yaw = 0.0
  ts, xs, ys, yaws = [0.0], [0.0], [0.0], [0.0]
  for i, (v, k) in enumerate(zip(speeds, curvatures), start=1):
    ds = v * dt
    dyaw = ds * k
    half = 0.5 * dyaw
    chord = ds * (math.sin(half) / half if half else 1.0)
    x += chord * math.cos(yaw + half)
    y += chord * math.sin(yaw + half)
    yaw += dyaw
    ts.append(i * dt)
    xs.append(x)
    ys.append(y)
    yaws.append(yaw)
  return N(
    frameId=frame_id,
    position=N(t=ts, x=xs, y=ys),
    orientation=N(z=yaws),
    roadEdges=None,
    roadEdgeStds=[],
    laneLineProbs=[],
  )


class RollingEntryShadowTests(unittest.TestCase):
  def test_real_fixture_flags_straight_road_edges_and_unverified_geometry(self):
    fixture = Path(__file__).parent / 'fixtures/city_turn_entry_case.json'
    row = json.loads(fixture.read_text())['samples'][0]
    m_raw = row['model']
    model = N(
      frameId=row['frame'],
      position=N(**m_raw['position']),
      orientation=N(**m_raw['orientation']),
      roadEdges=[N(**re) for re in m_raw['roadEdges']],
      roadEdgeStds=m_raw['roadEdgeStds'],
      laneLineProbs=m_raw['laneLineProbs'],
    )
    shadow = RollingEntryShadow()
    out = shadow.update(
      model,
      v_ego=5.5,
      actual_curvature=-0.01,
      requested_curvature=-0.03,
      clipped_curvature=-0.03,
      rolling_entry_limit=None,
      started_stopped=False,
      city_turn_path=True,
      one_blinker=True,
      steering_pressed=False,
      lat_active=True,
      enabled=True,
    )
    self.assertIsNotNone(out)
    self.assertFalse(out['geometry_verified'])
    self.assertFalse(out['steering_modified'])
    self.assertTrue(out['road_edges_straight_only'])
    self.assertEqual(out['reason'], 'model_boundaries_unverified')
    self.assertEqual(len(out['road_edge_stds']), 2)

  def test_recorded_rolling_forecasts_produce_bounded_shadow_proposals(self):
    forecasts_path = Path(__file__).resolve().parents[3] / 'tools/replay/turn_entry/rolling_forecasts.json'
    data = json.loads(forecasts_path.read_text())
    shadow = RollingEntryShadow()
    for idx, (label, row) in enumerate(data.items()):
      with self.subTest(label=label):
        model = _integrate_model(row['speeds'], row['forecast'], dt=0.1, frame_id=100 + idx)
        sign = 1 if sum(row['forecast']) > 0 else -1
        out = shadow.update(
          model,
          v_ego=row['speeds'][0],
          actual_curvature=row['forecast'][0],
          requested_curvature=row['forecast'][0],
          clipped_curvature=row['forecast'][0],
          rolling_entry_limit=None,
          started_stopped=False,
          city_turn_path=True,
          one_blinker=True,
          steering_pressed=False,
          lat_active=True,
          enabled=True,
        )
        self.assertIsNotNone(out)
        self.assertFalse(out['steering_modified'])
        self.assertFalse(out['geometry_verified'])
        self.assertGreater(out['candidate_count'], 0)
        # Early delta reduces turn-in magnitude in the turn direction
        self.assertLessEqual(sign * out['shadow_early_delta_k'], 0.0)
        self.assertLessEqual(abs(out['shadow_epas_peak_k']), max(abs(k) for k in row['forecast']) + 1e-4)

  def test_gates_and_malformed_inputs_never_actuate_or_raise(self):
    shadow = RollingEntryShadow()
    good_model = _integrate_model([6.0] * 40, [0.005 + 0.002 * min(i, 25) for i in range(40)], dt=0.1, frame_id=1)
    for kw in (
      dict(enabled=False),
      dict(lat_active=False),
      dict(steering_pressed=True),
      dict(started_stopped=True),
      dict(city_turn_path=False, one_blinker=False),
      dict(v_ego=1.0),
      dict(v_ego=12.0),
    ):
      base = dict(
        v_ego=6.0, actual_curvature=0.01, requested_curvature=0.02, clipped_curvature=0.02,
        rolling_entry_limit=None, started_stopped=False, city_turn_path=True, one_blinker=True,
        steering_pressed=False, lat_active=True, enabled=True,
      )
      base.update(kw)
      self.assertIsNone(shadow.update(good_model, **base))

    bad_model = N(frameId=2, position=N(t=[0.0, 0.0], x=[0.0, float('nan')], y=[0.0, 0.0]), orientation=N(z=[0.0, 0.0]))
    out = shadow.update(
      bad_model, v_ego=6.0, actual_curvature=0.01, requested_curvature=0.02, clipped_curvature=0.02,
      rolling_entry_limit=None, started_stopped=False, city_turn_path=True, one_blinker=True,
      steering_pressed=False, lat_active=True, enabled=True,
    )
    self.assertIsNotNone(out)
    self.assertFalse(out['steering_modified'])
    self.assertEqual(out['reason'], 'invalid_model_trajectory')


if __name__ == '__main__':
  unittest.main(verbosity=2)
