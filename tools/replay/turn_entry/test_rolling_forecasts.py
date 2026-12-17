"""Recorded forecasts, synthetic boundaries only. No location or camera inputs."""
import json
import math
from pathlib import Path
import unittest

from .clearance import Footprint, _edges, _margin
from .planner import Limits, integrate, select_rolling_entry


BODY = Footprint(3.889, 1.081, 1.095, .15)
DATA = json.loads(Path(__file__).with_name('rolling_forecasts.json').read_text())


def cell(pose, left, right, start=-8., end=10.):
  x, y, yaw = pose
  c, s = math.cos(yaw), math.sin(yaw)
  return [(x+a*c-b*s, y+a*s+b*c) for a,b in
          ((start, -left), (end, -left), (end, right), (start, right))]


def evaluate(row, *, pinch=False, outside=2.1, delay=0, verified=True):
  speeds, k = row['speeds'], tuple(row['forecast'])
  sign = 1 if sum(k) > 0 else -1
  origin = (0., 0., 0.)
  poses = integrate(origin, speeds, k, .1)
  lane = cell(poses[-1], 2.1, 2.1, -7., 7.)

  def bounds(pose, inside=2.1):
    return cell(pose, outside, inside) if sign > 0 else cell(pose, inside, outside)

  cells = [bounds(p) for p in poses[:-1]]
  if pinch:
    # Impose a 5 cm violation of the buffered footprint at 1.5 seconds.
    i = 15
    edge = _edges(cells[i])[2 if sign > 0 else 0]
    margin = min(_margin(p, [edge], BODY) for p in poses[i:i+2])
    cells[i] = bounds(poses[i], 2.1-margin-.05)

  def lag(values):
    return (k[0],)*delay + values[:len(values)-delay]

  return select_rolling_entry(origin, speeds, k, k[0], .1, sign, Limits(.16,.4,3.5),
                              cells, lane, 53, BODY, geometry_verified=verified,
                              predict_response=lag, rolling=True, city=True, overriding=False)


class ForecastTest(unittest.TestCase):
  def test_original_preserved_with_space(self):
    for label,row in DATA.items():
      with self.subTest(label=label):
        self.assertEqual(evaluate(row), tuple(row['forecast']))

  def test_missing_boundaries_never_yield_a_profile(self):
    for row in DATA.values():
      self.assertIsNone(evaluate(row, verified=False))

  def test_pinch_and_response_sensitivity(self):
    for label,row in DATA.items():
      for delay in (0,1,2):
        with self.subTest(label=label, delay=delay):
          self.assertIsNone(evaluate(row, pinch=True, outside=1.25, delay=delay))
          result = evaluate(row, pinch=True, delay=delay)
          if label in ('right2','comparison2') or delay == 2:
            self.assertIsNone(result)
          else:
            self.assertIsNotNone(result)
            self.assertNotEqual(result, tuple(row['forecast']))
            delta = sum(v*(a-b) for v,a,b in zip(row['speeds'], result, row['forecast']))
            self.assertAlmostEqual(delta, 0.)
