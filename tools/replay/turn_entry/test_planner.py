import math
import unittest

from .clearance import Footprint
from .planner import Limits, earlier_entry, select_entry


def rectangle(a, b, c, d):
  return ((a,b), (c,b), (c,d), (a,d))


class TurnEntryTest(unittest.TestCase):
  def setUp(self):
    self.forecast = [0.]*4 + [.01*i for i in range(1,11)] + [.10]*18 + [.01*i for i in reversed(range(10))] + [0.]*15
    self.speeds = [5.]*len(self.forecast)
    self.road = rectangle(-5,-5,17.35,30)
    self.params = dict(origin=(0.,0.,0.), speeds=self.speeds, forecast=self.forecast,
                       previous=0., dt=.1, direction=1, limits=Limits(.11,.25,3.),
                       corridor=[self.road]*len(self.forecast), receiving_lane=rectangle(11,8,17.35,30),
                       receiving_start=43, body=Footprint(3.3,1.,.95,.15), geometry_verified=True,
                       predict_response=lambda k: k, max_advance_s=.4)

  def test_wide_entry_replaced_with_lower_peak_and_same_heading(self):
    self.assertIsNone(select_entry(**(self.params | {'max_advance_s':0})))
    result = select_entry(**self.params)
    self.assertIsNotNone(result)
    self.assertLess(max(result), max(self.forecast))
    self.assertLess(result.index(next(k for k in result if k > 0)), 4)
    self.assertAlmostEqual(sum(result),sum(self.forecast))

  def test_clear_original_is_preferred(self):
    wide = rectangle(-5,-5,30,30)
    self.assertEqual(select_entry(**(self.params | dict(corridor=[wide]*len(self.forecast), receiving_lane=wide))), tuple(self.forecast))

  def test_rejects_tracking_lag_crossing_outer_edge(self):
    self.assertIsNone(select_entry(**(self.params | dict(predict_response=lambda k: [0.]*8+list(k[:-8])))))

  def test_rejects_inside_corner_and_missing_or_infeasible_inputs(self):
    inside=list(self.params['corridor'])
    inside[14]=rectangle(-5,-5,17.35,0.5)
    for change in (dict(corridor=inside), dict(geometry_verified=False), dict(predict_response=None),
                   dict(limits=Limits(.01,.01,.1)), dict(receiving_start=len(inside))):
      with self.subTest(change=list(change)):
        self.assertIsNone(select_entry(**(self.params | change)))

  def test_preserves_direction_and_rotation_at_variable_speed(self):
    speeds=[3+.06*i for i in range(len(self.forecast))]
    for sign in (-1,1):
      original=[sign*k for k in self.forecast]
      candidate=earlier_entry(original,speeds,sign,3)
      self.assertAlmostEqual(sum(v*k for v,k in zip(speeds,candidate)),sum(v*k for v,k in zip(speeds,original)))
      self.assertTrue(all(sign*k>=0 for k in candidate))
