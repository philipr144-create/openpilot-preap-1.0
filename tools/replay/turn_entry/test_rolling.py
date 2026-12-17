"""Mirrored, artificial inside corners with an independently bounded exit."""
import math
import unittest

from .clearance import Footprint
from .planner import Limits, select_rolling_entry


def box(x0, y0, x1, y1):
  return ((x0,y0),(x1,y0),(x1,y1),(x0,y1))


def case(sign, pinch=True):
  # 5 m/s, 10 m turn radius, progressively tightening entry, constant apex.
  path = [0.] * 4 + [.005*i for i in range(1,21)] + [.1]*12 + [.005*i for i in reversed(range(20))] + [0.]*17
  speeds = [5.] * len(path)
  forecast = tuple(sign*k for k in path)
  road = box(-8,-40,38,40)
  cells = [road]*len(path)
  # A shoulder along the near edge of the entry. Its end is outside the exit.
  if pinch:
    cells[16] = box(-8,-40,38,2.58) if sign > 0 else box(-8,-2.58,38,40)
  lane = box(12,8,19.5,36) if sign > 0 else box(12,-36,19.5,-8)
  return dict(origin=(0.,0.,0.), speeds=speeds, forecast=forecast, previous=0., dt=.1,
              direction=sign, limits=Limits(.11,.13,3.), corridor=cells, receiving_lane=lane,
              receiving_start=55, body=Footprint(3.889,1.081,1.095,.15), geometry_verified=True,
              predict_response=tuple, rolling=True, city=True, overriding=False)


class RollingEntryTest(unittest.TestCase):
  def test_inside_pinches_delay_both_directions_without_more_peak_or_net_yaw(self):
    for sign in (-1,1):
      p=case(sign)
      result=select_rolling_entry(**p)
      self.assertIsNotNone(result)
      base=p['forecast']
      self.assertLess(abs(result[12]),abs(base[12]))
      self.assertLessEqual(max(map(abs,result)),max(map(abs,base)))
      self.assertTrue(all(k*sign>=0 for k in result))
      self.assertEqual(result[36:],base[36:])
      self.assertAlmostEqual(sum(result),sum(base))
      self.assertTrue(all(abs(a-b)<=.013 for a,b in zip(result,result[1:])))

  def test_clear_is_unchanged(self):
    for sign in (-1,1):
      p=case(sign,False)
      self.assertEqual(select_rolling_entry(**p),p['forecast'])

  def test_unverified_driver_stopped_and_infeasible_cases_have_no_proposal(self):
    p=case(1)
    for change in (dict(geometry_verified=False),dict(rolling=False),dict(city=False),
                   dict(overriding=True),dict(predict_response=None),dict(predict_response=lambda k: None),
                   dict(speeds=[0.]*len(p['speeds'])),dict(speeds=[12.]*len(p['speeds'])),
                   dict(previous=math.nan),dict(direction=-1),dict(receiving_lane=box(2,2,3,3)),
                   dict(predict_response=lambda k: (0.,)*len(k)),dict(dt=0.),
                   dict(limits=Limits(.02,.1,2.)),dict(corridor=[]),dict(receiving_start=2)):
      with self.subTest(case=list(change)):
        self.assertIsNone(select_rolling_entry(**(p|change)))

  def test_outside_boundary_blocks_widening(self):
    p=case(1)
    cells=list(p['corridor'])
    cells[16]=box(-8,-.6,38,2.58)
    self.assertIsNone(select_rolling_entry(**(p|dict(corridor=cells))))

  def test_variable_speed_yaw_and_first_unwind(self):
    from .planner import _rolling_profiles
    k=[.005, .01, .02, .02-1e-16, .04, .05, .049, .055, .07, .03, .01]
    v=[3.+.2*i for i in range(len(k))]
    profiles=list(_rolling_profiles(k,v,1))
    self.assertTrue(profiles)
    for result in profiles:
      self.assertAlmostEqual(sum(a*b for a,b in zip(v,k)),sum(a*b for a,b in zip(v,result)))
      self.assertEqual(result[5:],tuple(k[5:]))

  def test_tracking_response_must_also_fit(self):
    p=case(1)
    self.assertIsNotNone(select_rolling_entry(**p))
    # A response that continues the original trajectory still hits the pinch.
    self.assertIsNone(select_rolling_entry(**(p|dict(predict_response=lambda _:p['forecast']))))
