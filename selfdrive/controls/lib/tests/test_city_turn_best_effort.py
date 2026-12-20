"""Progress-aware lane/one-sided footprint review; offline tests only."""
import unittest
from test_city_turn_geometry_review import fixture
from test_unified_physical_city_turn import Harness
from openpilot.selfdrive.controls.lib import city_turn_geometry_review as g


def late_exit(sign=1):
  model=fixture(sign)
  n=15
  model.position.x=model.position.x[-n:]
  model.position.y=model.position.y[-n:]
  model.position.t=[.2*i for i in range(n)]
  model.orientation.z=model.orientation.z[-n:]
  return model


class BestEffort(unittest.TestCase):
  def test_already_turned_identifies_straight_exit_in_both_directions(self):
    for sign in (-1,1):
      m=late_exit(sign);d=1 if sign==-1 else 2
      original=g.review(m,d,reference_to_rear_m=0.,include_sweep=False)
      self.assertEqual(original['status'],'NO_TURN_EXIT')
      q=g.best_effort_review(m,d,measured_heading_deg=84.,reference_to_rear_m=0.)
      self.assertEqual(q['status'],'STRONG_LANE_PAIR',q)
      self.assertEqual(q['lane_hypothesis']['pair'],[1,0])
      self.assertFalse(q['operational_clearance'])

  def test_weak_lane_pair_is_hypothesis_not_authority(self):
    m=fixture();m.laneLineProbs=[.4]*4;m.laneLineStds=[.8]*4
    q=g.best_effort_review(m,2,reference_to_rear_m=0.)
    self.assertEqual(q['status'],'WEAK_LANE_PAIR',q)
    self.assertLessEqual(abs(q['hypothetical_center_offset_m']),.5)
    self.assertFalse(q['operational_clearance'])

  def test_model_exit_only_when_paint_missing(self):
    m=fixture();m.laneLineProbs=[0.]*4
    q=g.best_effort_review(m,2,reference_to_rear_m=0.)
    self.assertEqual(q['status'],'MODEL_EXIT_ONLY',q)
    self.assertNotIn('hypothetical_path_footprint',q)
    self.assertIn('model_path_footprint',q)

  def test_one_marking_reports_evidence_without_inventing_lane(self):
    m=fixture();m.laneLineProbs=[.9,0.,0.,0.]
    q=g.best_effort_review(m,2,reference_to_rear_m=0.)
    self.assertEqual(q['status'],'MODEL_EXIT_ONLY')
    self.assertEqual(len(q['partial_lane_evidence']),1)
    self.assertNotIn('lane_hypothesis',q)

  def test_one_sided_clearance_not_discarded_or_treated_as_complete(self):
    m=fixture();m.roadEdgeStds=[.04,9.]
    q=g.best_effort_review(m,2,reference_to_rear_m=0.)
    e=q['model_path_footprint']
    self.assertEqual(e['status'],'OBSERVATION_INCOMPLETE')
    self.assertGreater(e['one_sided_coverage']['left'],.5)
    self.assertEqual(e['one_sided_coverage']['right'],0.)
    self.assertIsNotNone(e['one_sided_min_margin_m']['left'])
    self.assertIsNone(e['one_sided_min_margin_m']['right'])

  def test_ambiguous_lane_not_recentered(self):
    q=g.best_effort_review(fixture(offset=1.9),2,reference_to_rear_m=0.)
    self.assertEqual(q['status'],'AMBIGUOUS_LANES')
    self.assertNotIn('hypothetical_center_offset_m',q)

  def test_wrong_direction_remains_unresolved_even_with_progress(self):
    q=g.best_effort_review(fixture(-1),2,measured_heading_deg=90.,reference_to_rear_m=0.)
    self.assertEqual(q['status'],'NO_TURN_EXIT')

  def test_published_turn_uses_plan_progress_not_supplied_override(self):
    h=Harness(1)
    for i in range(25):r=h.step(i)
    m=late_exit();m.frameId=r.m.frameId
    p=dict(r.p,measured_heading_deg=84.)
    d=dict(r.decision,city_turn_plan=p)
    q=g.best_effort_published_turn(d,m,r.t,measured_heading_deg=0.,reference_to_rear_m=0.)
    self.assertEqual(q['status'],'STRONG_LANE_PAIR',q)
    self.assertEqual(q['measured_heading_deg'],84.)
    self.assertEqual(g.best_effort_published_turn(d,m,r.t+.5)['status'],'NO_PAIRED_PHYSICAL_PLAN')

if __name__=='__main__':unittest.main()
