"""Synthetic geometry and plan-owner tests; no actuator or real-world validation."""
import math
import unittest
from types import SimpleNamespace as N

from test_intersection_entry_replay import _install_stubs
_install_stubs()
from openpilot.selfdrive.controls.lib import city_turn_geometry_review as g
from test_unified_physical_city_turn import Harness


def fixture(sign=1, offset=.45, narrow=False):
  # Known reference: rear axle. Continuous 90-degree turn plus long exit.
  radius=9.
  points=[]
  for i in range(-20,9):
    points.append(g.Pose((i*.5,0.),0.))
  for i in range(1,31):
    a=i*math.pi/60.
    points.append(g.Pose((4.+radius*math.sin(a),sign*radius*(1-math.cos(a))),sign*a))
  for i in range(1,31):
    points.append(g.Pose((4.+radius,sign*(radius+i*.5)),sign*math.pi/2))
  def line(off):
    ps=[g.local_point(p,0,off) for p in points]
    return N(x=[p[0] for p in ps],y=[p[1] for p in ps])
  # Omit the approach extension from the predicted path, but retain observed
  # boundary support beyond both physical ends of the vehicle.
  trajectory=points[20:-10]
  model=N(frameId=10,position=N(t=[5.8*i/(len(trajectory)-1) for i in range(len(trajectory))],
      x=[p.p[0] for p in trajectory],y=[p.p[1] for p in trajectory]),
      orientation=N(z=[p.yaw for p in trajectory]),
      laneLines=[line(offset+1.9),line(offset-1.9),line(offset+5.7),line(offset-5.7)],
      laneLineProbs=[.96]*4,laneLineStds=[.04]*4,
      roadEdges=[line(-4.0),line(1.0 if narrow else 4.0)],roadEdgeStds=[.04,.04])
  return model

class GeometryTests(unittest.TestCase):
  def review(self,model,sign=1,confirmed=True,**kw):
    return g.review(model,2 if sign==1 else 1,reference_to_rear_m=0.,
                    reference_confirmed=confirmed,**kw)

  def test_lane_selection_both_sides_and_unordered_indices(self):
    for sign in (-1,1):
      m=fixture(sign)
      r=self.review(m,sign)
      self.assertEqual(r['lane']['status'],'LANE_HYPOTHESIS',r)
      self.assertEqual(r['lane']['selected']['pair'],[1,0])
      self.assertAlmostEqual(r['lane']['selected']['center_offset_m'],.45,places=2)
      self.assertEqual(r['model_path_footprint']['status'],'OBSERVED_GEOMETRY_FITS',r)
      self.assertEqual(r['geometry_preference'],'lane_center',r)
      self.assertFalse(r['operational_clearance'])

  def test_ambiguous_equal_adjacent_lanes(self):
    m=fixture(offset=1.9)
    r=self.review(m)
    self.assertEqual(r['status'],'AMBIGUOUS_LANES',r)
    self.assertNotIn('geometry_preference',r)

  def test_uncertain_lane_lines_never_guess(self):
    m=fixture();m.laneLineProbs=[.4]*4
    self.assertEqual(self.review(m)['status'],'INSUFFICIENT_LANE_OBSERVATIONS')
    m=fixture();m.laneLineStds=[.8]*4
    self.assertEqual(self.review(m)['status'],'INSUFFICIENT_LANE_OBSERVATIONS')

  def test_missing_road_edge_never_approves(self):
    m=fixture();m.roadEdgeStds=[.04,2.]
    r=self.review(m)
    self.assertEqual(r['model_path_footprint']['status'],'OBSERVATION_INCOMPLETE',r)
    self.assertIsNone(r['geometry_preference'])

  def test_unconfirmed_reference_never_prefers_path(self):
    r=self.review(fixture(),confirmed=False)
    self.assertEqual(r['status'],'LANE_HYPOTHESIS')
    self.assertIsNone(r['geometry_preference'])
    self.assertFalse(r['operational_clearance'])

  def test_wrong_turn_direction_rejected(self):
    self.assertEqual(self.review(fixture(1),-1)['status'],'NO_TURN_EXIT')

  def test_curved_footprint_overlap_despite_centerline_inside(self):
    r=self.review(fixture(narrow=True))
    self.assertEqual(r['model_path_footprint']['status'],'BUFFERED_OVERLAP')
    self.assertTrue(r['model_path_footprint']['buffered_edge_overlap'])
    self.assertIsNone(r['geometry_preference'])

  def test_straight_mirror_protrusion_caught(self):
    poses=[g.Pose((0.,0.),0.),g.Pose((4.,0.),0.)]
    q=g.sweep(poses,g.VehicleFootprint(),[([(-5.,-2.),(10.,-2.)],.02),([(-5.,.95),(10.,.95)],.02)])
    self.assertEqual(q['status'],'BUFFERED_OVERLAP')
    self.assertLess(q['min_observed_margin_m'],0.)
    self.assertTrue(q['buffered_edge_overlap'])
    self.assertGreater(q['wheel_center_min_observed_margin_m']['rear_left'],0.)

  def test_front_and_rear_overhang_not_just_axle_or_wheels(self):
    f=g.VehicleFootprint()
    poses=[g.Pose((0.,0.),0.),g.Pose((.2,0.),0.)]
    # Short edge fragments only touch the front or the rear body envelope.
    # The axle center and all wheel centers miss each of them.
    for obstacle in ([(3.6,.9),(3.8,.9)],[(-1.,.9),(-.8,.9)]):
      r=g.sweep(poses,f,[(None,None),(obstacle,.02)])
      self.assertEqual(r['status'],'BUFFERED_OVERLAP')
      self.assertTrue(r['buffered_edge_overlap'])

  def test_only_one_observed_boundary_intrudes(self):
    poses=[g.Pose((0.,0.),0.),g.Pose((4.,0.),0.)]
    q=g.sweep(poses,g.VehicleFootprint(),[(None,None),([(-4.,.4),(9.,.4)],.02)])
    self.assertEqual(q['status'],'BUFFERED_OVERLAP')

  def test_boundary_gap_in_front_or_rear_prevents_clearance(self):
    poses=[g.Pose((0.,0.),0.),g.Pose((4.,0.),0.)]
    q=g.sweep(poses,g.VehicleFootprint(),[([(0.,-3.),(4.,-3.)],.02),([(0.,3.),(4.,3.)],.02)])
    self.assertEqual(q['status'],'OBSERVATION_INCOMPLETE')
    self.assertLess(q['sampled_coverage'],1.)

  def test_footprint_wheels_and_corners_dimensions(self):
    f=g.VehicleFootprint();p=g.Pose((0.,0.),0.)
    c=f.corners(p);w=f.wheels(p)
    self.assertAlmostEqual(max(x for x,y in c)-min(x for x,y in c),4.970)
    self.assertAlmostEqual(max(y for x,y in c)-min(y for x,y in c),2.189)
    self.assertAlmostEqual(w['front_left'][0]-w['rear_left'][0],2.960)
    self.assertAlmostEqual(w['rear_right'][1]-w['rear_left'][1],1.700)

  def test_invalid_path_ref_or_direction(self):
    m=fixture();m.orientation.z[2]=float('nan')
    self.assertEqual(self.review(m)['status'],'PATH_UNAVAILABLE')
    self.assertEqual(g.review(fixture(),0)['status'],'NO_CLASSIFIED_DIRECTION')
    self.assertEqual(g.review(fixture(),2,reference_to_rear_m=-1)['status'],'PATH_UNAVAILABLE')

  def test_plan_pairing_and_no_mutation(self):
    h=Harness(1)
    for i in range(25):r=h.step(i)
    model=fixture(1);model.frameId=r.m.frameId
    before=repr(r.decision)
    q=g.review_published_turn(r.decision,model,r.t,reference_to_rear_m=0.)
    self.assertEqual(q['status'],'LANE_HYPOTHESIS',q)
    self.assertEqual(q['maneuver_id'],r.p['id'])
    self.assertEqual(repr(r.decision),before)
    self.assertIsNone(q['geometry_preference'])
    self.assertEqual(g.review_published_turn(r.decision,model,r.t+.5)['status'],'NO_PAIRED_PHYSICAL_PLAN')
    model.frameId+=3
    self.assertEqual(g.review_published_turn(r.decision,model,r.t)['status'],'NO_PAIRED_PHYSICAL_PLAN')
    model.frameId-=3
    decision=dict(r.decision,city_turns_enabled=False)
    self.assertEqual(g.review_published_turn(decision,model,r.t)['status'],'NO_PAIRED_PHYSICAL_PLAN')

if __name__=='__main__':unittest.main()
