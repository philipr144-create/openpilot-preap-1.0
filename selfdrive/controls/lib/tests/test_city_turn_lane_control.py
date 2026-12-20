"""Live overlay regressions with synthetic geometry (not road validation)."""
import unittest
from unittest.mock import patch
from types import SimpleNamespace as N
from test_city_turn_geometry_review import fixture
from test_unified_physical_city_turn import Harness
from openpilot.selfdrive.controls.lib import city_turn_lane_control as l

class LaneControlTests(unittest.TestCase):
  def test_strong_pair_correction_right_left(self):
    for sign in (-1,1):
      m=fixture(sign,offset=sign*.45)
      d=2 if sign==1 else 1
      delta,reason=l.geometry_target(m,d,30.,3.)
      self.assertEqual(reason,'OBSERVED_LANE_CANDIDATE')
      self.assertGreater(sign*delta,0.)
      self.assertLessEqual(abs(delta),l.MAX_DELTA_K)

  def test_weak_missing_or_narrow_never_commands(self):
    for mode in ('weak','missing','narrow','ambiguous'):
      m=fixture(offset=1.9 if mode=='ambiguous' else .45,narrow=mode=='narrow')
      if mode=='weak':m.laneLineProbs=[.4]*4
      if mode=='missing':m.roadEdgeStds=[.04,5.]
      delta,_=l.geometry_target(m,2,30.,3.)
      self.assertEqual(delta,0.,mode)

  def test_footprint_width_and_reference_uncertainty(self):
    m=fixture(narrow=True)
    p=l.g.model_path(m,0.)
    self.assertFalse(l._rect_fits(p,l.g.road_edges(m)))
    m=fixture()
    p=l.g.model_path(m,0.)
    self.assertTrue(l._rect_fits(p,l.g.road_edges(m)))

  def _frame(self,m,i,stamp,speed=3.):
    m.frameId=i;m.action=N(desiredCurvature=.02)
    p=dict(owner='driver',id=1,direction=2,measured_heading_deg=30.,
           frame_id=i,execution=dict(controller='physical_stalk',state='TURN',cue=True,
                                      direction_guard=True,model_owned=True,source_frame=i))
    v=l.candidate_for_plan(m,p,speed,stamp,clock=lambda:stamp)
    return p,v

  def test_ramp_persistence_and_immediate_revocation(self):
    m=fixture();holder=[None];c=l.LaneGeometryCorrection(reader=lambda:holder[0]);result=[]
    for i in range(10):
      t=100+i*.05;p,holder[0]=self._frame(m,i,t)
      result.append(c.update(m,p,3.,.02,t,.05,allowed=True))
    self.assertEqual(result[:2],[.02,.02])
    self.assertGreater(result[-1],.02)
    self.assertLessEqual(result[-1]-.02,min(l.MAX_DELTA_K,l.MAX_RELATIVE_DELTA*.02)+1e-9)
    self.assertLessEqual(max(b-a for a,b in zip(result,result[1:])),l.DELTA_RATE*.05+1e-9)
    self.assertEqual(c.update(m,p,3.,.02,101.,.01,allowed=False),.02)
    self.assertEqual(c.applied,0.)

  def test_missing_evidence_withdraws_correction(self):
    m=fixture();holder=[None];c=l.LaneGeometryCorrection(reader=lambda:holder[0])
    for i in range(10):
      t=100+i*.05;p,holder[0]=self._frame(m,i,t);c.update(m,p,3.,.02,t,.05,allowed=True)
    m.frameId+=1;m.laneLineProbs=[0.]*4
    self.assertEqual(c.update(m,p,3.,.02,101.,.01,allowed=True),.02)

  def test_stale_and_wrong_maneuver_results_withdraw_correction(self):
    m=fixture();holder=[None];c=l.LaneGeometryCorrection(reader=lambda:holder[0])
    for i in range(5):
      t=100+i*.05;p,holder[0]=self._frame(m,i,t);c.update(m,p,3.,.02,t,.05,allowed=True)
    m.frameId+=3
    self.assertEqual(c.update(m,p,3.,.02,101.,.01,allowed=True),.02)
    p,holder[0]=self._frame(m,20,102.)
    holder[0]['id']=3
    self.assertEqual(c.update(m,p,3.,.02,102.,.01,allowed=True),.02)

  def test_worker_late_result_not_published(self):
    m=fixture();p,_=self._frame(m,0,100.)
    timestamps=iter((100.,100.15))
    self.assertIsNone(l.candidate_for_plan(m,p,3.,100.,clock=lambda:next(timestamps)))

  def test_owner_executor_calls_real_geometry_and_override(self):
    h=Harness(1)
    for i in range(25):r=h.step(i,speed=3.)
    self.assertEqual(r.p['execution']['state'],'TURN')
    m=fixture();m.action=N(desiredCurvature=.02)
    c=r.c;c.vEgo=3.
    holder=[None];h.executor.lane_geometry.reader=lambda:holder[0]
    result=[]
    for i in range(10):
      t=r.t+(i+1)*.05;m.frameId=r.m.frameId+i+1
      p=dict(r.p,frame_id=m.frameId,producer_mono=t,measured_heading_deg=30.)
      p['execution']=dict(p['execution'],source_frame=m.frameId,model_owned=True)
      decision=dict(r.decision,city_turn_plan=p,received_mono=t,frame_id=m.frameId)
      holder[0]=l.candidate_for_plan(m,p,c.vEgo,t,clock=lambda:t)
      result.append(h.executor.update(.02,c,True,decision,m,True,t))
    self.assertGreater(max(result),.02,result)
    c.steeringPressed=True
    self.assertEqual(h.executor.update(.02,c,True,decision,m,True,t+.01),.02)

if __name__=='__main__':unittest.main()
