"""Offroad regression tests; no messaging publishers or CAN output."""
import importlib.util
import math
import os
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

ROOT=Path(os.environ.get('NAP_CANDIDATE_ROOT', str(Path(__file__).resolve().parents[3])))
def load(name,path):
  spec=importlib.util.spec_from_file_location(name, ROOT/path)
  module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);return module
engmod=load('candidate_engagement','opendbc_repo/opendbc/car/tesla/preap/engagement.py')
steermod=load('candidate_controller','opendbc_repo/opendbc/car/tesla/carcontroller.py')
corner=load('candidate_corner','selfdrive/controls/lib/corner_assist.py')
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CruiseButtons, CarControllerParams
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.lateral import apply_steer_angle_limits_vm

class SafetyRepair(unittest.TestCase):
  def eng(self):
    e=engmod.PreAPEngagement(False,750);e._consume_voice_speed_request=lambda *a:None;return e
  def tick(self,e,button=0,prev=0):
    return e.process_buttons(button,prev,1000,73.4*CV.MPH_TO_MS,'MPH',True,True,True,False)
  def test_exact_107_reproduction_and_fix(self):
    # Old code: map capture 70 mph, stale prior map 35 mph, then +2 mph trim.
    old=round(70*CV.MPH_TO_MS*CV.MS_TO_KPH,1)
    stale=round(35*CV.MPH_TO_MS*CV.MS_TO_KPH,1)
    old_result=round(old+max(0,old-stale),1)*CV.KPH_TO_MS+2*CV.MPH_TO_MS
    self.assertAlmostEqual(old_result,47.866,places=3)
    e=self.eng();e.last_mpp_limit_mps=35*CV.MPH_TO_MS
    with patch.object(e,'_read_map_limit',return_value=70*CV.MPH_TO_MS):
      self.tick(e,CruiseButtons.MAIN)
      self.assertAlmostEqual(e.pedal_speed_kph,112.7)
      self.tick(e)
      self.assertAlmostEqual(e.pedal_speed_kph*CV.KPH_TO_MS+2*CV.MPH_TO_MS,72*CV.MPH_TO_MS,delta=.02)
  def test_explicit_stalk_offset_survives_map_change_without_ratchet(self):
    e=self.eng();e.cruiseEnabled=e.enableLongControl=True;e.last_mpp_limit_mps=55*CV.MPH_TO_MS;e.pedal_speed_kph=round(55*CV.MPH_TO_KPH,1)
    with patch.object(e,'_read_map_limit',return_value=55*CV.MPH_TO_MS):
      self.tick(e,CruiseButtons.RES_ACCEL)
    offset=e.mpp_driver_offset_kph
    for mph in [45,70,35,70,45,70]:
      with patch.object(e,'_read_map_limit',return_value=mph*CV.MPH_TO_MS): self.tick(e)
      self.assertAlmostEqual(e.pedal_speed_kph,round(round(mph*CV.MPH_TO_KPH,1)+offset,1))
  def test_map_rejects_stale_nonfinite_and_out_of_range(self):
    from tempfile import NamedTemporaryFile
    # Route only this reader's open to an isolated file; never touch live shm.
    import builtins
    for raw in ['nan','inf','-1','50','1'*65,'31.2928']:
      with NamedTemporaryFile(mode='w+') as f:
        f.write(raw);f.flush()
        expected=raw=='31.2928'
        with patch('builtins.open',side_effect=lambda *a,**k:builtins_open(f.name,*a[1:],**k)):
          self.assertEqual(engmod.PreAPEngagement._read_map_limit() is not None,expected)
        os.utime(f.name,(1,1))
        with patch('builtins.open',side_effect=lambda *a,**k:builtins_open(f.name,*a[1:],**k)):
          self.assertIsNone(engmod.PreAPEngagement._read_map_limit())
  def test_corrupt_saved_target_bounded_on_resume(self):
    for target in [float('nan'),float('inf'),270.,169.1]:
      e=self.eng();e.cruiseEnabled=True;e.brake_paused_long=True;e.resume_target_kph=target
      e.process_brake_resume(1000,4.,False,True,True,True,True,True)
      self.assertTrue(math.isfinite(e.pedal_speed_kph));self.assertLessEqual(e.pedal_speed_kph,145.)
  def test_final_steering_limit_after_smoothing_speed_jump_and_reversal(self):
    vm=VehicleModel(CarInterface.get_non_essential_params('TESLA_MODEL_S_HW3'))
    for previous,target,delta,speed in [(100,90,3,8.5),(100,80,-.1,20),(20,-20,3,7),(-100,-90,-3,8.5)]:
      limited=apply_steer_angle_limits_vm(target,previous,speed,previous,True,CarControllerParams,vm)
      result=steermod.limit_smoothed_angle(previous,limited,delta,speed,previous,True,CarControllerParams,vm)
      self.assertEqual(result,apply_steer_angle_limits_vm(result,previous,speed,previous,True,CarControllerParams,vm))
      if limited<=previous:self.assertLessEqual(result,previous)
      else:self.assertGreaterEqual(result,previous)
  def test_shared_turn_retains_plan_during_driver_override_without_actuation(self):
    c=corner.CornerAssist();c.config['corner_assist']=True
    cs=NS(canValid=True,steeringPressed=False,steeringDisengage=False,gasPressed=True,brakePressed=False,gearShifter='drive',vEgo=8.45,steeringAngleDeg=93.,leftBlinker=True,rightBlinker=False,leftBlindspot=False,rightBlindspot=False)
    cc=NS(latActive=True,longActive=False);model=NS(action=NS(desiredCurvature=-.04182))
    class SM(dict):pass
    sm=SM(carState=cs,carControl=cc,modelV2=model);sm.valid=sm.alive={k:True for k in sm};sm.logMonoTime={k:10e9 for k in sm}
    plan={'id':'test','direction':1,'phase':'TURN','lateral_phase':'TURNING','profile':{}}
    decision={'city_turns_enabled':True,'signal_owner':'driver','source':'driver_desire_helper','tap_signal_active':False,'synthetic_indicator_request':'none','manual_turn_direction':1,'manual_turn_phase':'TURNING'}
    cp=NS(steerRatio=15.,wheelbase=2.96)
    with patch.object(corner,'paired_turn_plan',return_value=plan),patch.object(corner,'paired_decision',return_value=True),patch.object(corner,'profile_target',return_value=12.),patch.object(corner,'driver_braking',return_value=False):
      self.assertIsNone(c.prepare_shared(sm,cp,True,.895,decision,10.))
      self.assertEqual(c.turn_plan.owner,'DRIVER');self.assertLess(c.turn_plan.target,8.45);self.assertGreater(c.turn_plan.target,.895)
      cs.gasPressed=False
      self.assertIsNone(c.prepare_shared(sm,cp,True,30.,decision,10.05));self.assertEqual(c.turn_plan.owner,'WAIT_LONG')
      cc.longActive=True
      target=c.prepare_shared(sm,cp,False,30.,decision,10.10)
      self.assertIsNotNone(target);self.assertLess(target,8.45);self.assertEqual(c.turn_plan.owner,'PLANNER')
      decision['tap_signal_active']=True
      self.assertIsNone(c.prepare_shared(sm,cp,False,30.,decision,10.15));self.assertIsNone(c.turn_plan.target)

builtins_open=open
if __name__=='__main__':unittest.main(verbosity=2)
