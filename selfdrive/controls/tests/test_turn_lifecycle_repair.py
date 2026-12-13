"""Producer/consumer regressions for approach tracking and model pulse expiry."""
import unittest
from types import SimpleNamespace as N
import numpy as np
from openpilot.selfdrive.controls.lib.dynamic_turn_tracking import DynamicTurnTracking
from openpilot.selfdrive.controls.lib.turn_instruction_refresh import TurnInstructionRefresh
from openpilot.selfdrive.controls.lib.city_turn_plan import CityTurnPlan
from openpilot.selfdrive.modeld.modeld import InputQueues
from openpilot.selfdrive.controls.tests.test_dynamic_turn_tracking import model


class TurnLifecycleRepairTests(unittest.TestCase):
  def test_actual_plan_producer_approach_to_complete(self):
    cs=N(vEgo=6.,canValid=True,steeringPressed=False,steeringDisengage=False,
         leftBlinker=False,rightBlinker=True,leftBlindspot=False,rightBlindspot=False,gearShifter='drive')
    intent=N(phase='TURN',blocked=False,started=0.,physical_turn_started=False,
             intent_path_acquired=True,turn_locked=True,last_gates={'path_credible':True},
             heading=0.,queue_waiting=False,stop_armed=False,reason='TURN_IN_PROGRESS')
    producer=CityTurnPlan();tracking=DynamicTurnTracking()
    for i,(phase,physical,expected) in enumerate((('TURN',False,'APPROACH'),('TURN',True,'TURN'),('EXIT',True,'EXIT'),('COMPLETE',True,'HANDOFF'))):
      now=1.+i*.05;m=model(.016,.1,i+1)
      intent.phase=phase;intent.physical_turn_started=physical
      p=producer.update(intent=intent,model=m,cs=cs,now=now,enabled=True,inputs_valid=True,controller='controller',direction=2,owner='driver')
      self.assertEqual(p['phase'],expected)
      result=tracking.update(.016,.010,6.,m,p,enabled=True,active=True,healthy=True,overriding=False,now=now)
      if expected=='HANDOFF':self.assertEqual(result,.016)
      else:self.assertGreater(result,.016)

  def test_expiry_during_long_approach_not_during_exit(self):
    for direction in (1,2):
      helper=TurnInstructionRefresh();pulses=[]
      for i in range(220):
        t=i*.05;physical=t>=5.4;phase='TURN' if t<8 else 'EXIT'
        if helper.update(direction,'same-request',True,False,6.,t,actively_turning=t>=4.,phase=phase,physical_turn_started=physical):pulses.append(t)
      self.assertEqual(len(pulses),1)
      self.assertGreaterEqual(pulses[0],4.2)
      self.assertLess(pulses[0],5.)

  def test_real_input_queue_retains_pre_entry_renewal(self):
    helper=TurnInstructionRefresh();q=InputQueues(5,20,2)
    q.update_dtypes_and_shapes({'desire_pulse':np.dtype(np.float32)},{'desire_pulse':(1,25,8)})
    q.reset();pulse_frames=[]
    for i in range(220):
      t=i*.05;physical=t>=5.4;phase='TURN' if t<8 else 'EXIT'
      refresh=helper.update(2,'same-request',True,False,6.,t,actively_turning=t>=4.,phase=phase,physical_turn_started=physical)
      desire=np.zeros(8,dtype=np.float32)
      if i==0 or refresh:desire[2]=1.;pulse_frames.append(i)
      q.enqueue({'desire_pulse':desire})
      if 100<=i<=160:self.assertTrue(q.get('desire_pulse')['desire_pulse'][0,:,2].any())
    self.assertEqual(len(pulse_frames),2)
    self.assertFalse(q.get('desire_pulse')['desire_pulse'][0,:,2].any())

  def test_physical_entry_latch_survives_phase_regression(self):
    h=TurnInstructionRefresh()
    for i in range(220):
      t=i*.05
      self.assertFalse(h.update(2,'same',True,False,6.,t,phase='TURN' if i==0 else 'ARMED',physical_turn_started=i==0))

  def test_exit_never_rearms_even_if_physical_flag_lost(self):
    h=TurnInstructionRefresh()
    for i in range(220):
      self.assertFalse(h.update(2,'same',True,False,6.,i*.05,phase='EXIT' if i==0 else 'TURN',physical_turn_started=False))

  def test_invalid_physical_evidence_fails_closed(self):
    h=TurnInstructionRefresh()
    for i in range(220):
      self.assertFalse(h.update(2,'same',True,False,6.,i*.05,phase='TURN',physical_turn_started='false'))

  def test_no_pre_entry_steering_from_unacquired_or_straight_plan(self):
    from openpilot.selfdrive.controls.tests.test_dynamic_turn_tracking import plan
    for acquired,k in ((False,.016),(True,.0002)):
      p=plan(1.);p.update(phase='APPROACH',acquired=acquired)
      h=DynamicTurnTracking();m=model(k,frame=1)
      self.assertEqual(h.update(k,0.,6.,m,p,enabled=True,active=True,healthy=True,overriding=False,now=1.),k)


if __name__=='__main__':
  unittest.main()
