import unittest

from openpilot.selfdrive.controls.lib import turn_instruction_refresh as m

class PulseFix(unittest.TestCase):
 def tick(self,r,t,phase='ARMED',turning=False,valid=True,speed=6,direction=2,controller='ctrl',waiting=False):
  return r.update(direction,controller,valid,waiting,speed,t,turning,phase=phase)
 def test_incident_exit(self):
  r=m.TurnInstructionRefresh();pulses=[]
  for i in range(200):
   t=i*.05;phase='ARMED' if t<2 else 'TURN' if t<8.8 else 'EXIT' if t<9.1 else 'COMPLETE'
   if self.tick(r,t,phase,2<=t<9):pulses.append(t)
  self.assertEqual(pulses,[])
 def test_latch_survives_invalid_and_phase_regression(self):
  r=m.TurnInstructionRefresh()
  for i in range(220):
   t=i*.05
   self.assertFalse(self.tick(r,t,'TURN' if i==0 else 'ARMED',False,i!=3))
 def test_queue_refresh_and_rollout(self):
  r=m.TurnInstructionRefresh();p=[]
  for i in range(220):
   t=i*.05
   if self.tick(r,t,speed=0,waiting=True):p.append(t)
  self.assertGreaterEqual(len(p),2)
  r=m.TurnInstructionRefresh()
  for i in range(10):self.tick(r,i*.05,speed=0,waiting=True)
  q=[]
  for i in range(20):
   if self.tick(r,.5+i*.05,speed=1):q.append(i)
  self.assertEqual(len(q),1)
 def test_unknown_phase_fails_closed(self):
  r=m.TurnInstructionRefresh()
  for i in range(200):self.assertFalse(self.tick(r,i*.05,None))
 def test_new_request_rearms(self):
  r=m.TurnInstructionRefresh();self.tick(r,0,'TURN');p=[]
  for i in range(110):
   if self.tick(r,1+i*.05,controller='new'):p.append(i)
  self.assertEqual(len(p),1)
 def test_curvature_latch_even_if_phase_delayed(self):
  r=m.TurnInstructionRefresh()
  for i in range(220):self.assertFalse(self.tick(r,i*.05,turning=i==20))
if __name__ == "__main__":
 unittest.main()
