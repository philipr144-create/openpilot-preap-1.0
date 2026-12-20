import unittest
from openpilot.selfdrive.controls.lib.turn_instruction_refresh import TurnInstructionRefresh


class TestDynamicRefresh(unittest.TestCase):
  def pulses(self, changes, frames=110):
    r = TurnInstructionRefresh()
    result = []
    for i in range(frames):
      kw = dict(direction=1, controller='stalk', valid=True, waiting=False,
                speed=5., now=i*.05, phase='CANDIDATE', physical_turn_started=False)
      kw.update(changes(i))
      if r.update(**kw):
        result.append(i)
    return result

  def test_rolling_both_directions(self):
    for direction in (1, 2):
      self.assertEqual(self.pulses(lambda i: dict(direction=direction)), [84])

  def test_no_repeated_pulse_on_transition(self):
    self.assertEqual(self.pulses(lambda i: dict(phase='CANDIDATE' if i < 60 else 'TURN')), [84])

  def test_exit_and_physical_entry_latch(self):
    for condition in (dict(phase='EXIT'), dict(phase='CANCELLED'), dict(physical_turn_started=True)):
      self.assertFalse(self.pulses(lambda i: condition if i == 59 else {}, 200))

  def test_new_direction_or_controller_does_not_inherit_clock(self):
    for condition in (dict(direction=2), dict(controller='replacement')):
      self.assertFalse(self.pulses(lambda i: condition if i >= 75 else {}))

  def test_no_authority_from_lamp_or_motion(self):
    for condition in (dict(valid=False), dict(direction=0), dict(controller=None),
                      dict(speed=14.), dict(speed=0.), dict(waiting=True), dict(actively_turning=True),
                      dict(physical_turn_started=None), dict(phase='UNKNOWN'), dict(speed=float('nan'))):
      self.assertFalse(self.pulses(lambda i: condition))

  def test_invalid_frame_and_time_gap_reset_timer(self):
    self.assertFalse(self.pulses(lambda i: dict(valid=False) if i==76 else {}))
    self.assertFalse(self.pulses(lambda i: dict(now=i*.05+.25) if i>=76 else {}))

  def test_real_owner_can_condition_without_claiming_a_path(self):
    from openpilot.selfdrive.controls.lib.tests.test_scarab_pipeline import TestScarabPipeline
    h = TestScarabPipeline()
    h.setUp()
    r = TurnInstructionRefresh()
    pulses = []
    for j in range(115):
      m,d,t = h.step(j, curve=j>=100)
      owner = h.dh.manual_entry
      p = d['city_turn_plan']
      if j < 100:
        self.assertEqual(p['phase'], 'ACQUIRE')
        self.assertIsNone(p['profile'])
      if r.update(1,'test',h.dh.manual_turn_command_active,False,h.cs.vEgo,t,
                  actively_turning=abs(m.action.desiredCurvature)>=.005,
                  phase=owner.phase,physical_turn_started=owner.physical_turn_started):
        pulses.append(j)
    self.assertEqual(pulses,[84])
    self.assertTrue(p['profile'])
    self.assertFalse(p['execution']['seed'])
