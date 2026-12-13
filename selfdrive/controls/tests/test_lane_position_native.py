"""Regression coverage for actual cereal builders/readers; no vehicle I/O."""
import unittest
from cereal import log
from openpilot.selfdrive.controls.lib.lane_position_coordinator import LanePositionCoordinator


def native_model():
  m = log.ModelDataV2.new_message()
  xs = [float(i * 2) for i in range(33)]
  m.position.x = xs
  m.position.y = [0.] * len(xs)
  m.laneLines = [{'x': xs, 'y': [y] * len(xs)} for y in (-5., -1.75, 1.75, 5.)]
  m.laneLineProbs = [.1, .99, .99, .1]
  m.meta.laneChangeState = 'off'
  m.meta.desireState = [1., 0., 0., 0., 0., 0., 0., 0.]
  return m


def tick(c, m, **kw):
  args = dict(centering_enabled=True, guard_enabled=True, active=True,
              healthy=True, overriding=False, maneuver=False, strength=2,
              offset_setting=2, dt=.01)
  args.update(kw)
  return c.update(m, 25., 0., **args)


class NativeLanePositionTests(unittest.TestCase):
  def exercise(self, reader):
    c = LanePositionCoordinator()
    m = native_model()
    for i in range(1000):
      m.frameId = i // 5 + 1
      v = tick(c, m.as_reader() if reader else m)
      self.assertLessEqual(abs(v * 625), .150001)
    self.assertGreater(c.centering.integral_accel, 0., 'Must execute the formerly crashing qualified branch')
    return c, m

  def test_actual_reader_runs_through_integral_activation(self):
    self.exercise(True)

  def test_actual_builder_runs_through_integral_activation(self):
    self.exercise(False)

  def test_reader_driver_handover_clears_memory(self):
    c, m = self.exercise(True)
    self.assertEqual(tick(c, m.as_reader(), overriding=True), 0.)
    self.assertEqual(c.centering.integral_accel, 0.)

  def test_reader_confidence_loss_clears_memory_and_fades(self):
    c, m = self.exercise(True)
    m.laneLineProbs = [.1, .99, .1, .1]
    for i in range(300):
      m.frameId = 1000 + i // 5
      tick(c, m.as_reader())
      self.assertEqual(c.centering.integral_accel, 0.)
    self.assertEqual(c.applied_accel, 0.)


if __name__ == '__main__':
  unittest.main()
