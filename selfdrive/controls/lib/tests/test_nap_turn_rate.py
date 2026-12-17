import unittest

from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature


class TestNAPTurnRate(unittest.TestCase):

  def test_stock_behavior_unchanged_without_override(self):
    # At 4 m/s, stock rate is 5/16 = 0.3125 curvature/s.
    # One 100 Hz control frame therefore permits ~0.003125.
    out, _ = clip_curvature(
      4.0,
      0.0,
      0.10,
      0.0,
    )

    self.assertGreater(out, 0.002)
    self.assertLess(out, 0.004)


  def test_low_speed_rate_override_turn_in(self):
    out, _ = clip_curvature(
      4.0,
      0.0,
      0.10,
      0.0,
      max_curvature_rate_override=0.80,
    )

    # 0.80 curvature/s * 0.01 s = about 0.008/frame.
    self.assertGreater(out, 0.007)
    self.assertLess(out, 0.009)


  def test_low_speed_rate_override_unwind(self):
    out, _ = clip_curvature(
      4.0,
      0.10,
      0.0,
      0.0,
      max_curvature_rate_override=1.20,
    )

    # 1.20 curvature/s * 0.01 s = about 0.012/frame.
    self.assertGreater(out, 0.087)
    self.assertLess(out, 0.089)


  def test_rolling_phase_buildup_below_stock_rate(self):
    # At 7 m/s, stock rate is 5/49 = 0.102/s; phase-gated rolling entry can
    # gently ramp below stock rate only when allow_below_stock_rate=True.
    out_default, _ = clip_curvature(
      7.0,
      0.0,
      0.05,
      0.0,
      max_curvature_rate_override=0.06,
    )
    self.assertAlmostEqual(out_default, 5.0 / 49.0 * 0.01, places=5)

    out_phase, _ = clip_curvature(
      7.0,
      0.0,
      0.05,
      0.0,
      max_curvature_rate_override=0.06,
      allow_below_stock_rate=True,
    )
    self.assertAlmostEqual(out_phase, 0.0006, places=5)

  def test_acceleration_limit_still_applies(self):
    # Override must NOT bypass lateral-acceleration protection.
    out, _ = clip_curvature(
      10.0,
      0.0,
      1.0,
      0.0,
      max_curvature_rate_override=100.0,
    )

    # 3 m/s^2 / 10^2 = 0.03 curvature.
    self.assertAlmostEqual(out, 0.03, places=4)


  def test_max_curvature_still_applies(self):
    out, _ = clip_curvature(
      1.0,
      0.0,
      1.0,
      0.0,
      max_curvature_rate_override=100.0,
    )

    self.assertAlmostEqual(out, 0.2, places=4)


if __name__ == "__main__":
  unittest.main()
