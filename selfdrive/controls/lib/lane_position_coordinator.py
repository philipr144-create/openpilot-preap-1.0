"""One bounded lane-position output, with clearance ahead of position preference."""
import math
from openpilot.selfdrive.controls.lib.lane_centering import LaneCenteringAssist
from openpilot.selfdrive.controls.lib.lane_clearance_guard import LaneClearanceGuard


def turn_maneuver_active(plan, *, city_turn_path=False, smoothing=False):
  """The caller supplies a freshly paired CityTurnPlan, never raw lamp intent."""
  return bool(city_turn_path or smoothing or isinstance(plan, dict) and
              plan.get('phase') in ('ACQUIRE', 'WAITING', 'APPROACH', 'TURN', 'EXIT', 'HANDOFF'))


class LanePositionCoordinator:
  def __init__(self):
    self.centering = LaneCenteringAssist()
    self.guard = LaneClearanceGuard()
    self.applied_accel = 0.0
    self.reason = 'off'

  def update(self, model, speed, curvature, *, centering_enabled, guard_enabled,
             active, healthy, overriding, maneuver=False, strength=1,
             offset_setting=0, dt=0.01):
    centering = self.centering.update(
      model, speed, curvature, enabled=centering_enabled, active=active,
      healthy=healthy, overriding=overriding or maneuver, strength=strength,
      offset_setting=offset_setting, dt=dt,
      clearance_bound=(self.guard.HALF_WIDTH + self.guard.CLEARANCE) if guard_enabled else None,
      integral_enabled=(guard_enabled and self.guard.good_time >= self.guard.QUALIFY_TIME
                        and self.guard.reason in ('clear', 'correcting', 'limited')),
      integral_allowed=(guard_enabled and self.guard.good_time >= self.guard.QUALIFY_TIME
                        and not self.guard.preference_constrained
                        and not self.guard.preferred_fallback and not self.guard.limited))
    preferred_accel = centering * speed**2 if math.isfinite(speed) else 0.0
    combined = self.guard.update(
      model, speed, curvature, enabled=guard_enabled, active=active,
      healthy=healthy, overriding=overriding, maneuver=maneuver, dt=dt,
      preferred_accel=preferred_accel, preferred_valid=self.centering.good_time >= 0.5,
      centering_active=centering_enabled)
    # The guard returns the complete constrained preference, not an additive
    # correction. Never sum its output with centering a second time.
    result = combined if guard_enabled else centering
    self.applied_accel = result * speed**2 if math.isfinite(speed) else 0.0
    self.reason = self.guard.reason if guard_enabled else ('centering' if centering_enabled else 'off')
    return result
