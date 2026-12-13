"""Resolve contradictory Normal-mode model signals without changing MPC limits."""
import math


def model_requests_drive(accel, forecast, *, valid, blocked):
  """A low gas-pedal prediction alone must not override explicit drive intent.

  This only removes the extra coast preference. Caller retains the selected
  request, including MPC lead/curve/speed/stop braking and all later limits.
  Incomplete inputs or any hazard evidence retain existing behavior.
  """
  if blocked or not valid or not forecast.full_horizon:
    return False
  if forecast.planned_stop or forecast.near_braking:
    return False
  if not math.isfinite(accel) or accel < .10:
    return False
  near = [v for t, v in zip(forecast.times, forecast.speeds) if t <= 3.]
  return bool(near) and min(near) >= forecast.speeds[0] - .30
