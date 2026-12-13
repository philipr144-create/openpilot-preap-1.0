"""Offline evaluation of earlier turn-in along a verified receiving corridor.

All poses use a rear-axle reference, metres and radians. Curvature is signed
in the pose frame. Stations are equally spaced in time. Advance candidates
use only the forecast available at the decision frame.
"""
from dataclasses import dataclass
import math

from .clearance import assess_turn


@dataclass(frozen=True)
class Limits:
  curvature: float
  curvature_rate: float
  lateral_accel: float


def integrate(origin, speeds, commands, dt):
  poses = [origin]
  for speed, k in zip(speeds, commands):
    x, y, yaw = poses[-1]
    length = speed * dt
    angle = length * k
    half = angle / 2
    chord = length * (math.sin(half) / half if half else 1.)
    poses.append((x + chord * math.cos(yaw + half), y + chord * math.sin(yaw + half), yaw + angle))
  return poses


def earlier_entry(commands, speeds, sign, steps):
  """Redistribute rotation earlier, trimming peak curvature to preserve net yaw."""
  result = list(commands)
  peak = 0
  while peak + 1 < len(commands) and 0 <= sign*commands[peak] <= sign*commands[peak+1]:
    peak += 1
  for i in range(peak):
    result[i] = commands[min(i + steps, peak)]
  if result == list(commands):
    return result
  end = peak + 1
  while end < len(commands) and 0 < sign*commands[end] <= sign*commands[end-1]:
    end += 1
  # With a common sample time, sum(speed * curvature) is proportional to yaw.
  target = sum(v*sign*k for v, k in zip(speeds[:end], commands[:end]))
  low, high = 0., sign*commands[peak]
  for _ in range(40):
    cap = (low + high) / 2
    rotation = sum(v * min(cap, sign*k) for v, k in zip(speeds[:end], result[:end]))
    if rotation < target:
      low = cap
    else:
      high = cap
  result[:end] = [sign * min(high, sign*k) for k in result[:end]]
  return result


def select_entry(origin, speeds, forecast, previous, dt, direction, limits, corridor,
                 receiving_lane, receiving_start, body, *, geometry_verified, predict_response,
                 max_advance_s):
  """Return a clearance-checked schedule or None. No actuator interface.

  predict_response must model the vehicle and its existing downstream limits
  from the observed initial state. It returns interval curvatures at the given
  speeds, or None when it cannot bound response. body.uncertainty must cover
  response uncertainty, survey error and arc-to-chord interpolation error.
  """
  count = len(forecast)
  if (geometry_verified is not True or predict_response is None or direction not in (-1, 1)
      or not 2 <= count <= 999 or len(speeds) != count or len(corridor) != count
      or type(receiving_start) is not int or not 0 <= receiving_start < count
      or not all(math.isfinite(v) for v in (*forecast, *speeds, previous, dt, max_advance_s))
      or dt <= 0 or max_advance_s < 0 or min(speeds) < 0
      or not all(math.isfinite(v) and v > 0 for v in (limits.curvature, limits.curvature_rate, limits.lateral_accel))):
    return None

  def clears(curvatures):
    poses = integrate(origin, speeds, curvatures, dt)
    for path, cells in ((poses, corridor), (poses[receiving_start:], [receiving_lane]*(count-receiving_start))):
      if assess_turn(path, cells, receiving_lane, body, geometry_verified=True).status != 'clear':
        return False
    return True

  # Prefer the original, then the smallest advance that clears both sides.
  for steps in range(min(count-1, math.floor(max_advance_s/dt + 1e-9)) + 1):
    commands = earlier_entry(forecast, speeds, direction, steps)
    last = previous
    feasible = True
    for speed, k in zip(speeds, commands):
      if abs(k) > limits.curvature or abs(k-last) > limits.curvature_rate*dt or speed**2*abs(k) > limits.lateral_accel:
        feasible = False
        break
      last = k
    if not feasible or not clears(commands):
      continue
    response = predict_response(tuple(commands))
    if response is not None and len(response) == count and all(math.isfinite(k) for k in response) and clears(response):
      return tuple(commands)
  return None
