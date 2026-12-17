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


def _rolling_profiles(forecast, speeds, direction):
  """Transfer yaw from the early rise to the late rise, in travelled distance."""
  k = [direction * value for value in forecast]
  if min(k) < 0:
    return
  # Resampled, constant-curvature intervals differ by floating-point noise.
  # Stop before the first real unwind, even if another peak follows.
  first_fall = next((i for i,(a,b) in enumerate(zip(k,k[1:])) if a > b + 1e-12), len(k)-1)
  peak = max(k[:first_fall+1])
  end = next(i for i,x in enumerate(k) if x >= peak - 1e-12)
  if peak <= 0 or end < 3:
    return
  # Zero weight at straight, peak and throughout the unwind. A common dt
  # cancels in the distance-weighted centroid and the yaw integral.
  weight = [v * (1. - v/peak) for v in k[:end]]
  total = sum(speeds[:end])
  if total <= 0:
    return
  distance = 0.
  stations = []
  for v in speeds[:end]:
    stations.append((distance + .5*v) / total)
    distance += v
  mass = sum(v*w for v, w in zip(speeds, weight))
  if mass <= 0:
    return
  center = sum(s*v*w for s,v,w in zip(stations, speeds, weight)) / mass
  for gain in (.125, .25, .375, .5, .625, .75, .875, 1.):
    rise = [a + gain*w*(s-center) for a,w,s in zip(k, weight, stations)]
    if min(rise) < 0 or max(rise) > peak or any(a > b + 1e-12 for a,b in zip(rise, rise[1:]+[k[end]])):
      continue
    yield tuple(direction*a for a in rise) + tuple(forecast[end:])


def select_rolling_entry(origin, speeds, forecast, previous, dt, direction, limits, corridor,
                         receiving_lane, receiving_start, body, *, geometry_verified,
                         predict_response, rolling, city, overriding):
  """Offline only. None means no verified proposal. No steering interface.

  Use surveyed polygons in the rear-axle frame and a response model initialized
  to the recorded state. Both the nominal and responding vehicle must fit.
  """
  if (rolling is not True or city is not True or overriding is not False
      or geometry_verified is not True or not callable(predict_response)
      or type(direction) is not int or direction not in (-1, 1)):
    return None
  try:
    count = len(forecast)
    if (not 3 <= count <= 999 or len(speeds) != count or len(corridor) != count
        or type(receiving_start) is not int or not 0 <= receiving_start < count
        or len(origin) != 3 or not all(math.isfinite(x) for x in (*origin, previous, *forecast))
        or not all(1.5 <= v < 22*.44704 for v in speeds)
        or not all(math.isfinite(x) and x > 0 for x in
                   (dt, limits.curvature, limits.curvature_rate, limits.lateral_accel))):
      return None
  except (AttributeError, TypeError, ValueError, OverflowError):
    return None

  def assess(commands):
    last = previous
    for v,k in zip(speeds,commands):
      if (not math.isfinite(k) or k*direction < 0 or abs(k) > limits.curvature
          or abs(k-last) > limits.curvature_rate*dt or v*v*abs(k) > limits.lateral_accel):
        return 'unavailable'
      last = k
    poses = integrate(origin, speeds, commands, dt)
    result = assess_turn(poses, corridor, receiving_lane, body, geometry_verified=True)
    if result.status != 'clear':
      return result.status
    exit_cells = [receiving_lane]*(count-receiving_start)
    return assess_turn(poses[receiving_start:], exit_cells, receiving_lane, body,
                       geometry_verified=True).status

  def check(commands):
    nominal = assess(commands)
    if nominal not in ('clear', 'footprint_crosses_boundary'):
      return None
    try:
      response = predict_response(commands)
      if response is None or len(response) != count:
        return None
      actual = assess(response)
    except (AttributeError, ArithmeticError, TypeError, ValueError):
      return None
    if actual not in ('clear', 'footprint_crosses_boundary'):
      return None
    return nominal == actual == 'clear'

  original = tuple(forecast)
  clear = check(original)
  if clear is None:
    return None
  if clear:
    return original
  for proposal in _rolling_profiles(original, speeds, direction):
    if check(proposal):
      return proposal
  return None
