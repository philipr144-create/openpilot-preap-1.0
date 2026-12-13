"""Offline city-turn clearance using surveyed, frame-aligned corridor cells.

Each cell is a counterclockwise convex polygon that must lie within verified
drivable space. Assign a cell per path interval. The receiving-lane polygon
is separate and must contain the complete final vehicle footprint.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class Footprint:
  front: float  # Reference point to front bumper.
  rear: float   # Reference point to rear bumper.
  half_width: float  # Include mirrors if they are part of the required envelope.
  uncertainty: float  # Combined geometry, pose, tracking, and interpolation allowance.


@dataclass(frozen=True)
class Clearance:
  status: str
  margin_m: float | None = None
  interval: int | None = None


def _edges(polygon):
  if len(polygon) < 3 or not all(len(p) == 2 and all(map(math.isfinite, p)) for p in polygon):
    raise ValueError('invalid polygon')
  edges = []
  for a, b in zip(polygon, (*polygon[1:], polygon[0])):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    if length < 1e-6:
      raise ValueError('duplicate polygon vertex')
    nx, ny = -dy / length, dx / length
    offset = nx * a[0] + ny * a[1]
    if any(nx * x + ny * y < offset - 1e-8 for x, y in polygon):
      raise ValueError('polygon must be convex and counterclockwise')
    edges.append((nx, ny, offset))
  origin = polygon[0]
  a = polygon[1]
  if max(abs((a[0]-origin[0])*(y-origin[1]) - (a[1]-origin[1])*(x-origin[0]))
         for x, y in polygon[2:]) <= 1e-8:
    raise ValueError('degenerate polygon')
  return edges


def _margin(pose, edges, body):
  x, y, yaw = pose
  c, s = math.cos(yaw), math.sin(yaw)
  return min(nx*x + ny*y - offset
             + min(-body.rear * (nx*c + ny*s), body.front * (nx*c + ny*s))
             - body.half_width * abs(-nx*s + ny*c) - body.uncertainty
             for nx, ny, offset in edges)


def assess_turn(poses, corridor, receiving_lane, body, *, geometry_verified=False):
  """Check a linear pose interpolation; return unknown for unverified geometry.

  The body bounds are relative to the pose origin. Splitting long pose
  intervals tightens the result while preserving continuous coverage.
  """
  if not geometry_verified:
    return Clearance('geometry_unverified')
  try:
    if not (2 <= len(poses) <= 1000 and len(corridor) == len(poses) - 1
            and all(len(p) == 3 and all(map(math.isfinite, p)) for p in poses)
            and all(math.isfinite(v) and v > 0
                    for v in (body.front, body.rear, body.half_width))
            and math.isfinite(body.uncertainty) and body.uncertainty >= 0):
      return Clearance('invalid_inputs')
    cells = [_edges(polygon) for polygon in corridor]
    exit_edges = _edges(receiving_lane)
  except (ValueError, TypeError, AttributeError, OverflowError):
    return Clearance('invalid_inputs')

  exit_margin = _margin(poses[-1], exit_edges, body)
  if exit_margin < 0:
    return Clearance('receiving_lane_clearance_failed', exit_margin)

  radius = math.hypot(max(body.front, body.rear), body.half_width)
  minimum = exit_margin
  uncertain_interval = None
  for i, (a, b, edges) in enumerate(zip(poses, poses[1:], cells)):
    yaw_delta = math.remainder(b[2] - a[2], math.tau)
    distance = math.hypot(b[0]-a[0], b[1]-a[1])
    if abs(yaw_delta) >= math.pi / 2 or distance > 10:
      return Clearance('pose_interval_too_large', interval=i)
    subdivisions = max(1, math.ceil((distance + radius * abs(yaw_delta)) / .10))
    # A body point cannot move farther than this between a subdivision's
    # midpoint and either end. Each inward normal is unit length.
    movement = (distance + radius * abs(yaw_delta)) / (2 * subdivisions)
    endpoint_margin = min(_margin(a, edges, body), _margin(b, edges, body))
    if endpoint_margin < 0:
      return Clearance('footprint_crosses_boundary', endpoint_margin, i)
    for j in range(subdivisions):
      f = (j + .5) / subdivisions
      middle = (a[0] + f*(b[0]-a[0]), a[1] + f*(b[1]-a[1]), a[2] + f*yaw_delta)
      margin = _margin(middle, edges, body)
      if margin < 0:
        return Clearance('footprint_crosses_boundary', margin, i)
      lower_bound = margin - movement
      if lower_bound < minimum:
        minimum = lower_bound
        uncertain_interval = i
  if minimum < 0:
    return Clearance('swept_clearance_uncertain', minimum, uncertain_interval)
  return Clearance('clear', minimum)
