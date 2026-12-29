"""Route representation connecting address/OSRM routes to HMM + NOO planner."""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import List, Optional, Sequence, Tuple

try:
  from ..hmm_map_matcher import EARTH_RADIUS_M, RoadSegment
except ImportError:
  from hmm_map_matcher import EARTH_RADIUS_M, RoadSegment  # type: ignore[no-redef]


def _offset_latlon(lat0: float, lon0: float, east_m: float, north_m: float) -> Tuple[float, float]:
  lat = lat0 + math.degrees(north_m / EARTH_RADIUS_M)
  lon = lon0 + math.degrees(east_m / (EARTH_RADIUS_M * math.cos(math.radians(lat0))))
  return lat, lon


@dataclass(frozen=True)
class RouteStep:
  """One navigation maneuver along an active route."""
  maneuver_id: str
  maneuver_type: str       # depart | continue | off ramp | fork | turn | end of road | arrive
  modifier: str            # straight | left | slight left | right | slight right | ""
  progress_m: float        # route progress (m) where the maneuver begins (split / turn point)
  instruction: str = ""
  road_name: str = ""
  exit_label: str = ""
  lanes_total: Optional[int] = None
  branch_bearing_diff_deg: Optional[float] = None
  ramp_advisory_mps: Optional[float] = None


@dataclass
class ActiveRoute:
  """Ordered route steps plus the directed road graph for HMM map matching."""
  route_id: str
  destination_name: str
  total_length_m: float
  steps: List[RouteStep] = field(default_factory=list)
  segments: List[RoadSegment] = field(default_factory=list)

  def upcoming_step(self, route_progress_m: float, passed_ids: Sequence[str] = ()) -> Optional[RouteStep]:
    """Return the nearest non-passed maneuver ahead (allowing short -8 m pass window)."""
    passed = set(passed_ids)
    for step in self.steps:
      if step.maneuver_id in passed:
        continue
      if step.maneuver_type == "depart" and route_progress_m > step.progress_m + 5.0:
        continue
      if route_progress_m <= step.progress_m + 8.0:
        return step
    return None

  def remaining_distance_m(self, step: RouteStep, route_progress_m: float) -> float:
    return step.progress_m - route_progress_m


def build_route_from_osrm(
  route_id: str,
  destination_name: str,
  osrm_route: dict,
  segments: Sequence[RoadSegment] = (),
) -> ActiveRoute:
  """Convert a standard OSRM / phone_navigation route dict into an ActiveRoute."""
  total_dist = float(osrm_route.get("distance") or 0.0)
  legs = osrm_route.get("legs") or []
  steps: List[RouteStep] = []
  cum_m = 0.0
  idx = 0
  for leg in legs:
    for raw_step in leg.get("steps") or []:
      maneuver = raw_step.get("maneuver") or {}
      kind = str(maneuver.get("type") or "continue").lower()
      modifier = str(maneuver.get("modifier") or "").lower()
      name = str(raw_step.get("name") or "")
      ref = str(raw_step.get("ref") or "")
      step_dist = float(raw_step.get("distance") or 0.0)
      bearing_before = maneuver.get("bearing_before")
      bearing_after = maneuver.get("bearing_after")
      diff_deg: Optional[float] = None
      if isinstance(bearing_before, (int, float)) and isinstance(bearing_after, (int, float)):
        diff_deg = abs((float(bearing_after) - float(bearing_before) + 180.0) % 360.0 - 180.0)
      lanes_total: Optional[int] = None
      intersections = raw_step.get("intersections") or []
      if intersections and isinstance(intersections[0], dict):
        raw_lanes = intersections[0].get("lanes")
        if isinstance(raw_lanes, list) and 1 <= len(raw_lanes) <= 12:
          lanes_total = len(raw_lanes)
      instruction = str(maneuver.get("instruction") or f"{kind.title()} {modifier}".strip())
      steps.append(RouteStep(
        maneuver_id=str(idx),
        maneuver_type=kind,
        modifier=modifier,
        progress_m=cum_m,
        instruction=instruction,
        road_name=name,
        exit_label=ref,
        lanes_total=lanes_total,
        branch_bearing_diff_deg=diff_deg,
    ))
      cum_m += max(0.0, step_dist)
      idx += 1
  if total_dist <= 0.0:
    total_dist = cum_m
  return ActiveRoute(
    route_id=route_id,
    destination_name=destination_name,
    total_length_m=total_dist,
    steps=steps,
    segments=list(segments),
  )


def build_highway_exit_demo_route(
  *,
  lat0: float = 37.8150,
  lon0: float = -92.1410,
  highway_length_m: float = 1800.0,
  ramp_length_m: float = 300.0,
  connector_length_m: float = 220.0,
  lanes_total: int = 3,
) -> Tuple[ActiveRoute, dict]:
  """Build a realistic multi-lane highway -> right off-ramp -> city turn -> arrive route.

  Includes a disconnected parallel frontage road 12 m east of the highway so
  HMM map matching is genuinely stress-tested against lateral GNSS drift.
  """
  p = lambda e, n: _offset_latlon(lat0, lon0, e, n)
  ramp_angle_rad = math.radians(28.0)
  rx_end = ramp_length_m * math.sin(ramp_angle_rad)
  ry_end = highway_length_m + ramp_length_m * math.cos(ramp_angle_rad)
  # Connector runs northeast-to-north to a right city turn, then east to arrival.
  cx_end = rx_end
  cy_end = ry_end + connector_length_m
  ax_end = cx_end + 120.0
  ay_end = cy_end

  # Split highway into 200 m segments with shared node IDs.
  segments: List[RoadSegment] = []
  seg_len = 200.0
  n_hw = int(math.ceil(highway_length_m / seg_len))
  for i in range(n_hw):
    y0 = i * seg_len
    y1 = min(highway_length_m, (i + 1) * seg_len)
    segments.append(RoadSegment(
      seg_id=f"hw:{i}", way_id=100, from_node=10 + i, to_node=10 + i + 1,
      lat_a=p(0.0, y0)[0], lon_a=p(0.0, y0)[1],
      lat_b=p(0.0, y1)[0], lon_b=p(0.0, y1)[1],
      highway="motorway", oneway=True, on_route=True,
      route_progress_start_m=y0, route_progress_end_m=y1,
    ).with_derived())

  split_node = 10 + n_hw
  # Off-route mainline continuation past the exit split
  segments.append(RoadSegment(
    seg_id="hw:cont", way_id=100, from_node=split_node, to_node=split_node + 1,
    lat_a=p(0.0, highway_length_m)[0], lon_a=p(0.0, highway_length_m)[1],
    lat_b=p(0.0, highway_length_m + 350.0)[0], lon_b=p(0.0, highway_length_m + 350.0)[1],
    highway="motorway", oneway=True, on_route=False,
  ).with_derived())

  # Disconnected parallel frontage road 12 m east of mainline
  segments.append(RoadSegment(
    seg_id="front:0", way_id=900, from_node=900, to_node=901,
    lat_a=p(12.0, 0.0)[0], lon_a=p(12.0, 0.0)[1],
    lat_b=p(12.0, highway_length_m + 350.0)[0], lon_b=p(12.0, highway_length_m + 350.0)[1],
    highway="secondary", oneway=True, on_route=False,
  ).with_derived())

  # Right off-ramp starting at split_node
  p_exit = highway_length_m
  p_ramp_end = p_exit + ramp_length_m
  segments.append(RoadSegment(
    seg_id="ramp:0", way_id=200, from_node=split_node, to_node=201,
    lat_a=p(0.0, highway_length_m)[0], lon_a=p(0.0, highway_length_m)[1],
    lat_b=p(rx_end, ry_end)[0], lon_b=p(rx_end, ry_end)[1],
    highway="motorway_link", oneway=True, on_route=True,
    route_progress_start_m=p_exit, route_progress_end_m=p_ramp_end,
  ).with_derived())

  # Surface connector heading north toward city turn
  p_turn = p_ramp_end + connector_length_m
  segments.append(RoadSegment(
    seg_id="conn:0", way_id=300, from_node=201, to_node=301,
    lat_a=p(rx_end, ry_end)[0], lon_a=p(rx_end, ry_end)[1],
    lat_b=p(cx_end, cy_end)[0], lon_b=p(cx_end, cy_end)[1],
    highway="secondary", oneway=True, on_route=True,
    route_progress_start_m=p_ramp_end, route_progress_end_m=p_turn,
  ).with_derived())

  # Final eastbound street to arrival
  p_arrive = p_turn + 120.0
  segments.append(RoadSegment(
    seg_id="dest:0", way_id=400, from_node=301, to_node=401,
    lat_a=p(cx_end, cy_end)[0], lon_a=p(cx_end, cy_end)[1],
    lat_b=p(ax_end, ay_end)[0], lon_b=p(ax_end, ay_end)[1],
    highway="residential", oneway=False, on_route=True,
    route_progress_start_m=p_turn, route_progress_end_m=p_arrive,
  ).with_derived())

  steps = [
    RouteStep(
      maneuver_id="1", maneuver_type="off ramp", modifier="right",
      progress_m=p_exit, instruction="Take Exit 42 right onto MO-5",
      road_name="I-44 E", exit_label="Exit 42",
      lanes_total=lanes_total, branch_bearing_diff_deg=28.0, ramp_advisory_mps=15.65,
    ),
    RouteStep(
      maneuver_id="2", maneuver_type="turn", modifier="right",
      progress_m=p_turn, instruction="Turn right onto Main St",
      road_name="Main St", lanes_total=2, branch_bearing_diff_deg=90.0,
    ),
    RouteStep(
      maneuver_id="3", maneuver_type="arrive", modifier="",
      progress_m=p_arrive, instruction="Arrive at destination",
      road_name="Main St",
    ),
  ]

  route = ActiveRoute(
    route_id="demo-exit-42",
    destination_name="123 Main St",
    total_length_m=p_arrive,
    steps=steps,
    segments=segments,
  )
  meta = {
    "lat0": lat0, "lon0": lon0,
    "highway_length_m": highway_length_m,
    "ramp_length_m": ramp_length_m,
    "connector_length_m": connector_length_m,
    "ramp_angle_rad": ramp_angle_rad,
    "rx_end": rx_end, "ry_end": ry_end,
    "cx_end": cx_end, "cy_end": cy_end,
    "ax_end": ax_end, "ay_end": ay_end,
  }
  return route, meta
