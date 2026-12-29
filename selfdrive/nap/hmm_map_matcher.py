"""HMM (Viterbi) road-topology map matcher for Pre-AP Tesla Model S navigation.

Why this exists:
  Consumer GNSS (both comma GPS and Tesla MCU2 0x3D8/0x2F8) has ~1.5-5 m typical
  error and occasional 10-20 m multipath spikes (measured 2.57 m median, 20.45 m
  max separation on this car). Naive nearest-segment matching snaps onto
  parallel frontage roads or premature off-ramps whenever GPS drifts laterally.

What this does (road-level, NOT lane-level):
  Matches a stream of latency-aligned position fixes (ideally from
  selfdrive/nap/tesla_localization.py's unified_tesla_v3 output) onto a directed
  OSM/route road graph using log-space Viterbi decoding:
    - Emission cost: Gaussian cross-track distance scaled by the fix's error
      budget + wrapped heading mismatch (suppressed below 2 m/s when stopped).
    - Transition cost: rewards staying on the same way or following a shared
      topology node (preserving one-way / heading continuity); strongly
      penalizes jumping laterally onto disconnected parallel roads or jumping
      onto an off-ramp branch before traversing its split node.
    - Explicit ambiguity: computes posterior margin between the best state and
      the best competing state on a *different* way; flags ambiguous=True when
      the margin is too small so downstream exit gates stay announce-only.

Real lane-level position (which highway lane the car occupies) still requires
vision (lane lines, road edges, gore markings) -- never GNSS/map matching alone.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Sequence, Tuple

EARTH_RADIUS_M = 6371000.0
RAMP_CLASSES = frozenset(("motorway_link", "trunk_link", "primary_link", "secondary_link", "tertiary_link"))
HIGHWAY_CLASSES = frozenset(("motorway", "trunk"))
ARTERIAL_CLASSES = frozenset(("primary", "secondary", "tertiary"))
LOCAL_CLASSES = frozenset(("residential", "unclassified", "living_street", "service", "track"))


def finite(value) -> bool:
  return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def angle_diff_deg(a: float, b: float) -> float:
  return abs((a - b + 180.0) % 360.0 - 180.0)


def local_xy(lat: float, lon: float, lat0: float, lon0: float) -> Tuple[float, float]:
  cos_lat = math.cos(math.radians(lat0))
  x = math.radians(lon - lon0) * EARTH_RADIUS_M * cos_lat
  y = math.radians(lat - lat0) * EARTH_RADIUS_M
  return x, y


@dataclass(frozen=True)
class RoadSegment:
  """Directed road graph edge built from OSM ways or route polyline steps."""
  seg_id: str
  way_id: int
  from_node: int
  to_node: int
  lat_a: float
  lon_a: float
  lat_b: float
  lon_b: float
  highway: str = "unknown"
  oneway: bool = False
  on_route: bool = False
  route_progress_start_m: float = -1.0
  route_progress_end_m: float = -1.0
  length_m: float = 0.0
  bearing_deg: float = 0.0

  def with_derived(self) -> "RoadSegment":
    dx, dy = local_xy(self.lat_b, self.lon_b, self.lat_a, self.lon_a)
    length = math.hypot(dx, dy)
    bearing = (math.degrees(math.atan2(dx, dy)) + 360.0) % 360.0
    return RoadSegment(
      seg_id=self.seg_id,
      way_id=self.way_id,
      from_node=self.from_node,
      to_node=self.to_node,
      lat_a=self.lat_a,
      lon_a=self.lon_a,
      lat_b=self.lat_b,
      lon_b=self.lon_b,
      highway=self.highway,
      oneway=self.oneway,
      on_route=self.on_route,
      route_progress_start_m=self.route_progress_start_m,
      route_progress_end_m=self.route_progress_end_m,
      length_m=length,
      bearing_deg=bearing,
    )


def build_segments_from_osm(elements: Sequence[dict], route_way_ids: Optional[Sequence[int]] = None) -> List[RoadSegment]:
  """Convert Overpass / OfflineRoadStore elements into directed RoadSegments."""
  nodes: Dict[int, Tuple[float, float]] = {}
  route_set = set(route_way_ids or ())
  segments: List[RoadSegment] = []

  for el in elements:
    if el.get("type") == "node":
      nid = el.get("id")
      lat, lon = el.get("lat"), el.get("lon")
      if isinstance(nid, int) and finite(lat) and finite(lon):
        nodes[nid] = (float(lat), float(lon))

  for el in elements:
    if el.get("type") != "way":
      continue
    tags = el.get("tags") or {}
    hw = str(tags.get("highway") or "")
    if not hw:
      continue
    wid = int(el["id"])
    oneway_tag = str(tags.get("oneway") or "").lower()
    oneway = oneway_tag in ("yes", "1", "true") or hw in ("motorway", "motorway_link")
    refs = el.get("nodes") or []
    on_route = wid in route_set
    for idx in range(len(refs) - 1):
      na, nb = refs[idx], refs[idx + 1]
      if na not in nodes or nb not in nodes:
        continue
      lat_a, lon_a = nodes[na]
      lat_b, lon_b = nodes[nb]
      if oneway_tag == "-1":
        seg = RoadSegment(
          seg_id=f"{wid}:{idx}:rev", way_id=wid, from_node=nb, to_node=na,
          lat_a=lat_b, lon_a=lon_b, lat_b=lat_a, lon_b=lon_a,
          highway=hw, oneway=True, on_route=on_route,
        ).with_derived()
        if seg.length_m > 0.2:
          segments.append(seg)
        continue
      fwd = RoadSegment(
        seg_id=f"{wid}:{idx}:fwd", way_id=wid, from_node=na, to_node=nb,
        lat_a=lat_a, lon_a=lon_a, lat_b=lat_b, lon_b=lon_b,
        highway=hw, oneway=oneway, on_route=on_route,
      ).with_derived()
      if fwd.length_m > 0.2:
        segments.append(fwd)
      if not oneway:
        rev = RoadSegment(
          seg_id=f"{wid}:{idx}:rev", way_id=wid, from_node=nb, to_node=na,
          lat_a=lat_b, lon_a=lon_b, lat_b=lat_a, lon_b=lon_a,
          highway=hw, oneway=False, on_route=on_route,
        ).with_derived()
        if rev.length_m > 0.2:
          segments.append(rev)
  return segments


@dataclass(frozen=True)
class FixObservation:
  mono: float
  lat: float
  lon: float
  speed_mps: float
  bearing_deg: Optional[float]
  error_budget_m: float
  source: str = "unknown"


@dataclass(frozen=True)
class MatchResult:
  valid: bool
  reason: str
  seg_id: Optional[str] = None
  way_id: Optional[int] = None
  highway: Optional[str] = None
  on_route: bool = False
  cross_track_m: Optional[float] = None
  heading_error_deg: Optional[float] = None
  fraction_along: Optional[float] = None
  route_progress_m: Optional[float] = None
  confidence_margin: float = 0.0
  ambiguous: bool = True
  source: str = "unknown"
  is_ramp: bool = False


class HMMMapMatcher:
  """Lightweight online HMM road matcher with strict off-ramp & frontage guards.

  Designed for 1-20 Hz updates over nearby candidate edges. Uses a fixed
  per-way topology graph so disconnected parallel roads pay a steep transition
  penalty, and tracks log-posterior margin across competing ways.
  """

  SEARCH_RADIUS_M = 45.0
  HEADING_MIN_SPEED_MPS = 2.0
  MAX_EMISSION_DIST_M = 35.0
  SIGMA_HEADING_DEG = 22.0
  MIN_AMBIGUITY_MARGIN = 1.6  # log-likelihood gap (~5:1 odds) between best way and runner-up
  DISCONNECTED_JUMP_PENALTY = 14.0
  OFF_ROUTE_BIAS = 0.4  # mild prior favoring active route edges when geometry matches equally
  BACKWARD_PENALTY = 9.0
  SPEED_JUMP_SLACK_M = 12.0

  def __init__(self) -> None:
    self.segments: Dict[str, RoadSegment] = {}
    self.outgoing: Dict[int, List[str]] = {}
    self.state_logp: Dict[str, float] = {}
    self.last_fix: Optional[FixObservation] = None
    self.last_result: Optional[MatchResult] = None

  def set_graph(self, segments: Sequence[RoadSegment]) -> None:
    """Install road segments and precompute node adjacency for topology gating."""
    self.segments = {}
    self.outgoing = {}
    for raw in segments:
      seg = raw if raw.length_m > 0.0 else raw.with_derived()
      if seg.length_m <= 0.2:
        continue
      self.segments[seg.seg_id] = seg
      self.outgoing.setdefault(seg.from_node, []).append(seg.seg_id)
    # Retain state belief only for segments still present.
    self.state_logp = {sid: lp for sid, lp in self.state_logp.items() if sid in self.segments}

  def reset(self) -> None:
    self.state_logp.clear()
    self.last_fix = None
    self.last_result = None

  def _project(self, seg: RoadSegment, lat: float, lon: float) -> Tuple[float, float]:
    ax, ay = 0.0, 0.0
    bx, by = local_xy(seg.lat_b, seg.lon_b, seg.lat_a, seg.lon_a)
    px, py = local_xy(lat, lon, seg.lat_a, seg.lon_a)
    vv = bx * bx + by * by
    if vv <= 1e-8:
      return 0.0, math.hypot(px, py)
    t = max(0.0, min(1.0, (px * bx + py * by) / vv))
    return t, math.hypot(px - t * bx, py - t * by)

  def _connected_cost(self, prev_seg: RoadSegment, next_seg: RoadSegment, travel_m: float, heading: Optional[float], speed_mps: float = 0.0) -> float:
    """Log-cost of moving from prev_seg to next_seg over expected travel_m."""
    # Road-class speed compatibility penalty (interstate / 55 mph highway won't snap to side roads).
    class_pen = 0.0
    if next_seg.highway in LOCAL_CLASSES and next_seg.way_id != prev_seg.way_id:
      if speed_mps >= 24.0 and prev_seg.highway in HIGHWAY_CLASSES:
        class_pen = 18.0
      elif speed_mps >= 18.0 and prev_seg.highway in (HIGHWAY_CLASSES | ARTERIAL_CLASSES):
        class_pen = 10.0
    same_way_bonus = 0.0
    if prev_seg.way_id == next_seg.way_id:
      if speed_mps >= 26.0:
        same_way_bonus = 6.0
      elif speed_mps >= 18.0:
        same_way_bonus = 4.0
      elif speed_mps >= 8.0:
        same_way_bonus = 1.5
    if prev_seg.seg_id == next_seg.seg_id:
      return -same_way_bonus
    # Same way, forward continuation
    if prev_seg.to_node == next_seg.from_node:
      # Penalize sharp turns that disagree with measured heading if moving
      turn_angle = angle_diff_deg(prev_seg.bearing_deg, next_seg.bearing_deg)
      cost = 0.2 + 0.015 * max(0.0, turn_angle - 25.0) - same_way_bonus
      if heading is not None and turn_angle > 25.0:
        # Moving past a ramp split while still pointing straight mainline
        # should NOT jump onto the diverging ramp.
        h_err = angle_diff_deg(next_seg.bearing_deg, heading)
        if h_err > 20.0:
          cost += 4.5
      return cost + class_pen
    # 2-hop topology search (short connector / split node traversed between fixes)
    mid_ids = self.outgoing.get(prev_seg.to_node, ())
    for mid_id in mid_ids:
      mid = self.segments.get(mid_id)
      if mid is None:
        continue
      if mid.to_node == next_seg.from_node and mid.length_m <= max(25.0, travel_m + 15.0):
        return 1.0
    # Reversing directly to the previous node
    if prev_seg.from_node == next_seg.to_node:
      return self.BACKWARD_PENALTY
    # Disconnected lateral jump (e.g., motorway -> frontage road or premature ramp)
    return self.DISCONNECTED_JUMP_PENALTY + class_pen

  def _emission_logp(self, seg: RoadSegment, fix: FixObservation) -> Optional[Tuple[float, float, float, Optional[float]]]:
    frac, dist = self._project(seg, fix.lat, fix.lon)
    if dist > self.MAX_EMISSION_DIST_M:
      return None
    sigma_pos = max(3.5, min(20.0, fix.error_budget_m))
    pos_cost = 0.5 * (dist / sigma_pos) ** 2

    heading_err: Optional[float] = None
    heading_cost = 0.0
    if fix.speed_mps >= self.HEADING_MIN_SPEED_MPS and fix.bearing_deg is not None:
      heading_err = angle_diff_deg(seg.bearing_deg, fix.bearing_deg)
      heading_cost = 0.5 * (heading_err / self.SIGMA_HEADING_DEG) ** 2
      # Hard guard against opposite-direction carriageway snapping
      if heading_err > 95.0:
        heading_cost += 12.0

    route_bonus = self.OFF_ROUTE_BIAS if seg.on_route else 0.0
    speed_class_pen = 6.0 if (fix.speed_mps >= 26.0 and seg.highway in LOCAL_CLASSES) else 0.0
    logp = -(pos_cost + heading_cost + speed_class_pen) + route_bonus
    return logp, frac, dist, heading_err

  def update(self, fix: FixObservation) -> MatchResult:
    if not self.segments:
      return MatchResult(valid=False, reason="empty_road_graph", source=fix.source)
    if not (finite(fix.mono) and finite(fix.lat) and finite(fix.lon)
            and finite(fix.speed_mps) and finite(fix.error_budget_m)
            and -85.0 <= fix.lat <= 85.0 and -180.0 <= fix.lon <= 180.0
            and 0.0 <= fix.speed_mps <= 50.0 and 0.0 < fix.error_budget_m <= 30.0):
      return MatchResult(valid=False, reason="invalid_fix", source=fix.source)

    # Stopped GPS wander guard: hold prior matched segment instead of hopping.
    dt = None
    travel_m = 0.0
    if self.last_fix is not None:
      dt = fix.mono - self.last_fix.mono
      if dt < 0.0:
        self.reset()
        return MatchResult(valid=False, reason="clock_reset", source=fix.source)
      if dt > 3.5:
        self.state_logp.clear()
      else:
        dx, dy = local_xy(fix.lat, fix.lon, self.last_fix.lat, self.last_fix.lon)
        move_m = math.hypot(dx, dy)
        travel_m = 0.5 * (self.last_fix.speed_mps + fix.speed_mps) * dt
        # Reject absurd instantaneous multipath jumps relative to motion + budget
        if dt <= 2.0 and move_m > max(22.0, travel_m + 2.5 * fix.error_budget_m + self.SPEED_JUMP_SLACK_M):
          self.last_result = MatchResult(
            valid=False,
            reason="gps_jump_rejected",
            source=fix.source,
            ambiguous=True,
          )
          return self.last_result
        # Hold locked position while truly stationary
        if (fix.speed_mps < 0.5 and self.last_fix.speed_mps < 0.5
            and self.last_result is not None and self.last_result.valid):
          self.last_fix = fix
          return self.last_result

    # Score nearby candidate segments
    candidates: Dict[str, Tuple[float, float, float, Optional[float]]] = {}
    for seg_id, seg in self.segments.items():
      scored = self._emission_logp(seg, fix)
      if scored is not None:
        candidates[seg_id] = scored

    if not candidates:
      self.state_logp.clear()
      self.last_fix = fix
      self.last_result = MatchResult(valid=False, reason="off_road_no_candidate", source=fix.source)
      return self.last_result

    heading = fix.bearing_deg if fix.speed_mps >= self.HEADING_MIN_SPEED_MPS else None

    new_logp: Dict[str, float] = {}
    if not self.state_logp:
      for sid, (em_lp, _, _, _) in candidates.items():
        new_logp[sid] = em_lp
    else:
      for next_id, (em_lp, _, _, _) in candidates.items():
        next_seg = self.segments[next_id]
        best_prev = -math.inf
        for prev_id, prev_lp in self.state_logp.items():
          prev_seg = self.segments[prev_id]
          trans_cost = self._connected_cost(prev_seg, next_seg, travel_m, heading, speed_mps=fix.speed_mps)
          score = prev_lp - trans_cost
          if score > best_prev:
            best_prev = score
        new_logp[next_id] = best_prev + em_lp

    # Normalize log-probabilities to prevent drift and bound state memory
    max_lp = max(new_logp.values())
    norm_logp = {sid: lp - max_lp for sid, lp in new_logp.items()}
    # Prune negligible hypotheses (< e^-20)
    self.state_logp = {sid: lp for sid, lp in norm_logp.items() if lp >= -20.0}

    ranked = sorted(self.state_logp.items(), key=lambda item: item[1], reverse=True)
    best_id, best_lp = ranked[0]
    best_seg = self.segments[best_id]
    _, best_frac, best_dist, best_herr = candidates[best_id]

    # Margin vs best competing *different* way (so adjacent segments of the same
    # road never look like ambiguity).
    runner_up_lp = -20.0
    for sid, lp in ranked[1:]:
      if self.segments[sid].way_id != best_seg.way_id:
        runner_up_lp = lp
        break
    margin = best_lp - runner_up_lp
    ambiguous = margin < self.MIN_AMBIGUITY_MARGIN

    route_prog = None
    if best_seg.on_route and best_seg.route_progress_start_m >= 0.0 and best_seg.route_progress_end_m >= 0.0:
      route_prog = best_seg.route_progress_start_m + best_frac * (
        best_seg.route_progress_end_m - best_seg.route_progress_start_m
      )

    self.last_fix = fix
    self.last_result = MatchResult(
      valid=True,
      reason="matched_ambiguous" if ambiguous else "matched",
      seg_id=best_id,
      way_id=best_seg.way_id,
      highway=best_seg.highway,
      on_route=best_seg.on_route,
      cross_track_m=round(best_dist, 2),
      heading_error_deg=round(best_herr, 2) if best_herr is not None else None,
      fraction_along=round(best_frac, 4),
      route_progress_m=round(route_prog, 2) if route_prog is not None else None,
      confidence_margin=round(margin, 2),
      ambiguous=ambiguous,
      source=fix.source,
      is_ramp=best_seg.highway in RAMP_CLASSES,
    )
    return self.last_result
