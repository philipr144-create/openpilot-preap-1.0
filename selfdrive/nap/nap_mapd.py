#!/usr/bin/env python3

import json
import math
import os
import time
from dataclasses import dataclass

import requests
import cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.curve_comfort import read_curve_comfort, road_curve_speed
from openpilot.selfdrive.nap.offline_roads import OfflineRoadStore
try:
    from openpilot.selfdrive.nap.tesla_localization import select_fix as select_position_fix
except Exception:
    def select_position_fix(now, comma_fix):
        return comma_fix, {'reason': 'optional_tesla_selector_unavailable', 'selected_source': (comma_fix or {}).get('source')}



SNAPSHOT = "/dev/shm/nap_map_context.json"
CACHE = "/data/nap_osm_cache.json"

OVERPASS = "https://overpass-api.de/api/interpreter"

EARTH_RADIUS_M = 6371000.0

QUERY_RADIUS_M = 1100
REFETCH_DISTANCE_M = 400
CACHE_MAX_AGE = 6 * 3600

LOOKAHEAD_M = 450.0

# Map matching
MATCH_MAX_DISTANCE_M = 35.0
CONTROL_MATCH_MAX_DISTANCE_M = 20.0
CONTROL_HEADING_MAX_DEG = 35.0

# Geometry processing
RESAMPLE_M = 5.0
# Road-speed curvature should represent the sustained road arc rather
# than individual OSM polyline vertices.  With 5 m resampling this
# measures approximately 25 m on each side of the sample.
CURVATURE_HALF_WINDOW_M = 25.0
CURVE_START_K = 0.0025
CURVE_KEEP_K = 0.0018
MIN_CURVE_LENGTH_M = 20.0
MERGE_GAP_M = 15.0

PUBLISH_HZ = 2.0


@dataclass
class Node:
  id: int
  lat: float
  lon: float
  tags: dict


@dataclass
class Way:
  id: int
  nodes: list
  tags: dict


def clamp(v, lo, hi):
  return max(lo, min(hi, v))


def angle_diff_deg(a, b):
  return (a - b + 180.0) % 360.0 - 180.0


def haversine_m(lat1, lon1, lat2, lon2):
  p1 = math.radians(lat1)
  p2 = math.radians(lat2)
  dp = math.radians(lat2 - lat1)
  dl = math.radians(lon2 - lon1)

  a = (
    math.sin(dp / 2.0) ** 2
    + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
  )

  return 2.0 * EARTH_RADIUS_M * math.asin(math.sqrt(a))


def local_xy(lat, lon, lat0, lon0):
  lat0r = math.radians(lat0)
  x = math.radians(lon - lon0) * EARTH_RADIUS_M * math.cos(lat0r)
  y = math.radians(lat - lat0) * EARTH_RADIUS_M
  return x, y


def bearing_deg_xy(x1, y1, x2, y2):
  return (
    math.degrees(math.atan2(x2 - x1, y2 - y1)) + 360.0
  ) % 360.0


def point_segment_projection(px, py, ax, ay, bx, by):
  vx = bx - ax
  vy = by - ay
  vv = vx * vx + vy * vy

  if vv < 1e-9:
    return ax, ay, 0.0, math.hypot(px - ax, py - ay)

  t = ((px - ax) * vx + (py - ay) * vy) / vv
  t = clamp(t, 0.0, 1.0)

  qx = ax + t * vx
  qy = ay + t * vy

  return qx, qy, t, math.hypot(px - qx, py - qy)


def parse_speed_mps(raw):
  if not raw:
    return None

  s = str(raw).strip().lower()

  if s in ("none", "signals", "variable", "walk", "national"):
    return None

  if ";" in s:
    s = s.split(";", 1)[0].strip()

  try:
    if "mph" in s:
      return float(s.replace("mph", "").strip()) * 0.44704

    return float(s.split()[0]) / 3.6

  except Exception:
    return None


def road_name(tags):
  return (
    tags.get("name")
    or tags.get("ref")
    or tags.get("highway")
    or "unnamed"
  )


def way_allowed(tags):
  highway = tags.get("highway")

  if not highway:
    return False

  excluded = {
    "footway",
    "path",
    "cycleway",
    "steps",
    "pedestrian",
    "bridleway",
    "corridor",
    "construction",
    "proposed",
    "service",
  }

  if highway in excluded:
    return False

  if tags.get("access") in ("private", "no"):
    return False

  return True


def query_osm(lat, lon):
  query = f"""
[out:json][timeout:15];
(
  way(around:{QUERY_RADIUS_M},{lat},{lon})["highway"];
  node(around:{QUERY_RADIUS_M},{lat},{lon})["highway"="stop"];
  node(around:{QUERY_RADIUS_M},{lat},{lon})["highway"="traffic_signals"];
  node(around:{QUERY_RADIUS_M},{lat},{lon})["highway"="give_way"];
);
out body;
>;
out skel qt;
"""

  r = requests.post(
    OVERPASS,
    data={"data": query},
    headers={"User-Agent": "NAP-MapDrivingAssist/0.2"},
    timeout=20,
  )

  r.raise_for_status()
  return r.json()


def decode_osm(data):
  nodes = {}
  way_defs = []

  for e in data.get("elements", []):
    if e.get("type") == "node":
      try:
        nodes[int(e["id"])] = Node(
          id=int(e["id"]),
          lat=float(e["lat"]),
          lon=float(e["lon"]),
          tags=e.get("tags", {}) or {},
        )
      except Exception:
        pass

    elif e.get("type") == "way":
      way_defs.append(e)

  ways = []

  for e in way_defs:
    tags = e.get("tags", {}) or {}

    if not way_allowed(tags):
      continue

    ns = []

    for node_id in e.get("nodes", []):
      n = nodes.get(int(node_id))
      if n is not None:
        ns.append(n)

    if len(ns) >= 2:
      ways.append(
        Way(
          id=int(e["id"]),
          nodes=ns,
          tags=tags,
        )
      )

  return nodes, ways


def load_cache():
  try:
    with open(CACHE) as f:
      c = json.load(f)

    if time.time() - float(c.get("wall_time", 0)) > CACHE_MAX_AGE:
      return None

    return c

  except Exception:
    return None


def save_cache(lat, lon, data):
  tmp = CACHE + ".tmp"

  payload = {
    "wall_time": time.time(),
    "lat": lat,
    "lon": lon,
    "data": data,
  }

  with open(tmp, "w") as f:
    json.dump(payload, f)

  os.replace(tmp, CACHE)


def atomic_json(path, payload):
  tmp = path + ".tmp"

  with open(tmp, "w") as f:
    json.dump(payload, f, separators=(",", ":"))

  os.replace(tmp, path)


def heading_weight(speed):
  # GPS bearing is poor while stopped/creeping.
  if speed <= 1.5:
    return 0.0

  if speed >= 8.0:
    return 32.0

  return 32.0 * (speed - 1.5) / (8.0 - 1.5)


HIGHWAY_ROAD_CLASSES = frozenset(("motorway", "trunk", "motorway_link", "trunk_link"))
ARTERIAL_ROAD_CLASSES = frozenset(("primary", "secondary", "tertiary", "primary_link", "secondary_link", "tertiary_link"))
LOCAL_ROAD_CLASSES = frozenset(("residential", "unclassified", "living_street", "service", "track"))
RAMP_ROAD_CLASSES = frozenset(("motorway_link", "trunk_link", "primary_link", "secondary_link", "tertiary_link"))


def match_way(lat, lon, bearing, speed, ways, prev_way_id=None, prev_highway=None):
  best = None
  h_weight = heading_weight(speed)

  for way in ways:
    xy = [
      local_xy(n.lat, n.lon, lat, lon)
      for n in way.nodes
    ]

    for i in range(len(xy) - 1):
      ax, ay = xy[i]
      bx, by = xy[i + 1]

      _, _, t, distance = point_segment_projection(
        0.0, 0.0, ax, ay, bx, by
      )

      seg_bearing = bearing_deg_xy(ax, ay, bx, by)

      forward_error = abs(
        angle_diff_deg(seg_bearing, bearing)
      )

      reverse_error = abs(
        angle_diff_deg(
          (seg_bearing + 180.0) % 360.0,
          bearing,
        )
      )

      if reverse_error < forward_error:
        direction = -1
        heading_error = reverse_error
      else:
        direction = 1
        heading_error = forward_error

      heading_penalty = (
        h_weight * min(heading_error, 90.0) / 90.0
      )

      hw = str((way.tags or {}).get("highway") or "")
      continuity_adj = 0.0
      if prev_way_id is not None and way.id == prev_way_id and heading_error <= 40.0:
        # Strong hysteresis so a 70 mph interstate / 55 mph highway stays fused to its road.
        if speed >= 26.0:
          continuity_adj -= 18.0
        elif speed >= 18.0:
          continuity_adj -= 12.0
        elif speed >= 8.0:
          continuity_adj -= 4.0
      elif prev_highway and hw not in RAMP_ROAD_CLASSES:
        if speed >= 24.0 and prev_highway in ("motorway", "trunk") and hw in LOCAL_ROAD_CLASSES:
          continuity_adj += 28.0
        elif speed >= 18.0 and prev_highway in ("motorway", "trunk", "primary", "secondary", "tertiary") and hw in LOCAL_ROAD_CLASSES:
          continuity_adj += 18.0
      elif speed >= 26.0 and hw in LOCAL_ROAD_CLASSES and prev_way_id is None:
        continuity_adj += 10.0

      score = distance + heading_penalty + continuity_adj

      candidate = {
        "way": way,
        "segment": i,
        "t": t,
        "direction": direction,
        "distance": distance,
        "heading_error": heading_error,
        "score": score,
      }

      if best is None or score < best["score"]:
        best = candidate

  if best is None:
    return None

  max_dist = MATCH_MAX_DISTANCE_M
  if prev_way_id is not None and best["way"].id == prev_way_id and speed >= 18.0 and best["heading_error"] <= 35.0:
    max_dist = max(MATCH_MAX_DISTANCE_M, 42.0)
  if best["distance"] > max_dist:
    return None

  return best


def node_way_index(ways):
  idx = {}

  for way in ways:
    for n in way.nodes:
      idx.setdefault(n.id, []).append(way)

  return idx


def way_exit_heading(way, node_id, leaving_from_node):
  if len(way.nodes) < 2:
    return None

  if way.nodes[0].id == node_id:
    a = way.nodes[0]
    b = way.nodes[1]

  elif way.nodes[-1].id == node_id:
    a = way.nodes[-1]
    b = way.nodes[-2]

  else:
    return None

  x1, y1 = local_xy(
    a.lat, a.lon, leaving_from_node.lat, leaving_from_node.lon
  )
  x2, y2 = local_xy(
    b.lat, b.lon, leaving_from_node.lat, leaving_from_node.lon
  )

  return bearing_deg_xy(x1, y1, x2, y2)



def nav_route_points(nav_route):
  points = []

  try:
    coords = nav_route.coordinates

    for i, c in enumerate(coords):
      if i >= 600:
        break

      lat = float(c.latitude)
      lon = float(c.longitude)

      if (
        math.isfinite(lat)
        and math.isfinite(lon)
        and abs(lat) <= 90.0
        and abs(lon) <= 180.0
        and not (lat == 0.0 and lon == 0.0)
      ):
        points.append((lat, lon))

  except Exception:
    return []

  return points


def route_heading_at(lat, lon, route_points):
  if len(route_points) < 2:
    return None, None

  best = None

  for i in range(len(route_points) - 1):
    a = route_points[i]
    b = route_points[i + 1]

    ax, ay = local_xy(
      a[0], a[1], lat, lon
    )

    bx, by = local_xy(
      b[0], b[1], lat, lon
    )

    _, _, _, distance = point_segment_projection(
      0.0, 0.0,
      ax, ay,
      bx, by,
    )

    heading = bearing_deg_xy(
      ax, ay,
      bx, by,
    )

    candidate = (
      distance,
      heading,
    )

    if best is None or distance < best[0]:
      best = candidate

  if best is None:
    return None, None

  distance, heading = best

  # A route far away from the current intersection is not
  # trustworthy enough to resolve the road branch.
  if distance > 60.0:
    return None, distance

  return heading, distance


def continuation_score(current_way, candidate, incoming_heading, node):
  heading = way_exit_heading(candidate, node.id, node)

  if heading is None:
    return None

  turn = abs(angle_diff_deg(heading, incoming_heading))

  # Don't choose a near-U-turn continuation.
  if turn > 100.0:
    return None

  score = turn

  cur_name = current_way.tags.get("name")
  new_name = candidate.tags.get("name")

  cur_ref = current_way.tags.get("ref")
  new_ref = candidate.tags.get("ref")

  cur_class = current_way.tags.get("highway")
  new_class = candidate.tags.get("highway")

  if cur_name and new_name and cur_name == new_name:
    score -= 35.0

  if cur_ref and new_ref and cur_ref == new_ref:
    score -= 45.0

  if cur_class == new_class:
    score -= 8.0

  return score


def initial_points(match):
  way = match["way"]
  i = match["segment"]
  t = match["t"]
  direction = match["direction"]

  a = way.nodes[i]
  b = way.nodes[i + 1]

  lat = a.lat + (b.lat - a.lat) * t
  lon = a.lon + (b.lon - a.lon) * t

  pts = [(lat, lon, None, way.id)]

  if direction > 0:
    for n in way.nodes[i + 1:]:
      pts.append((n.lat, n.lon, n, way.id))
  else:
    for n in reversed(way.nodes[:i + 1]):
      pts.append((n.lat, n.lon, n, way.id))

  return pts


def path_distance(points):
  total = 0.0

  for i in range(1, len(points)):
    total += haversine_m(
      points[i - 1][0],
      points[i - 1][1],
      points[i][0],
      points[i][1],
    )

  return total



def extend_path(match, ways, route_points=None):
  points = initial_points(match)

  idx = node_way_index(ways)

  used = {match["way"].id}
  current_way = match["way"]

  path_ambiguous = False
  route_guided = False

  route_points = route_points or []

  while path_distance(points) < LOOKAHEAD_M:
    if len(points) < 2:
      break

    end = points[-1]
    prev = points[-2]

    end_node = end[2]

    if end_node is None:
      break

    x1, y1 = local_xy(
      prev[0], prev[1],
      end[0], end[1],
    )

    incoming_heading = bearing_deg_xy(
      x1, y1,
      0.0, 0.0,
    )

    nav_heading, nav_distance = route_heading_at(
      end[0],
      end[1],
      route_points,
    )

    candidates = []

    for candidate in idx.get(end_node.id, []):
      if candidate.id in used:
        continue

      base_score = continuation_score(
        current_way,
        candidate,
        incoming_heading,
        end_node,
      )

      if base_score is None:
        continue

      candidate_heading = way_exit_heading(
        candidate,
        end_node.id,
        end_node,
      )

      if candidate_heading is None:
        continue

      route_error = None
      score = base_score

      if nav_heading is not None:
        route_error = abs(
          angle_diff_deg(
            candidate_heading,
            nav_heading,
          )
        )

        # Route geometry is an additional hint, not the only
        # factor. Same-road continuity still matters.
        score += 0.85 * route_error

        if route_error <= 20.0:
          score -= 22.0

      candidates.append({
        "score": score,
        "base_score": base_score,
        "route_error": route_error,
        "way": candidate,
      })

    if not candidates:
      break

    candidates.sort(
      key=lambda c: c["score"]
    )

    best = candidates[0]

    # If two roads look nearly equally plausible, do not invent
    # a future road path unless navigation clearly resolves it.
    if len(candidates) >= 2:
      separation = (
        candidates[1]["score"]
        - candidates[0]["score"]
      )

      route_resolves = (
        best["route_error"] is not None
        and best["route_error"] <= 25.0
        and (
          candidates[1]["route_error"] is None
          or candidates[1]["route_error"]
             - best["route_error"] >= 15.0
        )
      )

      if separation < 18.0 and not route_resolves:
        path_ambiguous = True
        break

      if route_resolves:
        route_guided = True

    # Even a single continuation should not require what amounts
    # to a U-turn or an implausible side-road jump.
    if best["base_score"] > 75.0:
      path_ambiguous = True
      break

    next_way = best["way"]

    used.add(next_way.id)

    if next_way.nodes[0].id == end_node.id:
      seq = next_way.nodes[1:]

    elif next_way.nodes[-1].id == end_node.id:
      seq = list(
        reversed(
          next_way.nodes[:-1]
        )
      )

    else:
      break

    for n in seq:
      points.append(
        (
          n.lat,
          n.lon,
          n,
          next_way.id,
        )
      )

      if path_distance(points) >= LOOKAHEAD_M:
        break

    current_way = next_way

  return (
    points,
    used,
    path_ambiguous,
    route_guided,
  )

def raw_geometry(lat0, lon0, points):
  out = []
  cumulative = 0.0
  prev = None

  for lat, lon, node, way_id in points:
    x, y = local_xy(lat, lon, lat0, lon0)

    if prev is not None:
      cumulative += math.hypot(
        x - prev[0],
        y - prev[1],
      )

    if prev is not None and cumulative > LOOKAHEAD_M:
      # The last OSM edge can extend far beyond the requested corridor.
      # Interpolate its boundary; never relocate the distant node's signs or
      # publish its endpoint as if it were the supported control horizon.
      start_distance = out[-1]["distance"]
      fraction = (LOOKAHEAD_M - start_distance) / (cumulative - start_distance)
      x = prev[0] + fraction * (x - prev[0])
      y = prev[1] + fraction * (y - prev[1])
      cumulative = LOOKAHEAD_M
      node = None

    out.append({
      "x": x,
      "y": y,
      "lat": lat,
      "lon": lon,
      "distance": cumulative,
      "node": node,
      "way_id": way_id,
    })

    prev = (x, y)

    if cumulative >= LOOKAHEAD_M:
      break

  return out


def resample_geometry(geom):
  if len(geom) < 2:
    return []

  total = geom[-1]["distance"]

  if total < RESAMPLE_M:
    return []

  samples = []

  d = 0.0
  seg = 0

  while d <= total and d <= LOOKAHEAD_M:
    while (
      seg + 1 < len(geom)
      and geom[seg + 1]["distance"] < d
    ):
      seg += 1

    if seg + 1 >= len(geom):
      break

    a = geom[seg]
    b = geom[seg + 1]

    span = b["distance"] - a["distance"]

    if span <= 1e-6:
      d += RESAMPLE_M
      continue

    t = clamp(
      (d - a["distance"]) / span,
      0.0,
      1.0,
    )

    samples.append({
      "distance": d,
      "x": a["x"] + (b["x"] - a["x"]) * t,
      "y": a["y"] + (b["y"] - a["y"]) * t,
    })

    d += RESAMPLE_M

  return samples


def signed_curvature(p0, p1, p2):
  ax = p1["x"] - p0["x"]
  ay = p1["y"] - p0["y"]

  bx = p2["x"] - p1["x"]
  by = p2["y"] - p1["y"]

  a = math.hypot(ax, ay)
  b = math.hypot(bx, by)

  cx = p2["x"] - p0["x"]
  cy = p2["y"] - p0["y"]

  c = math.hypot(cx, cy)

  if min(a, b, c) < 1.0:
    return 0.0

  cross = ax * by - ay * bx

  return 2.0 * cross / (a * b * c)


def curvature_samples(samples):
  """Heading change per travelled meter, with coarse-map vertex rejection.

  A polygon vertex is not a tiny circular road arc. Spread small heading
  changes over 120 m; retain the shorter 50 m scale for substantial turns.
  Long constant-radius bends are invariant to either measurement scale.
  """
  if len(samples) < 13:
    return []
  headings = []
  for a,b in zip(samples,samples[1:]):
    theta = math.atan2(b['y']-a['y'],b['x']-a['x'])
    if headings:
      theta = headings[-1] + (theta-headings[-1]+math.pi)%(2.*math.pi)-math.pi
    headings.append(theta)
  out = []
  # Smoothed derivatives of the unwrapped heading profile. At the edge,
  # use the available centered span rather than manufacturing a straight.
  for i in range(5,len(samples)-5):
    def measure(half):
      lo,hi = max(0,i-half),min(len(headings)-1,i+half-1)
      distance = (hi-lo)*RESAMPLE_M
      if distance <= 0.:return 0.,0.
      turn = headings[hi]-headings[lo]
      return turn/distance,abs(turn)
    narrow,turn = measure(5)
    broad,_ = measure(12)
    weight = max(0.,min(1.,(turn-math.radians(12.))/math.radians(12.)))
    k = broad*(1.-weight)+narrow*weight
    out.append(dict(distance=samples[i]['distance'],curvature=k))
  return out


def merge_curves(curves):
  segments = []
  active = None

  for sample in curves:
    k = sample["curvature"]
    ak = abs(k)

    if active is None:
      if ak < CURVE_START_K:
        continue

      active = {
        "start": sample["distance"],
        "end": sample["distance"],
        "direction": 1 if k > 0 else -1,
        "samples": [sample],
      }

      continue

    same_direction = (
      (k > 0 and active["direction"] > 0)
      or
      (k < 0 and active["direction"] < 0)
    )

    gap = sample["distance"] - active["end"]

    if (
      same_direction
      and ak >= CURVE_KEEP_K
      and gap <= MERGE_GAP_M
    ):
      active["end"] = sample["distance"]
      active["samples"].append(sample)
      continue

    length = active["end"] - active["start"]

    if length >= MIN_CURVE_LENGTH_M:
      segments.append(active)

    active = None

    if ak >= CURVE_START_K:
      active = {
        "start": sample["distance"],
        "end": sample["distance"],
        "direction": 1 if k > 0 else -1,
        "samples": [sample],
      }

  if active is not None:
    length = active["end"] - active["start"]

    if length >= MIN_CURVE_LENGTH_M:
      segments.append(active)

  return segments


def curve_events(samples, comfort=None):
  comfort = read_curve_comfort() if comfort is None else comfort
  raw = curvature_samples(samples)
  merged = merge_curves(raw)

  events = []

  for seg in merged:
    vals = [
      abs(s["curvature"])
      for s in seg["samples"]
    ]

    if not vals:
      continue

    vals_sorted = sorted(vals)

    # Use a strong percentile instead of one maximum point.
    # Robust sustained-road curvature.
    #
    # The old controller used p75 directly.  On sparse OSM geometry
    # that can let a relatively short polygonal/tight section dictate
    # the speed of an entire bend.  The wider curvature window above
    # already smooths individual vertices; p65 then represents the
    # sustained upper half of the bend without simply using its peak.
    #
    # p50/p75 are retained in the published event for diagnostics.
    def percentile(frac):
      idx = int(
        clamp(
          round(frac * (len(vals_sorted) - 1)),
          0,
          len(vals_sorted) - 1,
        )
      )
      return vals_sorted[idx]

    k_p50 = percentile(0.50)
    k = percentile(0.65)
    k_p75 = percentile(0.75)

    if k <= 1e-6:
      continue

    target = road_curve_speed(k, comfort)
    if target is None:
      continue

    apex_sample = max(
      seg["samples"],
      key=lambda s: abs(s["curvature"]),
    )

    events.append({
      "start_distance_m": round(seg["start"], 1),
      "apex_distance_m": round(
        apex_sample["distance"], 1
      ),
      "end_distance_m": round(seg["end"], 1),
      "length_m": round(
        seg["end"] - seg["start"], 1
      ),
      "direction": (
        "left"
        if seg["direction"] > 0
        else "right"
      ),
      "curvature": round(k, 6),
      "radius_m": round(1.0 / k, 1),
      "curvature_p50": round(k_p50, 6),
      "curvature_p65": round(k, 6),
      "curvature_p75": round(k_p75, 6),
      "radius_p50_m": (
        round(1.0 / k_p50, 1)
        if k_p50 > 1e-6
        else None
      ),
      "radius_p75_m": (
        round(1.0 / k_p75, 1)
        if k_p75 > 1e-6
        else None
      ),
      "target_speed_mps": round(target, 2),
      "target_speed_mph": round(
        target * 2.236936, 1
      ),
      "sample_count": len(seg["samples"]),
      "comfort_profile": comfort.name,
    })

  return events



def build_control_curves(events):
  candidates = []

  for e in events:
    start = e.get("start_distance_m")
    end = e.get("end_distance_m")
    target = e.get("target_speed_mps")

    if (
      not isinstance(start, (int, float))
      or not isinstance(end, (int, float))
      or not isinstance(target, (int, float))
      or not math.isfinite(start)
      or not math.isfinite(end)
      or not math.isfinite(target)
    ):
      continue

    # Keep the curve authoritative until its physical exit passes the car.
    #
    # start <= 0 < end means we are currently inside the curve.  In that
    # state the approach distance below becomes zero and the published cap
    # is exactly the independently calculated curve target.
    if end <= 0.0 or end <= start:
      continue

    # Geometry indicating > ~69 mph does not need to influence
    # the first version of country/city curve control.
    if target > 31.0:
      continue

    # Protect against isolated map geometry claiming walking-speed
    # road curvature.
    target = max(
      target,
      6.7,
    )

    distance = max(
      0.0,
      start - 12.0,
    )

    approach_cap = math.sqrt(
      target * target
      + 2.0 * 1.2 * distance
    )

    c = dict(e)

    c["target_speed_mps"] = round(
      target, 2
    )

    c["target_speed_mph"] = round(
      target * 2.236936,
      1,
    )

    c["approach_cap_mps"] = round(
      approach_cap, 2
    )

    c["approach_cap_mph"] = round(
      approach_cap * 2.236936,
      1,
    )

    candidates.append(c)

  candidates.sort(
    key=lambda e: e["start_distance_m"]
  )

  return candidates


def node_events(geom):
  events = []

  seen = set()

  for p in geom:
    n = p["node"]

    if n is None or n.id in seen:
      continue

    highway = n.tags.get("highway")

    event_type = None

    if highway == "stop":
      event_type = "stop_sign"

    elif highway == "traffic_signals":
      event_type = "traffic_signal"

    elif highway == "give_way":
      event_type = "give_way"

    if event_type is not None:
      seen.add(n.id)

      events.append({
        "type": event_type,
        "distance_m": round(
          p["distance"], 1
        ),
        "node_id": n.id,
      })

  return events

DEFAULT_HIGHWAY_SPEEDS_MPS = {
  "motorway": 70.0 * 0.44704,
  "motorway_link": 45.0 * 0.44704,
  "trunk": 65.0 * 0.44704,
  "trunk_link": 40.0 * 0.44704,
  "primary": 55.0 * 0.44704,
  "primary_link": 35.0 * 0.44704,
  "secondary": 50.0 * 0.44704,
  "secondary_link": 30.0 * 0.44704,
  "tertiary": 45.0 * 0.44704,
  "tertiary_link": 25.0 * 0.44704,
  "residential": 25.0 * 0.44704,
  "living_street": 15.0 * 0.44704,
  "service": 15.0 * 0.44704,
  "unclassified": 35.0 * 0.44704,
}

LEARNED_SIGNS_PATH = "/data/nap_learned_signs.json"

def load_learned_signs():
  try:
    if os.path.exists(LEARNED_SIGNS_PATH):
      with open(LEARNED_SIGNS_PATH, "r") as f:
        data = json.load(f)
        if isinstance(data, list):
          return data
  except Exception:
    pass
  return []

def record_learned_sign(lat, lon, speed_mps, learned_signs, heading_deg=None, metadata=None):
  """Persist an MPP change observation, retaining source and position quality."""
  values=(lat,lon,speed_mps)
  if any(type(v) not in (int,float) or not math.isfinite(v) for v in values):
    return learned_signs
  if not -90 <= lat <= 90 or not -180 <= lon <= 180 or not 0 < speed_mps <= 50:
    return learned_signs
  if heading_deg is not None and (type(heading_deg) not in (int,float) or not math.isfinite(heading_deg) or not 0 <= heading_deg < 360):
    return learned_signs
  updated=[dict(v) for v in learned_signs]
  entry=None
  for candidate in updated:
    if abs(candidate.get("lat",0)-lat)<.00045 and abs(candidate.get("lon",0)-lon)<.00055:
      heading=candidate.get("heading_deg",candidate.get("bearing_deg"))
      if heading_deg is not None and heading is not None and abs(angle_diff_deg(heading_deg,heading))>65:
        continue
      entry=candidate;break
  if entry is None:
    entry={};updated.append(entry)
  entry.update(lat=round(lat,5),lon=round(lon,5),speed_mps=round(speed_mps,2),
               speed_mph=round(speed_mps*2.236936,1),time=time.time())
  if heading_deg is not None:entry['heading_deg']=round(heading_deg,1)
  if metadata:entry.update(metadata)
  return updated if _save_learned_signs(updated) else learned_signs


def _save_learned_signs(learned_signs):
  import tempfile
  temp_name=None
  try:
    destination=os.path.abspath(LEARNED_SIGNS_PATH)
    with tempfile.NamedTemporaryFile("w",dir=os.path.dirname(destination),delete=False) as stream:
      temp_name=stream.name
      json.dump(learned_signs,stream,allow_nan=False)
      stream.flush();os.fsync(stream.fileno())
    os.chmod(temp_name,0o600)
    os.replace(temp_name,destination)
    return True
  except (OSError,ValueError,TypeError):
    return False
  finally:
    if temp_name and os.path.exists(temp_name):
      try:os.unlink(temp_name)
      except OSError:pass


class MppTransitionCache:
  """Observe fresh MPP values in the existing map loop; no subscriptions."""
  def __init__(self):self.last_value=None;self.last_seen=None;self.last_error=None
  def observe(self,value,file_age,fix,now,records):
    if (type(value) not in (int,float) or not math.isfinite(value) or not 0<value<=50
        or not 0<=file_age<=2.):
      self.last_value=None;self.last_seen=None;return records
    baseline=self.last_value;last_seen=self.last_seen
    self.last_value=value;self.last_seen=now
    # First reading after startup/outage is a baseline, not a new boundary.
    if baseline is None or last_seen is None or not 0<=now-last_seen<=3. or abs(value-baseline)<=.5:
      return records
    try:
      point=fix['point'];stamp=fix['mono'];heading=fix['bearing_deg'];accuracy=fix.get('accuracy_m')
      if (not 0<=now-stamp<=1.5 or len(point)!=2 or type(heading) not in (int,float)
          or not math.isfinite(heading) or not 0<=heading<360
          or type(accuracy) not in (int,float) or not math.isfinite(accuracy) or not 0<accuracy<=35):
        return records
      metadata={'source':'tesla_mpp_transition','physical_sign_location_verified':False,
                'position_source':fix.get('source'),'position_uncertainty_m':accuracy,
                'observed_mono':now,'position_mono':stamp,'previous_limit_mps':baseline,
                'boundary_kind':'mpp_value_change','boundary_timing_verified':False}
      updated=record_learned_sign(point[1],point[0],value,records,heading_deg=heading,metadata=metadata)
      self.last_error='cache_write_failed' if updated is records else None
      return updated
    except (KeyError,TypeError,ValueError):return records


def get_way_speed_mps(way):
  if not way or not hasattr(way, "tags") or not isinstance(way.tags, dict):
    return None
  explicit = parse_speed_mps(way.tags.get("maxspeed"))
  if explicit is not None:
    return explicit
  return None  # Road classification is not an observed legal speed limit.

def _nap_match_transition_on_path(geom, sign):
  """Project a learned MPP transition onto the forward road corridor."""
  try:
    accuracy = float(sign["position_uncertainty_m"])
    lat, lon = float(sign["lat"]), float(sign["lon"])
    if not all(math.isfinite(v) for v in (accuracy, lat, lon)):
      return None
    if not 0 < accuracy <= 25:
      return None
  except (KeyError, ValueError, TypeError):
    return None

  lateral_limit = min(12.0, max(7.0, accuracy * 0.7))
  best = None
  heading = sign.get("heading_deg", sign.get("bearing_deg"))

  for a, b in zip(geom, geom[1:]):
    try:
      if a.get("way_id") != b.get("way_id"):
        continue
      alat, alon = float(a["lat"]), float(a["lon"])
      blat, blon = float(b["lat"]), float(b["lon"])
      da, db = float(a["distance"]), float(b["distance"])
      if not all(math.isfinite(v) for v in (alat, alon, blat, blon, da, db)):
        continue
      if db <= da:
        continue

      vx, vy = local_xy(blat, blon, alat, alon)
      px, py = local_xy(lat, lon, alat, alon)
      length2 = vx * vx + vy * vy
      if length2 < 0.01:
        continue

      t = max(0.0, min(1.0, (px * vx + py * vy) / length2))
      along = da + t * (db - da)
      if not 15 <= along <= 350:
        continue

      cross = math.hypot(px - t * vx, py - t * vy)
      if cross > lateral_limit:
        continue

      direction = (math.degrees(math.atan2(vx, vy)) + 360.0) % 360.0
      if heading is not None and abs(angle_diff_deg(float(heading), direction)) > 35:
        continue

      if best is None or cross < best[0]:
        best = (cross, along)
    except (KeyError, ValueError, TypeError, OverflowError):
      continue

  return best[1] if best is not None else None


def find_upcoming_speed_limit(geom, ways, current_way, learned_signs=None, current_bearing=None, current_lat=None, current_lon=None, current_limit_mps=None):
  """Detect forward speed limit drops along the mapped path for anticipatory coast/decel."""
  if not geom or not current_way:
    return None

  ways_dict = ways if isinstance(ways, dict) else {w.id: w for w in ways}
  current_speed = (
    float(current_limit_mps)
    if isinstance(current_limit_mps, (int, float))
    and math.isfinite(current_limit_mps)
    and 0 < current_limit_mps <= 50
    else get_way_speed_mps(current_way)
  )

  # 1. Check forward learned physical signs along geometry & vehicle corridor
  if learned_signs:
    # Use origin coords from vehicle GPS or geom[0]
    lat0 = current_lat if current_lat is not None else (geom[0].get("lat") if geom else None)
    lon0 = current_lon if current_lon is not None else (geom[0].get("lon") if geom else None)

    candidates = []
    for sign in learned_signs:
      if sign.get('source') not in (None,'tesla_can_limit_change','tesla_mpp_transition','verified_physical_sign'):
        continue
      s_lat, s_lon = sign.get("lat"), sign.get("lon")
      s_mps = sign.get("speed_mps")
      s_heading = sign.get("heading_deg", sign.get("bearing_deg"))
      if s_lat is None or s_lon is None or s_mps is None:
        continue

      # Only consider signs lower than current speed
      if current_speed is None or s_mps >= current_speed - 0.5:
        continue
      if sign.get("source") == "tesla_mpp_transition":
        previous = sign.get("previous_limit_mps")
        if (not isinstance(previous, (int, float))
            or not math.isfinite(previous)
            or s_mps >= previous - 0.5):
          continue

      # Heading check
      if s_heading is not None and current_bearing is not None:
        if abs(angle_diff_deg(current_bearing, s_heading)) > 65.0:
          continue

      matched_dist = _nap_match_transition_on_path(geom, sign)

      if matched_dist is not None:
        candidates.append({
          "target_mps": round(s_mps, 2),
          "target_mph": round(s_mps * 2.236936, 1),
          "distance_m": round(matched_dist, 1),
          "current_mps": round(current_speed, 2) if current_speed else round(s_mps, 2),
          "current_mph": round(current_speed * 2.236936, 1) if current_speed else round(s_mps * 2.236936, 1),
          "source": "learned_sign",
          "limit_source": sign.get("source") or "legacy_mpp_cache",
          "position_uncertainty_m": sign.get("position_uncertainty_m"),
        })

    if candidates:
      return min(candidates, key=lambda c: c["distance_m"])

  # 2. Check forward ways in map geometry (explicit maxspeed or classification)
  for pt in geom:
    way_id = pt.get("way_id")
    dist = pt.get("distance", 0.0)
    if way_id == current_way.id:
      continue
    next_way = ways_dict.get(way_id)
    if not next_way:
      continue
    next_speed = get_way_speed_mps(next_way)
    if next_speed is None:
      continue
    if current_speed is None:
      current_speed = next_speed
      continue
    if next_speed < current_speed - 0.5:
      return {
        "target_mps": round(next_speed, 2),
        "target_mph": round(next_speed * 2.236936, 1),
        "distance_m": round(dist, 1),
        "current_mps": round(current_speed, 2),
        "way_id": way_id,
      }
  return None

def match_confidence(match, speed, lookahead):
  if match is None:
    return 0.0

  distance = match["distance"]
  heading = match["heading_error"]

  distance_score = clamp(
    1.0 - distance / CONTROL_MATCH_MAX_DISTANCE_M,
    0.0,
    1.0,
  )

  if speed < 3.0:
    heading_score = 1.0
  else:
    heading_score = clamp(
      1.0 - heading / CONTROL_HEADING_MAX_DEG,
      0.0,
      1.0,
    )

  lookahead_score = clamp(
    lookahead / 200.0,
    0.0,
    1.0,
  )

  return (
    0.50 * distance_score
    + 0.35 * heading_score
    + 0.15 * lookahead_score
  )



def nap_match_shadow(raw, previous, lat, lon, bearing, speed,
                     ways, now, source):
  """Observe continuity decisions; never replace the production match."""
  chosen = raw
  held = False
  reason = "raw_best"
  challenger = False

  if previous is not None:
    age = now - previous["mono"]
    challenger = raw["way"].id != previous["way_id"]

    if not 0 <= age <= 2.5 or previous["source"] != source:
      reason = "history_expired_or_source_changed"
    elif not challenger:
      reason = "same_road"
    elif haversine_m(
        lat, lon, previous["lat"], previous["lon"]
    ) > max(15.0, speed * age * 2.0 + 8.0):
      reason = "position_discontinuity"
    else:
      old_way = next(
        (w for w in ways if w.id == previous["way_id"]),
        None
      )

      if old_way is None:
        reason = "previous_way_not_cached"
      else:
        old = match_way(lat, lon, bearing, speed, [old_way])

        if old is None:
          reason = "previous_way_out_of_range"
        elif (
          old["distance"] <= 7.0
          and old["score"] - raw["score"] <= 2.5
          and (speed <= 3.0 or old["heading_error"] <= 35.0)
          and (speed <= 4.0 or old["direction"] == previous["direction"])
        ):
          chosen = old
          held = True
          reason = "continuity_would_hold"
        else:
          reason = "new_match_preferred"

  state = {
    "way_id": chosen["way"].id,
    "direction": chosen["direction"],
    "lat": lat,
    "lon": lon,
    "mono": now,
    "source": source,
  }

  diag = {
    "raw_way_id": raw["way"].id,
    "shadow_way_id": chosen["way"].id,
    "previous_way_id": previous["way_id"] if previous else None,
    "challenger": challenger,
    "would_hold": held,
    "reason": reason,
    "raw_distance_m": round(raw["distance"], 2),
    "shadow_distance_m": round(chosen["distance"], 2),
    "raw_heading_error_deg": round(raw["heading_error"], 2),
    "shadow_heading_error_deg": round(chosen["heading_error"], 2),
  }
  return diag, state

class NapMapD:
  def __init__(self):
    self.params = Params()

    self.sm = messaging.SubMaster(
      ["gpsLocation", "navRoute"]
    )
    # Optional in-process Easy Trip & DR pose bridge (zero extra daemons / zero extra msgq readers!).
    self.easy_trip_bridge = None
    try:
      from openpilot.selfdrive.nap.easy_trip_bridge import EasyTripBridge
      self.easy_trip_bridge = EasyTripBridge()
    except Exception:
      self.easy_trip_bridge = None

    self.offline_roads = OfflineRoadStore()
    self.offline_metadata = None
    self.offline_error = None
    self._offline_checked_position = None
    self.map_source = "osm_overpass"
    self._prev_way_id = None
    self._prev_highway = None
    self._no_match_streak = 0
    self.cache = load_cache()

    self.nodes = {}
    self.ways = []
    self.learned_signs = load_learned_signs()
    self.last_learned_sign_check = 0.0

    self.last_fetch_attempt = 0.0
    self.last_error = None

    if self.cache is not None:
      try:
        self.nodes, self.ways = decode_osm(
          self.cache["data"]
        )
      except Exception:
        self.cache = None
        self.nodes = {}
        self.ways = []

  def _attach_easy_trip(self, payload, now_mono, fix, selection, speed, events=()):
    """Run EasyTripBridge safely on ALL paths (including no_road_match) with 0 extra msgq readers."""
    if self.easy_trip_bridge is None:
      return
    try:
      cs_speed = speed
      yaw_rate_cw = 0.0
      try:
        with open('/dev/shm/nap_tesla_localization.json', encoding='utf-8') as _tf:
          _td = json.loads(_tf.read(8192))
        _vm = _td.get('vehicle_motion') or {}
        _rows = _vm.get('rows') or []
        if _rows and isinstance(_rows[-1], list) and len(_rows[-1]) >= 3:
          _v = float(_rows[-1][1])
          if math.isfinite(_v) and _v >= 0.0:
            cs_speed = _v
          if len(_rows) >= 2 and isinstance(_rows[-2], list) and len(_rows[-2]) >= 3:
            _dt = float(_rows[-1][0]) - float(_rows[-2][0])
            if 0.01 <= _dt <= 1.0:
              _dyaw = (float(_rows[-1][2]) - float(_rows[-2][2]) + math.pi) % (2.0 * math.pi) - math.pi
              yaw_rate_cw = _dyaw / _dt
      except Exception as _vm_exc:
        if now_mono - getattr(self, "_last_vm_warn", -1e9) >= 10.0:
          self._last_vm_warn = now_mono
          try:
            from openpilot.common.swaglog import cloudlog
            cloudlog.warning("nap_mapd vehicle_motion read failed: %s", str(_vm_exc)[:160])
          except Exception:
            pass
      _drv_lat = False
      _drv_steer = False
      _drv_brake = False
      _drv_stalk = 0
      _drv_sig = 0
      try:
        with open('/dev/shm/nap_navigation_decision.json', encoding='utf-8') as _df:
          _raw_d = _df.read(4097)
        if len(_raw_d) <= 4096:
          _dec = json.loads(_raw_d)
          if isinstance(_dec, dict) and isinstance(_dec.get("received_mono"), (int, float)) and 0.0 <= (now_mono - float(_dec["received_mono"])) <= 1.2:
            _drv_lat = bool(_dec.get("lat_active", False))
            _drv_steer = bool(_dec.get("driver_steering_override", False))
            _drv_brake = bool(_dec.get("driver_braking", False))
            _st = _dec.get("physical_stalk_direction", 0)
            _sg = _dec.get("vehicle_signal_direction", 0)
            _drv_stalk = int(_st) if _st in (0, 1, 2) else 0
            _drv_sig = int(_sg) if _sg in (0, 1, 2) else 0
      except Exception:
        pass
      road_match_info = {
        "valid": bool(payload.get("valid")),
        "path_ambiguous": bool(payload.get("path_ambiguous", False)),
        "way_id": payload.get("road", {}).get("way_id"),
        "name": payload.get("road", {}).get("name"),
        "distance_m": payload.get("match", {}).get("distance_m"),
        "heading_error_deg": payload.get("match", {}).get("heading_error_deg"),
      }
      fused_dr, easy_trip = self.easy_trip_bridge.update(
        now_mono=now_mono,
        fix=fix,
        selection=selection,
        speed_mps=cs_speed,
        yaw_rate_cw=yaw_rate_cw,
        road_match=road_match_info,
        events=events,
        lat_active=_drv_lat,
        steering_override=_drv_steer,
        braking=_drv_brake,
        physical_stalk_direction=_drv_stalk,
        vehicle_signal_direction=_drv_sig,
      )
      if fused_dr is not None:
        payload["fused_dr"] = fused_dr
      payload["easy_trip"] = easy_trip
    except Exception as _et_exc:
      if now_mono - getattr(self, "_last_et_warn", -1e9) >= 10.0:
        self._last_et_warn = now_mono
        try:
          from openpilot.common.swaglog import cloudlog
          cloudlog.warning("nap_mapd easy_trip update failed: %s", str(_et_exc)[:160])
        except Exception:
          pass

  def need_fetch(self, lat, lon):
    if self.cache is None:
      return True

    d = haversine_m(
      lat,
      lon,
      float(self.cache["lat"]),
      float(self.cache["lon"]),
    )

    return d >= REFETCH_DISTANCE_M

  def fetch_if_needed(self, lat, lon):
    # Persistent regional geometry is the first source, independent of the
    # six-hour online cache. Existing matching/curve/control rules stay intact.
    last = self._offline_checked_position
    if last is None or haversine_m(lat, lon, *last) >= REFETCH_DISTANCE_M:
      self._offline_checked_position = (lat, lon)
      local = self.offline_roads.lookup(lat, lon, QUERY_RADIUS_M, way_filter=way_allowed)
      self.offline_error = self.offline_roads.last_error
      if local is not None:
        data, metadata = local
        nodes, ways = decode_osm(data)
        if ways:
          self.cache = {"wall_time": time.time(), "lat": lat, "lon": lon, "data": data}
          self.nodes, self.ways = nodes, ways
          self.map_source = "offline_osm"
          self.offline_metadata = metadata
          self.last_error = None
          return
    if not self.need_fetch(lat, lon):
      return

    now = time.monotonic()

    if now - self.last_fetch_attempt < 20.0:
      return

    self.last_fetch_attempt = now

    try:
      data = query_osm(lat, lon)
      nodes, ways = decode_osm(data)

      if not ways:
        raise RuntimeError(
          "OSM query returned no usable roads"
        )

      save_cache(lat, lon, data)

      self.cache = {
        "wall_time": time.time(),
        "lat": lat,
        "lon": lon,
        "data": data,
      }

      self.nodes = nodes
      self.ways = ways
      self.map_source = "osm_overpass"
      self.offline_metadata = None
      self.last_error = None

    except Exception as e:
      self.last_error = str(e)

  def update(self):
    self.sm.update(500)

    enabled = self.params.get_bool(
      "NAPMapDrivingAssist"
    )

    now_mono = time.monotonic()

    payload = {
      "version": 3,
      "wall_time": time.time(),
      "mono_time": now_mono,
      "expires_mono": now_mono + 2.5,
      "enabled": enabled,
      "valid": False,
      "control_valid": False,
      "source": self.map_source,
    }

    comma_fix = None
    if self.sm.alive["gpsLocation"] and self.sm.valid["gpsLocation"]:
      gps = self.sm["gpsLocation"]
      comma_fix = {"point": [float(gps.longitude), float(gps.latitude)],
                   "mono": self.sm.logMonoTime["gpsLocation"] / 1e9,
                   "sample_mono": self.sm.logMonoTime["gpsLocation"] / 1e9,
                   "speed": float(gps.speed), "bearing_deg": float(gps.bearingDeg),
                   "accuracy_m": float(gps.horizontalAccuracy) or None, "source": "gpsLocation"}
    fix, selection = select_position_fix(now_mono, comma_fix)
    payload["gps_selection"] = selection
    payload["gps_source"] = fix["source"] if fix is not None else None
    if fix is None:
      payload["status"] = "waiting_for_gps"
      atomic_json(SNAPSHOT, payload)
      return
    lon, lat = fix["point"]
    speed = fix["speed"]
    bearing = fix["bearing_deg"]

    # Persist fresh Tesla MPP changes using the selected unified GPS pose.
    # Cached changes can anticipate the next approach; they are not camera signs.
    if not hasattr(self,'mpp_transition_cache'):
      self.mpp_transition_cache=MppTransitionCache()
    try:
      with open('/dev/shm/mpp_speed_limit') as stream:
        file_age=time.time()-os.fstat(stream.fileno()).st_mtime
        value=float(stream.read(65).strip())
      self.learned_signs=self.mpp_transition_cache.observe(value,file_age,fix,now_mono,self.learned_signs)
      if 0<=file_age<=2. and math.isfinite(value) and 0<value<=50:
        self.can_limit_observation={'speed_mps':value,'source':'tesla_mpp_can','received_mono':now_mono,
                                    'vehicle_point':[lon,lat],'physical_sign_location_verified':False}
    except (OSError,ValueError):
      self.mpp_transition_cache.last_value=None;self.mpp_transition_cache.last_seen=None

    payload['mpp_cache_status']={'records':len(self.learned_signs),'last_error':self.mpp_transition_cache.last_error,'anticipation_enabled_for_mpp_cache':True}

    payload["gps"] = {
      "latitude": lat,
      "longitude": lon,
      "position_mono": fix["mono"],
      "source": fix["source"],
      "position_uncertainty_m": fix.get("accuracy_m"),
      "gps_measurement_age_s": fix.get("gps_measurement_age_s"),
      "speed_mps": round(speed, 3),
      "bearing_deg": round(bearing, 2),
    }

    if not enabled:
      payload["status"] = "disabled"
      atomic_json(SNAPSHOT, payload)
      return

    self.fetch_if_needed(lat, lon)
    payload["source"] = self.map_source
    payload["offline_map"] = self.offline_metadata
    payload["offline_map_error"] = self.offline_error

    if not self.ways:
      payload["status"] = "no_map_data"
      payload["error"] = self.last_error
      atomic_json(SNAPSHOT, payload)
      return

    match = match_way(
      lat,
      lon,
      bearing,
      speed,
      self.ways,
      prev_way_id=getattr(self, "_prev_way_id", None),
      prev_highway=getattr(self, "_prev_highway", None),
    )

    if match is None:
      self._no_match_streak = getattr(self, "_no_match_streak", 0) + 1
      if speed < 10.0 or self._no_match_streak >= 4:
        self._prev_way_id = None
        self._prev_highway = None
      payload["status"] = "no_road_match"
      payload["error"] = self.last_error
      self._attach_easy_trip(payload, now_mono, fix, selection, speed, events=())
      atomic_json(SNAPSHOT, payload)
      return

    way = match["way"]
    self._prev_way_id = way.id
    self._prev_highway = str((way.tags or {}).get("highway") or "")
    self._no_match_streak = 0

    # Shadow-only diagnostic: do not replace match, way or control geometry.
    try:
      shadow, shadow_state = nap_match_shadow(
        match,
        getattr(self, "_nap_shadow_previous", None),
        lat, lon, bearing, speed, self.ways,
        now_mono, fix["source"]
      )
      self._nap_shadow_previous = shadow_state

      counts = getattr(self, "_nap_shadow_counts", None)
      if counts is None:
        counts = {
          "evaluations": 0,
          "challenger_samples": 0,
          "would_hold_samples": 0,
        }
        self._nap_shadow_counts = counts

      counts["evaluations"] += 1
      counts["challenger_samples"] += int(shadow["challenger"])
      counts["would_hold_samples"] += int(shadow["would_hold"])

      payload["match_continuity_shadow"] = {
        **shadow,
        "counts": dict(counts),
      }
    except Exception as exc:
      self._nap_shadow_previous = None
      payload["match_continuity_shadow"] = {
        "error_type": type(exc).__name__,
      }


    route_points = []

    if (
      self.sm.alive["navRoute"]
      and self.sm.valid["navRoute"]
    ):
      route_points = nav_route_points(
        self.sm["navRoute"]
      )

    (
      points,
      used_ways,
      path_ambiguous,
      route_guided,
    ) = extend_path(
      match,
      self.ways,
      route_points,
    )

    geom = raw_geometry(
      lat,
      lon,
      points,
    )

    samples = resample_geometry(geom)

    curves = curve_events(samples)

    control_curves = build_control_curves(
      curves
    )

    control_curve = (
      min(
        control_curves,
        key=lambda e: e["approach_cap_mps"],
      )
      if control_curves
      else None
    )

    events = node_events(geom)

    lookahead = (
      geom[-1]["distance"]
      if geom
      else 0.0
    )

    confidence = match_confidence(
      match,
      speed,
      lookahead,
    )

    heading_ok = (
      speed < 3.0
      or match["heading_error"]
      <= CONTROL_HEADING_MAX_DEG
    )

    control_valid = (
      match["distance"]
      <= CONTROL_MATCH_MAX_DISTANCE_M
      and heading_ok
      and lookahead >= 100.0
      and confidence >= 0.55
    )

    maxspeed = parse_speed_mps(
      way.tags.get("maxspeed")
    )

    payload.update({
      "valid": True,
      "control_valid": control_valid,
      "status": "ok",
      "road": {
        "way_id": way.id,
        "name": road_name(way.tags),
        "highway": way.tags.get("highway"),
        "maxspeed_raw": way.tags.get("maxspeed"),
        "speed_limit_mps": (
          round(maxspeed, 2)
          if maxspeed is not None
          else None
        ),
        "speed_limit_mph": (
          round(maxspeed * 2.236936, 1)
          if maxspeed is not None
          else None
        ),
      },
      "match": {
        "distance_m": round(
          match["distance"], 1
        ),
        "heading_error_deg": round(
          match["heading_error"], 1
        ),
        "direction": match["direction"],
        "confidence": round(
          confidence, 3
        ),
      },
      "lookahead_m": round(
        lookahead, 1
      ),
      "used_way_count": len(used_ways),
      "path_ambiguous": path_ambiguous,
      "route_guided": route_guided,
      "route_point_count": len(route_points),
      "control_curve": control_curve,
      "control_curves": control_curves[:10],
      "can_limit_observation": getattr(self, "can_limit_observation", None),
      "upcoming_speed_limit": (
        find_upcoming_speed_limit(
          geom, self.ways, way, getattr(self, "learned_signs", None),
          current_bearing=bearing, current_lat=lat, current_lon=lon,
          current_limit_mps=(
            self.mpp_transition_cache.last_value
            if self.mpp_transition_cache.last_seen is not None
            and 0 <= now_mono - self.mpp_transition_cache.last_seen <= 2.0
            else None
          ),
        )
        if control_valid and (not path_ambiguous or route_guided)
        else None
      ),
      # Full spatial shape feeds the MPC; event percentiles remain UI only.
      "road_curvature_version": 1,
      "road_curvature_valid": not path_ambiguous or route_guided,
      "road_curvature": curvature_samples(samples)[:96],
      "curves": curves[:10],
      # Informational only in v2.
      "events": events[:12],
      "cache": {
        "center_lat": (
          self.cache["lat"]
          if self.cache
          else None
        ),
        "center_lon": (
          self.cache["lon"]
          if self.cache
          else None
        ),
        "age_s": (
          round(
            time.time()
            - float(self.cache["wall_time"]),
            1,
          )
          if self.cache
          else None
        ),
        "ways": len(self.ways),
      },
      "error": self.last_error,
    })

    self._attach_easy_trip(payload, now_mono, fix, selection, speed, events=events)
    atomic_json(SNAPSHOT, payload)
    # NAP_WORLD_V3_EXPORT_HOOK: optional DISPLAY-ONLY async export.
    # This never changes map matching, lookahead, steering or map control data.
    try:
      from openpilot.selfdrive.nap.nap_world_geometry_export import enqueue_world_cache
      enqueue_world_cache(self.cache)
    except Exception:
      pass  # Visualizer failure must not interrupt nap_mapd.

  def run(self):
    period = 1.0 / PUBLISH_HZ

    while True:
      started = time.monotonic()

      try:
        self.update()

      except Exception as e:
        try:
          now_mono = time.monotonic()

          atomic_json(
            SNAPSHOT,
            {
              "version": 3,
              "wall_time": time.time(),
              "mono_time": now_mono,
              "expires_mono": now_mono + 1.0,
              "enabled": self.params.get_bool(
                "NAPMapDrivingAssist"
              ),
              "valid": False,
              "control_valid": False,
              "status": "exception",
              "error": str(e),
            },
          )

        except Exception:
          pass

      elapsed = (
        time.monotonic() - started
      )

      time.sleep(
        max(0.0, period - elapsed)
      )


def main():
  NapMapD().run()


if __name__ == "__main__":
  main()
