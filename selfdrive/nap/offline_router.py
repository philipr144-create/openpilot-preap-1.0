"""100% offline Missouri geocoder + road-class-pruned A* turn-by-turn router.

Reads directly from `/data/nap_maps/missouri.sqlite3` (exact `build_offline_roads.py`
schema: `roads(id, tags, geometry)`, `road_index` R-tree) with ZERO extra daemons
and ZERO external dependencies beyond Python stdlib (`sqlite3`, `zlib`, `json`, `heapq`).

Produces standard OSRM-compatible route dicts (`geometry.coordinates` + `legs[].steps[]`
with `depart`, `off ramp`, `fork`, `turn`, and `arrive` maneuvers) so the exact same
`EasyTripFeature` / `build_route_from_osrm()` pipeline works seamlessly offline AND
with online OSRM fallback.
"""
from __future__ import annotations

from dataclasses import dataclass
import heapq
import json
import math
from pathlib import Path
import re
import sqlite3
import time
from typing import Dict, List, Optional, Sequence, Tuple
import zlib

DEFAULT_OSM_DB = Path("/data/nap_maps/missouri.sqlite3")
DEFAULT_GEOCODE_DB = Path("/data/nap_maps/missouri_geocode.sqlite3")

EARTH_RADIUS_M = 6371000.0
MAX_HEURISTIC_SPEED_MPS = 33.5  # ~75 mph admissible cap

ALL_DRIVABLE = frozenset((
  "motorway", "motorway_link",
  "trunk", "trunk_link",
  "primary", "primary_link",
  "secondary", "secondary_link",
  "tertiary", "tertiary_link",
  "unclassified", "residential",
  "living_street", "road",
))

BACKBONE_HIGHWAYS = frozenset((
  "motorway", "motorway_link",
  "trunk", "trunk_link",
  "primary", "primary_link",
  "secondary", "secondary_link",
))

MID_HIGHWAYS = BACKBONE_HIGHWAYS | frozenset((
  "tertiary", "tertiary_link", "unclassified",
))

DEFAULT_SPEED_MPS = {
  "motorway": 29.1,        # 65 mph
  "motorway_link": 17.9,   # 40 mph
  "trunk": 26.8,           # 60 mph
  "trunk_link": 15.6,      # 35 mph
  "primary": 22.4,         # 50 mph
  "primary_link": 13.4,    # 30 mph
  "secondary": 20.1,       # 45 mph
  "secondary_link": 13.4,  # 30 mph
  "tertiary": 15.6,        # 35 mph
  "tertiary_link": 11.2,   # 25 mph
  "unclassified": 13.4,    # 30 mph
  "residential": 11.2,     # 25 mph
  "living_street": 6.7,    # 15 mph
  "road": 13.4,
}

_STREET_EXPAND = {
  "st": "street", "ave": "avenue", "blvd": "boulevard", "dr": "drive",
  "rd": "road", "ln": "lane", "pkwy": "parkway", "hwy": "highway",
  "ct": "court", "pl": "place", "cir": "circle", "ter": "terrace",
  "n": "north", "s": "south", "e": "east", "w": "west",
}
_TOKEN_RE = re.compile(r"[a-z0-9]+")
_ZIP_RE = re.compile(r"\b(\d{5})\b")
_HOUSE_NUM_RE = re.compile(r"^\s*(\d{1,6})\s+(.+)$")


def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  p1, p2 = math.radians(lat1), math.radians(lat2)
  dp, dl = math.radians(lat2 - lat1), math.radians(lon2 - lon1)
  a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
  return 2.0 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(a)))


def _bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  p1, p2 = math.radians(lat1), math.radians(lat2)
  dl = math.radians(lon2 - lon1)
  y = math.sin(dl) * math.cos(p2)
  x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
  return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def _angle_diff_deg(a: float, b: float) -> float:
  return (b - a + 180.0) % 360.0 - 180.0


def _parse_speed_mps(raw: Optional[str], highway: str) -> float:
  if raw:
    s = str(raw).strip().lower()
    if ";" in s:
      s = s.split(";", 1)[0].strip()
    try:
      if "mph" in s:
        v = float(s.replace("mph", "").strip()) * 0.44704
        if 2.0 <= v <= 45.0:
          return v
      else:
        v = float(s.split()[0]) / 3.6
        if 2.0 <= v <= 45.0:
          return v
    except (ValueError, IndexError):
      pass
  return DEFAULT_SPEED_MPS.get(highway, 13.4)


def _oneway_dir(tags: dict, highway: str) -> int:
  """Return +1 forward only, -1 reverse only, 0 bidirectional."""
  ow = str(tags.get("oneway") or "").strip().lower()
  if ow in ("-1", "reverse"):
    return -1
  if ow in ("yes", "true", "1"):
    return 1
  if ow in ("no", "false", "0"):
    return 0
  if highway == "motorway" or str(tags.get("junction") or "").lower() == "roundabout":
    return 1
  return 0


def _normalize_tokens(text: str) -> List[str]:
  # Strip leading house number for street matching (OSM ways rarely carry ranges).
  s = (text or "").lower().strip()
  m = _HOUSE_NUM_RE.match(s)
  if m:
    s = m.group(2)
  # Strip trailing state/country noise.
  s = re.sub(r"\b(missouri|mo|usa|us)\b", " ", s)
  out = []
  PLACE_PREFIX_EXPAND = {"st": "saint", "ste": "sainte", "ft": "fort", "mt": "mount"}
  toks = _TOKEN_RE.findall(s)
  kept = [t for t in toks if not (len(t) == 5 and t.isdigit())]
  for i, tok in enumerate(kept):
    if i < len(kept) - 1 and tok in PLACE_PREFIX_EXPAND:
      out.append(PLACE_PREFIX_EXPAND[tok])
    else:
      out.append(_STREET_EXPAND.get(tok, tok))
  return out


def _turn_modifier(delta_deg: float) -> str:
  a = abs(delta_deg)
  if a < 22.0:
    return "straight"
  side = "right" if delta_deg > 0 else "left"
  if a < 50.0:
    return f"slight {side}"
  if a < 125.0:
    return side
  if a < 165.0:
    return f"sharp {side}"
  return "uturn"


def build_geocode_index(
  osm_db: Path = DEFAULT_OSM_DB,
  out_db: Path = DEFAULT_GEOCODE_DB,
) -> dict:
  """Build a compact SQLite FTS5 street/ref/county/ZIP geocoder from `missouri.sqlite3`.

  Groups connected/nearby way segments sharing `(name, ref, county, zip)` into
  single searchable rows so the resulting DB is small and queries run in <20 ms.
  """
  t0 = time.monotonic()
  src = sqlite3.connect(f"file:{osm_db}?mode=ro", uri=True)
  tmp = out_db.with_name(f".{out_db.name}.tmp")
  if tmp.exists():
    tmp.unlink()
  out_db.parent.mkdir(parents=True, exist_ok=True)
  dst = sqlite3.connect(str(tmp))
  dst.execute("PRAGMA journal_mode=OFF")
  dst.execute("PRAGMA synchronous=OFF")
  dst.execute("""
    CREATE TABLE streets (
      id INTEGER PRIMARY KEY,
      label TEXT NOT NULL,
      ref TEXT,
      county TEXT,
      zip TEXT,
      highway TEXT,
      lat REAL NOT NULL,
      lon REAL NOT NULL,
      search_text TEXT NOT NULL
    )
  """)
  dst.execute("""
    CREATE VIRTUAL TABLE streets_fts USING fts5(
      search_text,
      content='streets',
      content_rowid='id',
      tokenize='unicode61'
    )
  """)

  # Aggregate segments by (normalized_label, ref, county, zip) keeping centroid + best class
  agg: Dict[Tuple[str, str, str, str], List] = {}
  cur = src.execute("SELECT id, tags, geometry FROM roads")
  scanned = 0
  for _, tags_raw, geom_blob in cur:
    scanned += 1
    try:
      tags = json.loads(tags_raw)
    except Exception:
      continue
    hw = str(tags.get("highway") or "")
    if hw not in ALL_DRIVABLE:
      continue
    name = str(tags.get("name") or "").strip()
    ref = str(tags.get("ref") or "").strip()
    if not name and not ref:
      continue
    try:
      pts = json.loads(zlib.decompress(geom_blob))
    except Exception:
      continue
    if not pts:
      continue
    mid = pts[len(pts) // 2]
    lat, lon = float(mid[1]), float(mid[2])
    county = str(tags.get("tiger:county") or "").split(",", 1)[0].strip()
    zcode = str(tags.get("tiger:zip_left") or tags.get("addr:postcode") or "").split(";", 1)[0].strip()
    if len(zcode) > 5:
      zcode = zcode[:5]
    label = name or ref
    key = (label.lower(), ref.lower(), county.lower(), zcode)
    rec = agg.get(key)
    if rec is None:
      agg[key] = [label, ref, county, zcode, hw, lat, lon, 1]
    else:
      n = rec[7] + 1
      rec[5] = (rec[5] * rec[7] + lat) / n
      rec[6] = (rec[6] * rec[7] + lon) / n
      rec[7] = n

  rows = []
  for idx, (label, ref, county, zcode, hw, lat, lon, _) in enumerate(agg.values(), start=1):
    toks = _normalize_tokens(" ".join(p for p in (label, ref, county) if p))
    search_text = " ".join(toks + ([zcode] if zcode else []))
    rows.append((idx, label, ref, county, zcode, hw, round(lat, 6), round(lon, 6), search_text))

  dst.executemany("INSERT INTO streets VALUES (?,?,?,?,?,?,?,?,?)", rows)
  dst.execute("INSERT INTO streets_fts(streets_fts) VALUES('rebuild')")
  dst.commit()
  dst.close()
  src.close()
  tmp.replace(out_db)
  return {
    "scanned_roads": scanned,
    "indexed_streets": len(rows),
    "bytes": out_db.stat().st_size,
    "elapsed_s": round(time.monotonic() - t0, 2),
  }


def geocode_offline(
  query: str,
  near_lat: Optional[float] = None,
  near_lon: Optional[float] = None,
  *,
  geocode_db: Path = DEFAULT_GEOCODE_DB,
  limit: int = 5,
) -> List[dict]:
  """Search the offline FTS5 street index, ranking by text match + proximity."""
  q = (query or "").strip()
  if not q or not geocode_db.is_file():
    return []
  zmatch = _ZIP_RE.search(q)
  target_zip = zmatch.group(1) if zmatch else None
  tokens = _normalize_tokens(q)
  if not tokens and not target_zip:
    return []
  # FTS5 prefix matching on each token for forgiving street input (plus ZIP fallback).
  fts_parts = [f"{t}*" for t in tokens[:6]]
  if not fts_parts and target_zip:
    fts_parts = [target_zip]
  fts_query = " AND ".join(fts_parts)
  conn = sqlite3.connect(f"file:{geocode_db}?mode=ro", uri=True)
  try:
    rows = conn.execute(
      """
      SELECT s.label, s.ref, s.county, s.zip, s.highway, s.lat, s.lon, bm25(streets_fts) AS rank
      FROM streets_fts
      JOIN streets s ON s.id = streets_fts.rowid
      WHERE streets_fts MATCH ?
      LIMIT 80
      """,
      (fts_query,),
    ).fetchall()
  except sqlite3.OperationalError:
    return []
  finally:
    conn.close()

  results = []
  for label, ref, county, zcode, hw, lat, lon, bm25 in rows:
    dist_km = 0.0
    if near_lat is not None and near_lon is not None:
      dist_km = _haversine_m(near_lat, near_lon, lat, lon) / 1000.0
    zip_bonus = -5.0 if (target_zip and zcode == target_zip) else 0.0
    poi_bonus = -1.5 if str(hw).startswith("poi:") else 0.0
    # Uncapped progressive distance penalty so local towns/POIs beat same-name hits 85+ miles away.
    score = float(bm25) + zip_bonus + poi_bonus + (dist_km * 0.15)
    desc_parts = [p for p in (label, county, zcode) if p]
    results.append({
      "label": label,
      "display_name": ", ".join(desc_parts) if desc_parts else label,
      "lat": float(lat),
      "lon": float(lon),
      "zip": zcode,
      "county": county,
      "ref": ref,
      "highway": hw,
      "is_poi": str(hw).startswith("poi:"),
      "distance_km": round(dist_km, 2),
      "score": score,
    })
  results.sort(key=lambda r: r["score"])
  return results[:limit]


def merge_pois_into_geocode_index(
  pois_json: Path,
  geocode_db: Path = DEFAULT_GEOCODE_DB,
) -> dict:
  """Merge downloaded Missouri business/POI JSON into the FTS5 geocode DB."""
  rows_in = json.loads(Path(pois_json).read_text(encoding="utf-8"))
  conn = sqlite3.connect(str(geocode_db))
  conn.execute("PRAGMA journal_mode=OFF")
  conn.execute("PRAGMA synchronous=OFF")
  # Idempotent: replace any prior poi:* rows without touching indexed streets.
  conn.execute("DELETE FROM streets WHERE highway LIKE 'poi:%'")
  max_id = conn.execute("SELECT COALESCE(MAX(id), 0) FROM streets").fetchone()[0]
  to_insert = []
  for i, p in enumerate(rows_in, start=1):
    nm = str(p.get("name") or "").strip()
    if not nm:
      continue
    lat, lon = float(p["lat"]), float(p["lon"])
    cat = str(p.get("cat") or "place").replace("_", " ")
    brand = str(p.get("brand") or "").strip()
    street = str(p.get("street") or "").strip()
    city = str(p.get("city") or "").strip()
    zcode = str(p.get("zip") or "")[:5].strip()
    loc = ", ".join(x for x in (street, city) if x)
    # Helpful search aliases so "gas", "ev", "charger" find fuel/charging stations.
    aliases = []
    if cat == "fuel":
      aliases.append("gas station fuel")
    elif cat == "charging station":
      aliases.append("ev charger supercharger tesla charging")
    elif cat == "supermarket":
      aliases.append("grocery store supermarket")
    toks = _normalize_tokens(" ".join(x for x in (nm, brand, cat, street, city, " ".join(aliases)) if x))
    search_text = " ".join(toks + ([zcode] if zcode else []))
    to_insert.append((max_id + i, nm, brand, loc, zcode, f"poi:{cat}", round(lat, 6), round(lon, 6), search_text))
  conn.executemany("INSERT INTO streets VALUES (?,?,?,?,?,?,?,?,?)", to_insert)
  conn.execute("INSERT INTO streets_fts(streets_fts) VALUES('rebuild')")
  conn.commit()
  total = conn.execute("SELECT COUNT(*) FROM streets").fetchone()[0]
  conn.close()
  return {
    "pois_added": len(to_insert),
    "total_entries": total,
    "bytes": geocode_db.stat().st_size,
  }


@dataclass
class _Edge:
  to_node: int
  dist_m: float
  time_s: float
  highway: str
  name: str
  ref: str
  bearing: float
  dest_street: str = ""


def _load_graph_bbox(
  conn: sqlite3.Connection,
  min_lat: float,
  max_lat: float,
  min_lon: float,
  max_lon: float,
  allowed_highways: frozenset,
  nodes: Dict[int, Tuple[float, float]],
  adj: Dict[int, List[_Edge]],
  seen_ways: set,
) -> None:
  rows = conn.execute(
    """
    SELECT r.id, r.tags, r.geometry
    FROM road_index idx
    JOIN roads r ON r.id = idx.id
    WHERE idx.max_lon >= ? AND idx.min_lon <= ?
      AND idx.max_lat >= ? AND idx.min_lat <= ?
    """,
    (min_lon, max_lon, min_lat, max_lat),
  ).fetchall()
  for way_id, tags_raw, geom_blob in rows:
    if way_id in seen_ways:
      continue
    try:
      tags = json.loads(tags_raw)
    except Exception:
      continue
    hw = str(tags.get("highway") or "")
    if hw not in allowed_highways:
      continue
    if tags.get("access") in ("private", "no"):
      continue
    try:
      pts = json.loads(zlib.decompress(geom_blob))
    except Exception:
      continue
    if len(pts) < 2:
      continue
    seen_ways.add(way_id)
    name = str(tags.get("name") or "")
    ref = str(tags.get("ref") or "")
    dest_st = str(tags.get("destination:street") or tags.get("destination") or "")
    speed = _parse_speed_mps(tags.get("maxspeed"), hw)
    ow = _oneway_dir(tags, hw)
    for i in range(len(pts) - 1):
      n1, lat1, lon1 = int(pts[i][0]), float(pts[i][1]), float(pts[i][2])
      n2, lat2, lon2 = int(pts[i + 1][0]), float(pts[i + 1][1]), float(pts[i + 1][2])
      nodes[n1] = (lat1, lon1)
      nodes[n2] = (lat2, lon2)
      d = _haversine_m(lat1, lon1, lat2, lon2)
      if d < 0.05:
        continue
      t = d / speed
      b = _bearing_deg(lat1, lon1, lat2, lon2)
      if ow >= 0:
        adj.setdefault(n1, []).append(_Edge(n2, d, t, hw, name, ref, b, dest_st))
      if ow <= 0:
        rb = (b + 180.0) % 360.0
        adj.setdefault(n2, []).append(_Edge(n1, d, t, hw, name, ref, rb, dest_st))


def _nearest_node(nodes: Dict[int, Tuple[float, float]], adj: Dict[int, List[_Edge]], lat: float, lon: float) -> Optional[Tuple[int, float]]:
  best_id = None
  best_d = float("inf")
  cos_lat = math.cos(math.radians(lat))
  for nid, (nlat, nlon) in nodes.items():
    if nid not in adj:
      continue
    dx = (nlon - lon) * 111320.0 * cos_lat
    dy = (nlat - lat) * 111320.0
    d2 = dx * dx + dy * dy
    if d2 < best_d:
      best_d = d2
      best_id = nid
  if best_id is None:
    return None
  return best_id, math.sqrt(best_d)


def _astar(
  start: int,
  goal: int,
  nodes: Dict[int, Tuple[float, float]],
  adj: Dict[int, List[_Edge]],
  *,
  max_expansions: int = 60000,
  deadline: float = float("inf"),
  heading_deg: Optional[float] = None,
) -> Optional[Tuple[List[int], List[_Edge]]]:
  glat, glon = nodes[goal]
  slat, slon = nodes[start]
  pq: List[Tuple[float, float, int]] = [(_haversine_m(slat, slon, glat, glon) / MAX_HEURISTIC_SPEED_MPS, 0.0, start)]
  best_g: Dict[int, float] = {start: 0.0}
  came_from: Dict[int, Tuple[int, _Edge]] = {}
  expansions = 0

  while pq:
    if (expansions & 1023) == 0 and time.monotonic() > deadline:
      return None
    _, g, u = heapq.heappop(pq)
    if u == goal:
      node_seq = [u]
      edge_seq: List[_Edge] = []
      while u in came_from:
        prev, edge = came_from[u]
        edge_seq.append(edge)
        node_seq.append(prev)
        u = prev
      node_seq.reverse()
      edge_seq.reverse()
      return node_seq, edge_seq
    if g > best_g.get(u, float("inf")) + 1e-6:
      continue
    expansions += 1
    if expansions > max_expansions:
      return None
    for e in adj.get(u, ()):
      hdg_pen = 0.0
      if u == start and heading_deg is not None and math.isfinite(heading_deg):
        da = abs(_angle_diff_deg(heading_deg, e.bearing))
        if da > 110.0:
          hdg_pen = 35.0
        elif da > 75.0:
          hdg_pen = 12.0
      ng = g + e.time_s + hdg_pen
      if ng < best_g.get(e.to_node, float("inf")):
        best_g[e.to_node] = ng
        came_from[e.to_node] = (u, e)
        nlat, nlon = nodes[e.to_node]
        h = _haversine_m(nlat, nlon, glat, glon) / MAX_HEURISTIC_SPEED_MPS
        heapq.heappush(pq, (ng + h, ng, e.to_node))
  return None


def _build_osrm_steps(node_seq: List[int], edge_seq: List[_Edge], nodes: Dict[int, Tuple[float, float]]) -> Tuple[List[dict], float, float]:
  """Convert A* edges into OSRM-compatible turn/exit/arrive maneuver steps."""
  if not edge_seq:
    return [], 0.0, 0.0

  steps: List[dict] = []
  total_dist = sum(e.dist_m for e in edge_seq)
  total_dur = sum(e.time_s for e in edge_seq)

  def _label(e: _Edge) -> str:
    return e.name or e.dest_street or e.ref or e.highway

  def _same_road(a: _Edge, b: _Edge) -> bool:
    if a.name and b.name:
      return a.name.lower() == b.name.lower()
    if a.ref and b.ref:
      return a.ref.lower() == b.ref.lower()
    return a.highway == b.highway

  cur_type = "depart"
  cur_mod = "straight"
  cur_edge = edge_seq[0]
  cur_start = nodes[node_seq[0]]
  cur_dist = cur_edge.dist_m
  cur_dur = cur_edge.time_s
  cur_b_before = cur_edge.bearing
  cur_b_after = cur_edge.bearing

  for i in range(1, len(edge_seq)):
    prev = edge_seq[i - 1]
    nxt = edge_seq[i]
    delta = _angle_diff_deg(prev.bearing, nxt.bearing)
    entering_ramp = (
      prev.highway in ("motorway", "trunk")
      and nxt.highway in ("motorway_link", "trunk_link")
    )
    exiting_ramp = (
      prev.highway in ("motorway_link", "trunk_link")
      and nxt.highway not in ("motorway_link", "trunk_link")
    )
    significant_turn = (not _same_road(prev, nxt)) and abs(delta) >= 28.0
    if entering_ramp or exiting_ramp or significant_turn:
      steps.append({
        "name": _label(cur_edge),
        "ref": cur_edge.ref,
        "distance": round(cur_dist, 1),
        "duration": round(cur_dur, 1),
        "maneuver": {
          "type": cur_type,
          "modifier": cur_mod,
          "bearing_before": round(cur_b_before, 1),
          "bearing_after": round(cur_b_after, 1),
          "location": [round(cur_start[1], 6), round(cur_start[0], 6)],
        },
      })
      if entering_ramp:
        cur_type = "off ramp"
        cur_mod = "right" if delta >= 0 else "left"
      elif exiting_ramp:
        cur_type = "turn"
        cur_mod = _turn_modifier(delta)
      else:
        cur_type = "turn"
        cur_mod = _turn_modifier(delta)
      cur_edge = nxt
      cur_start = nodes[node_seq[i]]
      cur_dist = nxt.dist_m
      cur_dur = nxt.time_s
      cur_b_before = prev.bearing
      cur_b_after = nxt.bearing
    else:
      cur_dist += nxt.dist_m
      cur_dur += nxt.time_s

  steps.append({
    "name": _label(cur_edge),
    "ref": cur_edge.ref,
    "distance": round(cur_dist, 1),
    "duration": round(cur_dur, 1),
    "maneuver": {
      "type": cur_type,
      "modifier": cur_mod,
      "bearing_before": round(cur_b_before, 1),
      "bearing_after": round(cur_b_after, 1),
      "location": [round(cur_start[1], 6), round(cur_start[0], 6)],
    },
  })

  end_lat, end_lon = nodes[node_seq[-1]]
  steps.append({
    "name": _label(edge_seq[-1]),
    "ref": edge_seq[-1].ref,
    "distance": 0.0,
    "duration": 0.0,
    "maneuver": {
      "type": "arrive",
      "modifier": "straight",
      "bearing_before": round(edge_seq[-1].bearing, 1),
      "bearing_after": round(edge_seq[-1].bearing, 1),
      "location": [round(end_lon, 6), round(end_lat, 6)],
    },
  })
  return steps, total_dist, total_dur


def route_offline(
  origin_lat: float,
  origin_lon: float,
  dest_lat: float,
  dest_lon: float,
  *,
  osm_db: Path = DEFAULT_OSM_DB,
  timeout_s: float = 4.0,
  max_expansions: int = 60000,
  heading_deg: Optional[float] = None,
) -> dict:
  """Compute an offline OSRM-compatible driving route straight from `missouri.sqlite3`.

  Uses local full-detail bubbles around origin/destination plus a pruned highway/
  arterial corridor in between, widening automatically if the first pass fails.
  """
  if not osm_db.is_file():
    raise FileNotFoundError(f"Offline OSM DB missing: {osm_db}")
  t0 = time.monotonic()
  deadline = t0 + max(0.5, timeout_s)
  straight_km = _haversine_m(origin_lat, origin_lon, dest_lat, dest_lon) / 1000.0
  cos_lat = max(0.2, math.cos(math.radians((origin_lat + dest_lat) * 0.5)))

  def _deg_pad(km: float) -> Tuple[float, float]:
    return km / 111.32, km / (111.32 * cos_lat)

  conn = sqlite3.connect(f"file:{osm_db}?mode=ro", uri=True)
  try:
    nodes: Dict[int, Tuple[float, float]] = {}
    adj: Dict[int, List[_Edge]] = {}
    seen_ways: set = set()

    if straight_km <= 18.0:
      dlat, dlon = _deg_pad(4.0)
      _load_graph_bbox(
        conn,
        min(origin_lat, dest_lat) - dlat, max(origin_lat, dest_lat) + dlat,
        min(origin_lon, dest_lon) - dlon, max(origin_lon, dest_lon) + dlon,
        ALL_DRIVABLE, nodes, adj, seen_ways,
      )
      passes = [ALL_DRIVABLE]
    else:
      # Local full-detail bubbles around both endpoints + highway/arterial corridor
      dlat_l, dlon_l = _deg_pad(4.5)
      _load_graph_bbox(conn, origin_lat - dlat_l, origin_lat + dlat_l, origin_lon - dlon_l, origin_lon + dlon_l, ALL_DRIVABLE, nodes, adj, seen_ways)
      _load_graph_bbox(conn, dest_lat - dlat_l, dest_lat + dlat_l, dest_lon - dlon_l, dest_lon + dlon_l, ALL_DRIVABLE, nodes, adj, seen_ways)
      dlat_c, dlon_c = _deg_pad(min(25.0, max(10.0, straight_km * 0.25)))
      _load_graph_bbox(
        conn,
        min(origin_lat, dest_lat) - dlat_c, max(origin_lat, dest_lat) + dlat_c,
        min(origin_lon, dest_lon) - dlon_c, max(origin_lon, dest_lon) + dlon_c,
        BACKBONE_HIGHWAYS, nodes, adj, seen_ways,
      )
      passes = [BACKBONE_HIGHWAYS, MID_HIGHWAYS]

    sn = _nearest_node(nodes, adj, origin_lat, origin_lon)
    gn = _nearest_node(nodes, adj, dest_lat, dest_lon)
    if sn is None or gn is None or sn[1] > 1500.0 or gn[1] > 1500.0:
      raise ValueError("Origin or destination not near any mapped offline road")

    result = _astar(sn[0], gn[0], nodes, adj, max_expansions=max_expansions, deadline=deadline, heading_deg=heading_deg)
    if result is None and len(passes) > 1 and time.monotonic() < deadline:
      # Widen corridor with tertiary/unclassified roads once before giving up.
      dlat_c, dlon_c = _deg_pad(min(25.0, max(10.0, straight_km * 0.25)))
      _load_graph_bbox(
        conn,
        min(origin_lat, dest_lat) - dlat_c, max(origin_lat, dest_lat) + dlat_c,
        min(origin_lon, dest_lon) - dlon_c, max(origin_lon, dest_lon) + dlon_c,
        MID_HIGHWAYS, nodes, adj, seen_ways,
      )
      result = _astar(sn[0], gn[0], nodes, adj, max_expansions=max_expansions, deadline=deadline, heading_deg=heading_deg)

    if result is None:
      raise ValueError("Offline router could not find a connected path within budget")

    node_seq, edge_seq = result
    steps, total_dist, total_dur = _build_osrm_steps(node_seq, edge_seq, nodes)
    coords = [[round(nodes[nid][1], 6), round(nodes[nid][0], 6)] for nid in node_seq]
    return {
      "source": "offline_sqlite_astar",
      "distance": round(total_dist, 1),
      "duration": round(total_dur, 1),
      "geometry": {"type": "LineString", "coordinates": coords},
      "legs": [{"distance": round(total_dist, 1), "duration": round(total_dur, 1), "steps": steps}],
      "elapsed_ms": round((time.monotonic() - t0) * 1000.0, 1),
    }
  finally:
    conn.close()


POI_CATEGORY_TAGS = {
  "gas_ev": ("poi:fuel", "poi:charging station"),
  "food": ("poi:restaurant", "poi:fast food", "poi:cafe"),
  "store": ("poi:supermarket", "poi:convenience", "poi:department store", "poi:hardware"),
  "medical": ("poi:hospital", "poi:clinic", "poi:pharmacy"),
  "school": ("poi:school",),
}


def search_by_category(
  category: str,
  near_lat: float,
  near_lon: float,
  *,
  geocode_db: Path = DEFAULT_GEOCODE_DB,
  limit: int = 8,
  max_km: float = 80.0,
) -> list:
  """Return nearest offline Missouri POIs for a quick-chip category sorted by exact distance."""
  tags = POI_CATEGORY_TAGS.get(str(category or "").strip().lower())
  if not tags or not Path(geocode_db).is_file():
    return []
  if not (math.isfinite(near_lat) and math.isfinite(near_lon)):
    return []
  # ~1.0 deg lat ~= 111 km; bound box keeps SQLite scan instant (<5 ms)
  dlat = max(0.25, max_km / 111.0)
  dlon = max(0.25, max_km / max(20.0, 111.0 * abs(math.cos(math.radians(near_lat)))))
  placeholders = ",".join("?" for _ in tags)
  conn = sqlite3.connect(f"file:{geocode_db}?mode=ro", uri=True)
  try:
    rows = conn.execute(
      f"""
      SELECT label, ref, county, zip, highway, lat, lon
      FROM streets
      WHERE highway IN ({placeholders})
        AND lat BETWEEN ? AND ?
        AND lon BETWEEN ? AND ?
      LIMIT 400
      """,
      (*tags, near_lat - dlat, near_lat + dlat, near_lon - dlon, near_lon + dlon),
    ).fetchall()
  except sqlite3.OperationalError:
    return []
  finally:
    conn.close()
  out = []
  seen = set()
  for label, ref, county, zcode, hw, lat, lon in rows:
    dkm = _haversine_m(near_lat, near_lon, float(lat), float(lon)) / 1000.0
    if dkm > max_km:
      continue
    key = (str(label).strip().lower(), round(float(lat), 3), round(float(lon), 3))
    if key in seen:
      continue
    seen.add(key)
    desc = ", ".join(p for p in (label, county, zcode) if p)
    tag_short = str(hw).replace("poi:", "").upper()
    out.append({
      "name": str(label)[:42],
      "label": desc or str(label),
      "lat": float(lat),
      "lon": float(lon),
      "distance_km": round(dkm, 1),
      "tag": tag_short,
      "source": "offline_poi",
    })
  out.sort(key=lambda r: r["distance_km"])
  return out[:limit]
