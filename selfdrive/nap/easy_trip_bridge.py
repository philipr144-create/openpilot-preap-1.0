"""Non-destructive in-process Easy Trip bridge hosted inside existing `nap_mapd`.

Design invariants:
  - ZERO new standing daemons/processes (respects comma 3X 15-16 process cap).
  - ZERO new C++ Params keys (config persists atomically to
    `/data/nap_easy_trip_config.json`, matching `/data/nap_curve_comfort.json`).
  - ZERO behavior change when disabled (default `enabled=False`,
    `voice_intent_enabled=False`, `mode="shadow"`).
  - Disabling Easy Trip cleanly reverts everything back to normal mode:
    resets transient latches, clears voice prompts, and releases
    `/dev/shm/nap_navigation_desire.json` ONLY if Easy Trip owned it.
  - Online OSRM routing (Nominatim + router.project-osrm.org) runs in a
    one-shot background thread when a destination is set and caches the route
    to `/data/nap_easy_trip_route_cache.json` so the entire drive then runs
    100% offline.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import re
import threading
import time
from typing import Any, Callable, Dict, Optional, Tuple
import urllib.parse
import urllib.request

DEFAULT_CONFIG_PATH = Path("/data/nap_easy_trip_config.json")
DEFAULT_ROUTE_CACHE_PATH = Path("/data/nap_easy_trip_route_cache.json")
DEFAULT_NAV_SNAPSHOT_PATH = Path("/dev/shm/nap_navigation_desire.json")
PRESETS_PATH = Path("/data/nap_destination_presets.json")

OSRM_BASE_URL = "https://router.project-osrm.org/route/v1/driving"
NOMINATIM_URL = "https://nominatim.openstreetmap.org/search"
HTTP_TIMEOUT_S = 10.0

_LATLON_RE = re.compile(
  r"^\s*([+-]?\d{1,2}(?:\.\d+)?)\s*[,;\s]\s*([+-]?\d{1,3}(?:\.\d+)?)\s*$"
)


def default_config() -> Dict[str, Any]:
  return {
    "version": 1,
    "enabled": False,
    "voice_intent_enabled": False,
    "speed_assist_enabled": False,
    "mode": "shadow",  # "shadow" | "intent"
    "destination_text": "",
    "destination_lat": None,
    "destination_lon": None,
    "recents": [],
    "prev_nav_maneuvers": None,
    "updated_at": 0.0,
  }


def parse_latlon_query(text: str) -> Optional[Tuple[float, float]]:
  """Parse offline `lat, lon` entry entered on the comma keyboard."""
  m = _LATLON_RE.match(text or "")
  if not m:
    return None
  lat = float(m.group(1))
  lon = float(m.group(2))
  if not (-85.0 <= lat <= 85.0 and -180.0 <= lon <= 180.0):
    return None
  return lat, lon


def _atomic_write_json(path: Path, payload: dict) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
  try:
    tmp.write_text(json.dumps(payload, separators=(",", ":"), allow_nan=False), encoding="utf-8")
    os.replace(tmp, path)
  finally:
    try:
      tmp.unlink(missing_ok=True)
    except OSError:
      pass


def read_config(path: Path = DEFAULT_CONFIG_PATH) -> Dict[str, Any]:
  cfg = default_config()
  try:
    raw = path.read_text(encoding="utf-8")
    if len(raw) > 8192:
      return cfg
    data = json.loads(raw)
    if not isinstance(data, dict):
      return cfg
    cfg["enabled"] = bool(data.get("enabled", False))
    cfg["voice_intent_enabled"] = bool(data.get("voice_intent_enabled", False))
    cfg["speed_assist_enabled"] = bool(data.get("speed_assist_enabled", False))
    mode = str(data.get("mode", "shadow")).strip().lower()
    cfg["mode"] = "intent" if mode == "intent" else "shadow"
    cfg["destination_text"] = str(data.get("destination_text", ""))[:120]
    lat = data.get("destination_lat")
    lon = data.get("destination_lon")
    if isinstance(lat, (int, float)) and isinstance(lon, (int, float)) and math.isfinite(lat) and math.isfinite(lon):
      if -85.0 <= lat <= 85.0 and -180.0 <= lon <= 180.0:
        cfg["destination_lat"] = float(lat)
        cfg["destination_lon"] = float(lon)
    ts = data.get("updated_at")
    if isinstance(ts, (int, float)) and math.isfinite(ts):
      cfg["updated_at"] = float(ts)
    recs = data.get("recents")
    if isinstance(recs, list):
      clean_recs = []
      for item in recs[:5]:
        if isinstance(item, dict) and item.get("name"):
          r_lat, r_lon = item.get("lat"), item.get("lon")
          if isinstance(r_lat, (int, float)) and isinstance(r_lon, (int, float)) and math.isfinite(r_lat) and math.isfinite(r_lon):
            clean_recs.append({
              "name": str(item["name"])[:48],
              "label": str(item.get("label") or item["name"])[:96],
              "lat": float(r_lat),
              "lon": float(r_lon),
            })
      cfg["recents"] = clean_recs
    pnm = data.get("prev_nav_maneuvers")
    if isinstance(pnm, bool):
      cfg["prev_nav_maneuvers"] = pnm
  except (OSError, ValueError, TypeError):
    pass
  return cfg


def write_config(updates: Dict[str, Any], path: Path = DEFAULT_CONFIG_PATH) -> Dict[str, Any]:
  cfg = read_config(path)
  if "enabled" in updates:
    cfg["enabled"] = bool(updates["enabled"])
  if "voice_intent_enabled" in updates:
    cfg["voice_intent_enabled"] = bool(updates["voice_intent_enabled"])
  if "speed_assist_enabled" in updates:
    cfg["speed_assist_enabled"] = bool(updates["speed_assist_enabled"])
  if "mode" in updates:
    cfg["mode"] = "intent" if str(updates["mode"]).strip().lower() == "intent" else "shadow"
  if "destination_text" in updates:
    text = str(updates["destination_text"] or "").strip()[:120]
    cfg["destination_text"] = text
    coords = parse_latlon_query(text)
    if coords is not None:
      cfg["destination_lat"], cfg["destination_lon"] = coords
    elif not text:
      cfg["destination_lat"] = None
      cfg["destination_lon"] = None
    else:
      # Clear stale coordinates until the new address is geocoded
      cfg["destination_lat"] = None
      cfg["destination_lon"] = None
  if "destination_lat" in updates and "destination_lon" in updates:
    lat, lon = updates["destination_lat"], updates["destination_lon"]
    if lat is None or lon is None:
      cfg["destination_lat"] = None
      cfg["destination_lon"] = None
    elif -85.0 <= float(lat) <= 85.0 and -180.0 <= float(lon) <= 180.0:
      cfg["destination_lat"] = float(lat)
      cfg["destination_lon"] = float(lon)
  if "recents" in updates and isinstance(updates["recents"], list):
    cfg["recents"] = list(updates["recents"])[:5]
  if "prev_nav_maneuvers" in updates:
    v = updates["prev_nav_maneuvers"]
    cfg["prev_nav_maneuvers"] = bool(v) if isinstance(v, bool) else None
  cfg["updated_at"] = time.time()

  path.parent.mkdir(parents=True, exist_ok=True)
  tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
  try:
    tmp.write_text(json.dumps(cfg, indent=2, allow_nan=False), encoding="utf-8")
    os.replace(tmp, path)
  finally:
    try:
      tmp.unlink(missing_ok=True)
    except OSError:
      pass
  return cfg


def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  p1, p2 = math.radians(lat1), math.radians(lat2)
  dp, dl = math.radians(lat2 - lat1), math.radians(lon2 - lon1)
  a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
  return 2.0 * 6371000.0 * math.asin(min(1.0, math.sqrt(a)))


def _project_onto_polyline(
  lat: float,
  lon: float,
  polyline: list,
  prev_progress_m: Optional[float] = None,
) -> Optional[Tuple[float, float]]:
  """Return `(route_progress_m, cross_track_m)` against `(lat, lon)` polyline.

  When `prev_progress_m` is given, prefers a matching segment within [-40, +200] m
  to avoid jumping across overlapping roads, loops, or parallel streets.
  """
  if len(polyline) < 2:
    return None
  best_xt = float("inf")
  best_prog = 0.0
  local_xt = float("inf")
  local_prog = 0.0
  cum = 0.0
  cos_lat = math.cos(math.radians(lat))
  for i in range(len(polyline) - 1):
    lat1, lon1 = polyline[i]
    lat2, lon2 = polyline[i + 1]
    ax = math.radians(lon1 - lon) * 6371000.0 * cos_lat
    ay = math.radians(lat1 - lat) * 6371000.0
    bx = math.radians(lon2 - lon) * 6371000.0 * cos_lat
    by = math.radians(lat2 - lat) * 6371000.0
    vx, vy = bx - ax, by - ay
    vv = vx * vx + vy * vy
    seg_d = math.sqrt(vv)
    if vv < 1e-6:
      t, xt = 0.0, math.hypot(ax, ay)
    else:
      t = max(0.0, min(1.0, -(ax * vx + ay * vy) / vv))
      xt = math.hypot(ax + t * vx, ay + t * vy)
    prog = cum + t * seg_d
    if xt < best_xt:
      best_xt = xt
      best_prog = prog
    if prev_progress_m is not None and (prev_progress_m - 40.0) <= prog <= (prev_progress_m + 200.0):
      if xt < local_xt:
        local_xt = xt
        local_prog = prog
    cum += seg_d
  if not math.isfinite(best_xt):
    return None
  if prev_progress_m is not None and math.isfinite(local_xt) and local_xt <= 35.0 and local_xt <= (best_xt + 15.0):
    return local_prog, local_xt
  return best_prog, best_xt


def _polyline_from_osrm(osrm_route: dict) -> list:
  geom = osrm_route.get("geometry")
  if isinstance(geom, dict) and isinstance(geom.get("coordinates"), list):
    out = []
    for c in geom["coordinates"]:
      if isinstance(c, (list, tuple)) and len(c) >= 2:
        lon, lat = float(c[0]), float(c[1])
        if -85.0 <= lat <= 85.0 and -180.0 <= lon <= 180.0:
          out.append((lat, lon))
    return out
  return []


def fetch_online_osrm_route(
  origin_lat: float,
  origin_lon: float,
  dest_text: str,
  dest_lat: Optional[float] = None,
  dest_lon: Optional[float] = None,
  timeout_s: float = HTTP_TIMEOUT_S,
) -> Tuple[dict, float, float, str]:
  """Geocode (if needed) and fetch an OSRM driving route with full steps.

  Returns `(osrm_route_dict, dest_lat, dest_lon, display_name)`.
  """
  headers = {"User-Agent": "NAP-EasyTrip/1.0 (openpilot Pre-AP)"}
  label = dest_text.strip()
  if dest_lat is None or dest_lon is None:
    parsed = parse_latlon_query(label)
    if parsed is not None:
      dest_lat, dest_lon = parsed
    else:
      # Bias Nominatim around current location so local Missouri streets resolve first.
      params = urllib.parse.urlencode({
        "q": label,
        "format": "json",
        "limit": "1",
        "viewbox": f"{origin_lon - 1.5},{origin_lat + 1.5},{origin_lon + 1.5},{origin_lat - 1.5}",
      })
      req = urllib.request.Request(f"{NOMINATIM_URL}?{params}", headers=headers)
      with urllib.request.urlopen(req, timeout=timeout_s) as resp:
        rows = json.loads(resp.read().decode("utf-8"))
      if not rows:
        raise ValueError(f"Address not found: {label}")
      dest_lat = float(rows[0]["lat"])
      dest_lon = float(rows[0]["lon"])
      label = str(rows[0].get("display_name") or label).split(",", 1)[0][:60]

  url = (
    f"{OSRM_BASE_URL}/{origin_lon:.6f},{origin_lat:.6f};{dest_lon:.6f},{dest_lat:.6f}"
    "?overview=full&geometries=geojson&steps=true"
  )
  req = urllib.request.Request(url, headers=headers)
  with urllib.request.urlopen(req, timeout=timeout_s) as resp:
    data = json.loads(resp.read().decode("utf-8"))
  routes = data.get("routes") or []
  if data.get("code") != "Ok" or not routes:
    raise ValueError(f"OSRM routing failed: {data.get('code')}")
  return routes[0], dest_lat, dest_lon, label


def record_recent(
  name: str,
  label: str,
  lat: float,
  lon: float,
  path: Path = DEFAULT_CONFIG_PATH,
) -> Dict[str, Any]:
  """Save destination to top of the 5-item recents list in `nap_easy_trip_config.json`."""
  cfg = read_config(path)
  entry = {"name": str(name)[:48], "label": str(label)[:96], "lat": float(lat), "lon": float(lon)}
  recs = [r for r in cfg.get("recents", []) if r.get("label") != entry["label"] and not (abs(r.get("lat", 999) - entry["lat"]) < 1e-4 and abs(r.get("lon", 999) - entry["lon"]) < 1e-4)]
  recs.insert(0, entry)
  return write_config(
    {
      "enabled": True,
      "destination_text": entry["name"],
      "destination_lat": entry["lat"],
      "destination_lon": entry["lon"],
      "recents": recs[:5],
    },
    path=path,
  )


def search_destinations(
  query: str,
  near_lat: Optional[float] = None,
  near_lon: Optional[float] = None,
  *,
  geocode_db: Path = Path("/data/nap_maps/missouri_geocode.sqlite3"),
  limit: int = 5,
  allow_online: bool = True,
) -> Tuple[list, str]:
  """Return `(results, source)` for the on-device Easy Trip pick-list.

  Checks `lat, lon` -> offline FTS5 Missouri streets+POIs+ZIPs -> online Nominatim.
  """
  q = (query or "").strip()
  if not q:
    return [], "empty"
  coords = parse_latlon_query(q)
  if coords is not None:
    return [{
      "name": f"{coords[0]:.4f}, {coords[1]:.4f}",
      "label": f"Coordinates ({coords[0]:.5f}, {coords[1]:.5f})",
      "lat": coords[0],
      "lon": coords[1],
      "distance_km": round(_haversine_m(near_lat, near_lon, coords[0], coords[1]) / 1000.0, 1) if (near_lat is not None and near_lon is not None) else None,
      "source": "offline_coords",
    }], "offline_coords"
  preset_hits = []
  try:
    ql = q.lower().replace("saint ", "st ").strip()
    pdata = json.loads(Path("/data/nap_destination_presets.json").read_text(encoding="utf-8"))
    for pr in (pdata.get("presets") or []):
      pname = str(pr.get("name") or "").strip()
      plabel = str(pr.get("label") or "").strip()
      loc = pr.get("location")
      if not (isinstance(loc, (list, tuple)) and len(loc) == 2):
        continue
      pl_low = f"{pname} {plabel}".lower().replace("saint ", "st ")
      if ql in pl_low or pname.lower().replace("saint ", "st ") == ql:
        plat, plon = float(loc[1]), float(loc[0])
        dkm = round(_haversine_m(near_lat, near_lon, plat, plon) / 1000.0, 1) if (near_lat is not None and near_lon is not None) else None
        preset_hits.append({
          "name": pname,
          "label": plabel,
          "lat": plat,
          "lon": plon,
          "distance_km": dkm,
          "tag": "PRESET",
          "source": "preset",
        })
  except Exception:
    pass
  try:
    from openpilot.selfdrive.nap.offline_router import geocode_offline
    hits = geocode_offline(q, near_lat=near_lat, near_lon=near_lon, geocode_db=geocode_db, limit=max(limit * 3, 12))
    preset_hits.sort(key=lambda x: 0 if x["name"].lower().replace("saint ", "st ") == ql else 1)
    out_hits = list(preset_hits)
    if hits:
      if near_lat is not None and near_lon is not None:
        hits = sorted(hits, key=lambda h: (0 if h.get("is_poi") and q.lower() in str(h.get("label", "")).lower() else 1, float(h.get("distance_km") or 9999.0)))
      for h in hits:
        if len(out_hits) >= limit:
          break
        if any(abs(x["lat"] - h["lat"]) < 2e-4 and abs(x["lon"] - h["lon"]) < 2e-4 for x in out_hits):
          continue
        out_hits.append({
          "name": h["label"],
          "label": h["display_name"],
          "lat": h["lat"],
          "lon": h["lon"],
          "distance_km": round(h["distance_km"], 1) if (near_lat is not None and near_lon is not None) else None,
          "source": "offline_poi" if h.get("is_poi") else "offline_street",
        })
    if out_hits:
      return out_hits[:limit], "preset" if (preset_hits and len(out_hits) == len(preset_hits)) else "offline"
  except Exception:
    pass
  if not allow_online:
    return [], "offline_no_match"
  try:
    params = {"q": q, "format": "json", "limit": str(limit)}
    if near_lat is not None and near_lon is not None:
      params["viewbox"] = f"{near_lon - 1.5},{near_lat + 1.5},{near_lon + 1.5},{near_lat - 1.5}"
    req = urllib.request.Request(
      f"{NOMINATIM_URL}?{urllib.parse.urlencode(params)}",
      headers={"User-Agent": "NAP-EasyTrip/1.0 (openpilot Pre-AP)"},
    )
    with urllib.request.urlopen(req, timeout=6.0) as resp:
      rows = json.loads(resp.read().decode("utf-8"))
    out = []
    for row in rows[:limit]:
      rlat, rlon = float(row["lat"]), float(row["lon"])
      disp = str(row.get("display_name") or q)
      out.append({
        "name": disp.split(",", 1)[0][:48],
        "label": disp[:96],
        "lat": rlat,
        "lon": rlon,
        "distance_km": round(_haversine_m(near_lat, near_lon, rlat, rlon) / 1000.0, 1) if (near_lat is not None and near_lon is not None) else None,
        "source": "online",
      })
    return out, "online" if out else "online_no_match"
  except Exception:
    return [], "offline_no_internet"


def fetch_route_offline_first(
  origin_lat: float,
  origin_lon: float,
  dest_text: str,
  dest_lat: Optional[float] = None,
  dest_lon: Optional[float] = None,
  timeout_s: float = HTTP_TIMEOUT_S,
  osm_db: Path = Path("/data/nap_maps/missouri.sqlite3"),
  geocode_db: Path = Path("/data/nap_maps/missouri_geocode.sqlite3"),
  heading_deg: Optional[float] = None,
) -> Tuple[dict, float, float, str]:
  """Offline-first geocoding + routing from `missouri.sqlite3`, with online fallback.

  Returns `(osrm_route_dict, dest_lat, dest_lon, display_name)`.
  """
  label = dest_text.strip()
  # 1. Resolve destination offline first (lat/lon -> offline FTS5 Missouri geocoder)
  if dest_lat is None or dest_lon is None:
    parsed = parse_latlon_query(label)
    if parsed is not None:
      dest_lat, dest_lon = parsed
    else:
      try:
        from openpilot.selfdrive.nap.offline_router import geocode_offline
        hits = geocode_offline(label, near_lat=origin_lat, near_lon=origin_lon, geocode_db=geocode_db, limit=1)
        if hits:
          dest_lat = float(hits[0]["lat"])
          dest_lon = float(hits[0]["lon"])
          label = str(hits[0]["display_name"])[:60]
      except Exception:
        pass

  # 2. Try 100% offline A* routing straight from missouri.sqlite3
  if dest_lat is not None and dest_lon is not None and osm_db.is_file():
    try:
      from openpilot.selfdrive.nap.offline_router import route_offline
      route = route_offline(origin_lat, origin_lon, dest_lat, dest_lon, osm_db=osm_db, timeout_s=4.0, heading_deg=heading_deg)
      return route, dest_lat, dest_lon, label
    except Exception:
      pass

  # 3. Online fallback (Nominatim geocoding + public OSRM) only if offline couldn't resolve/route
  return fetch_online_osrm_route(origin_lat, origin_lon, dest_text, dest_lat, dest_lon, timeout_s=timeout_s)


class EasyTripBridge:
  """Additive, fail-closed Easy Trip, DR pose, offline-first router, & nav-intent bridge."""

  def __init__(
    self,
    config_path: Path = DEFAULT_CONFIG_PATH,
    route_cache_path: Path = DEFAULT_ROUTE_CACHE_PATH,
    nav_snapshot_path: Path = DEFAULT_NAV_SNAPSHOT_PATH,
    map_dir: Path = Path("/data/nap_maps"),
    route_fetcher: Optional[Callable[..., Tuple[dict, float, float, str]]] = None,
  ):
    self.config_path = Path(config_path)
    self.route_cache_path = Path(route_cache_path)
    self.nav_snapshot_path = Path(nav_snapshot_path)
    self.map_dir = Path(map_dir)
    self._route_fetcher = route_fetcher or fetch_route_offline_first
    self._cfg_mtime: float = -1.0
    self._cfg: Dict[str, Any] = default_config()
    self._last_fix_mono: float = -1.0
    self._voice_seq: int = 0
    self._last_voice_prompt: str = ""
    self._held_voice_prompt: str = ""
    self._voice_hold_until: float = -1e9
    self._last_good_rm: Optional[dict] = None
    self._last_good_rm_mono: float = -1e9
    self._inactive_since_mono: Optional[float] = None
    self._route_gen: int = 0
    self._off_route_since: Optional[float] = None
    self._last_reroute_mono: float = -1e9
    self._last_moving_hdg_err: float = 0.0
    self._last_route_ambig: bool = True
    self._last_se_voice_seq: int = 0
    self._last_exit_blindspot_key = None
    self._last_move_right_key = None
    self._speed_engine_info: Optional[dict] = None
    self._owns_nav_snapshot: bool = False
    self._route_lock = threading.Lock()
    self._fetching_route: bool = False
    self._requested_dest_key: Optional[str] = None
    self._active_dest_key: Optional[str] = None
    self._route_status: str = "idle"
    self._route_error: str = ""
    self._route_polyline: list = []
    self._pending_route: Optional[Tuple[str, str, dict, float, float]] = None
    self._last_route_prog_m: Optional[float] = None
    self._in_turn_or_arrive: bool = False
    self._route_fail_key: Optional[str] = None
    self._route_fail_count: int = 0
    self._route_retry_after_mono: float = -1e9
    self._route_fail_origin: Optional[Tuple[float, float]] = None
    self._dest_epoch: int = 0
    self.localizer = None
    self.easy_trip = None
    self.preflight: Dict[str, Any] = {}
    self._init_engine()

  def _init_engine(self) -> None:
    try:
      from openpilot.selfdrive.nap.noo_engine.dr_localizer import WheelYawFusionLocalizer
      from openpilot.selfdrive.nap.noo_engine.easy_trip_feature import (
        EasyTripFeature,
        EasyTripMode,
        preflight_check,
      )
      self.localizer = WheelYawFusionLocalizer()
      self.easy_trip = EasyTripFeature(
        mode=EasyTripMode.ANNOUNCE_ONLY,
        enabled=False,
        voice_intent_enabled=False,
      )
      self.preflight = preflight_check(map_dir=self.map_dir)
    except Exception as exc:
      self.localizer = None
      self.easy_trip = None
      self.preflight = {"ok": False, "warnings": [f"easy_trip_init_error: {exc}"]}

  def _dest_key(self, cfg: Dict[str, Any]) -> str:
    text = (cfg.get("destination_text") or "").strip()
    lat, lon = cfg.get("destination_lat"), cfg.get("destination_lon")
    if text and lat is not None and lon is not None:
      return f"{text}@{float(lat):.5f},{float(lon):.5f}"
    if text:
      return text
    if lat is not None and lon is not None:
      return f"{float(lat):.5f},{float(lon):.5f}"
    return ""

  def _release_nav_snapshot(self, now_mono: float, reason: str) -> None:
    """Release `/dev/shm/nap_navigation_desire.json` if Easy Trip owns it OR disk holds an `et-*` snapshot."""
    owns = self._owns_nav_snapshot
    if not owns and self.nav_snapshot_path.is_file():
      try:
        cur = json.loads(self.nav_snapshot_path.read_text(encoding="utf-8"))
        if isinstance(cur, dict) and str(cur.get("route_id") or "").startswith("et-"):
          owns = True
      except (OSError, ValueError, TypeError):
        pass
    if not owns:
      return
    self._owns_nav_snapshot = False
    try:
      _atomic_write_json(
        self.nav_snapshot_path,
        {
          "enabled": False,
          "route_active": False,
          "route_state": "inactive",
          "received_mono": now_mono,
          "expires_mono": now_mono + 2.5,
          "pause_reason": reason,
        },
      )
    except OSError:
      pass

  def _pause_nav_snapshot(self, now_mono: float, reason: str) -> None:
    """Pause guidance while keeping Easy Trip enabled=True (prevents fake 'Navigation influence is off' flaps)."""
    try:
      _atomic_write_json(
        self.nav_snapshot_path,
        {
          "version": 4,
          "enabled": True,
          "route_active": False,
          "route_state": "inactive",
          "received_mono": round(now_mono, 3),
          "expires_mono": round(now_mono + 2.5, 3),
          "pause_reason": reason[:120],
        },
      )
      self._owns_nav_snapshot = True
    except OSError:
      pass

  def _publish_nav_snapshot(
    self,
    *,
    now_mono: float,
    status: Dict[str, Any],
    fused_dr: Optional[dict],
    road_match: Optional[dict],
    dest_distance_m: Optional[float] = None,
  ) -> None:
    """Publish v4 nav snapshot matching `navigation_desire.read_navigation()`."""
    if not self._cfg["enabled"] or self._cfg["mode"] != "intent":
      self._inactive_since_mono = None
      self._release_nav_snapshot(now_mono, "Easy Trip not in intent mode")
      return
    if self.easy_trip is None or self.easy_trip.active_route is None:
      self._inactive_since_mono = None
      self._release_nav_snapshot(now_mono, "No active Easy Trip route")
      return
    if not status.get("active"):
      if self._inactive_since_mono is None:
        self._inactive_since_mono = now_mono
      if (now_mono - self._inactive_since_mono) >= 2.0:
        self._pause_nav_snapshot(now_mono, "Waiting for route lock")
      return
    self._inactive_since_mono = None
    step_type = str(status.get("step_type") or "").strip()
    if not step_type or status.get("off_route"):
      if (not status.get("off_route") and self.easy_trip.active_route.steps
          and self.easy_trip.active_route.steps[-1].maneuver_type == "arrive"
          and isinstance(dest_distance_m, (int, float)) and dest_distance_m <= 200.0):
        step_type = "arrive"
        status = dict(status, step_modifier="straight", distance_m=dest_distance_m, hud_banner="Arrive at destination")
      else:
        self._pause_nav_snapshot(now_mono, "Rerouting / waiting for route lock")
        return
    rm = road_match or {}
    fdr = fused_dr or {}
    raw_dist = status.get("distance_m")
    dist = float(raw_dist) if isinstance(raw_dist, (int, float)) and math.isfinite(raw_dist) else 999.0
    raw_mod = str(status.get("step_modifier") or "").strip().lower()
    norm_mod = raw_mod  # Preserve sharp left/sharp right for 8 mph turn recognition
    primary_text = str(status.get("hud_banner") or f"{step_type.title()} {norm_mod}".strip())[:64]
    # Use brief DR bridge for gps_age_s when actively fused (strictly fails if GNSS dead >2.5 s).
    raw_gps_age = float(fdr.get("time_since_gnss_s") or 0.0)
    if raw_gps_age > 2.5:
      pub_gps_age = raw_gps_age
    else:
      # Actively DR-fused pose stays fresh across 2 Hz ticks (avoids 0.15 s sawtooth against 1.5 s gate).
      src_age = float(fdr.get("source_age_s") or 0.0)
      pub_gps_age = min(0.55, max(0.0, src_age))
    # Decouple Easy Trip position ambiguity from nap_mapd's 300 m curve-speed lookahead flag.
    proj_valid = bool(rm.get("valid", False))
    path_ambig = bool(self._last_route_ambig)
    hdg_err = rm.get("heading_error_deg")
    _spd_snap = float(fdr.get("speed_mps") or 0.0)
    if _spd_snap < 1.5 or hdg_err is None:
      # Car has not rolled: heading has not changed (ignore noisy standstill GPS bearing).
      hdg_err = self._last_moving_hdg_err
    mt_err = rm.get("distance_m")
    if proj_valid and not path_ambig:
      self._last_good_rm = {"heading_error_deg": hdg_err, "distance_m": mt_err}
      self._last_good_rm_mono = now_mono
    elif (self._last_good_rm is not None
          and 0.0 <= (now_mono - self._last_good_rm_mono) <= (2.5 if self._in_turn_or_arrive else 1.2)
          and raw_gps_age <= 2.5):
      proj_valid = True
      path_ambig = False
      hdg_err = self._last_good_rm["heading_error_deg"]
      mt_err = self._last_good_rm["distance_m"]

    payload = {
      "version": 4,
      "enabled": True,
      "route_active": True,
      "route_state": "active",
      "route_id": str(status.get("route_id") or self.easy_trip.active_route.route_id)[:40],
      "maneuver_id": str(status.get("step_maneuver_id") or "0")[:40],
      "received_mono": round(now_mono, 3),
      "expires_mono": round(now_mono + 2.5, 3),
      "maneuver": {
        "type": step_type,
        "modifier": norm_mod,
        "distance_m": round(max(0.0, dist), 1),
        "primary_text": primary_text,
      },
      "position_quality": {
        "projection_valid": proj_valid,
        "path_ambiguous": path_ambig,
        "heading_error_deg": float(hdg_err if hdg_err is not None else 999.0),
        "match_error_m": float(mt_err if mt_err is not None else 999.0),
        "gps_accuracy_m": max(1.0, float(fdr.get("sigma_pos_m") or 6.0)),
        "gps_age_s": round(pub_gps_age, 3),
      },
    }
    # Forward expected turn angle when available from active route step.
    if self.easy_trip.active_route is not None:
      mid = str(status.get("step_maneuver_id") or "")
      for st in self.easy_trip.active_route.steps:
        if st.maneuver_id == mid:
          if st.branch_bearing_diff_deg is not None:
            payload["turn_context"] = {"expected_angle_deg": round(float(st.branch_bearing_diff_deg), 1), "used_for_steering": False}
          break
    blob = json.dumps(payload, separators=(",", ":"), allow_nan=False)
    if len(blob) <= 2048:
      try:
        _atomic_write_json(self.nav_snapshot_path, payload)
        self._owns_nav_snapshot = True
      except OSError:
        pass

  def _load_cached_route(self, dest_key: str, origin_lat: Optional[float] = None, origin_lon: Optional[float] = None) -> bool:
    if self.easy_trip is None or not dest_key:
      return False
    try:
      data = json.loads(self.route_cache_path.read_text(encoding="utf-8"))
      _raw_dk = str(data.get("dest_key") or "")
      _dk_base = dest_key.split("@", 1)[0]
      _dk_match = (_raw_dk == dest_key) or (
        "@" in dest_key and "@" not in _raw_dk and _raw_dk == _dk_base
        and isinstance(data.get("dest_lat"), (int, float)) and isinstance(data.get("dest_lon"), (int, float))
        and _haversine_m(float(data["dest_lat"]), float(data["dest_lon"]), float(dest_key.split("@", 1)[1].split(",")[0]), float(dest_key.split("@", 1)[1].split(",")[1])) <= 35.0
      )
      if _dk_match and isinstance(data.get("osrm_route"), dict):
        poly = _polyline_from_osrm(data["osrm_route"])
        # Reject stale cached routes from a different starting point (>250 m away!)
        if origin_lat is not None and origin_lon is not None and len(poly) >= 2:
          prog_xt = _project_onto_polyline(float(origin_lat), float(origin_lon), poly)
          if prog_xt is None or prog_xt[1] > 250.0:
            return False
        self._route_gen += 1
        route_id = f"et-{abs(hash(dest_key)) % 100000}-{self._route_gen}"
        label = str(data.get("label") or dest_key)[:60]
        self.easy_trip.start_osrm_route(route_id, label, data["osrm_route"])
        self._route_polyline = poly
        self._last_route_prog_m = None
        self._active_dest_key = dest_key
        self._requested_dest_key = dest_key
        self._route_fail_key = None
        self._route_fail_count = 0
        self._route_retry_after_mono = -1e9
        self._route_status = "cached_offline_ready"
        self._route_error = ""
        return True
    except (OSError, ValueError, TypeError, KeyError):
      pass
    return False

  def _maybe_start_route_fetch(self, cfg: Dict[str, Any], fused_dr: Optional[dict], *, force: bool = False) -> None:
    if self.easy_trip is None or not cfg["enabled"]:
      return
    dest_key = self._dest_key(cfg)
    if not dest_key:
      self._dest_epoch += 1
      if self._active_dest_key is not None or self.easy_trip.active_route is not None:
        self.easy_trip.cancel_route()
      self._route_polyline = []
      self._last_route_prog_m = None
      self._active_dest_key = None
      self._requested_dest_key = None
      self._route_fail_key = None
      self._route_fail_count = 0
      self._route_retry_after_mono = -1e9
      self._route_fail_origin = None
      self._route_status = "no_destination"
      self._route_error = ""
      return
    now_mono = time.monotonic()
    # Immediately drop the old route whenever destination changes so stale turns
    # can never fire toward the previous address if replacement routing fails.
    if self._active_dest_key is not None and dest_key != self._active_dest_key:
      self._dest_epoch += 1
      self.easy_trip.cancel_route()
      self._route_polyline = []
      self._last_route_prog_m = None
      self._active_dest_key = None
      self._release_nav_snapshot(now_mono, "Destination changed; calculating new route")
    if self._route_fail_key is not None and dest_key != self._route_fail_key:
      self._route_fail_key = None
      self._route_fail_count = 0
      self._route_retry_after_mono = -1e9
      self._route_fail_origin = None
    if not force:
      if dest_key == self._active_dest_key:
        return
      if dest_key == self._requested_dest_key:
        with self._route_lock:
          _in_flight = self._fetching_route
          _st = self._route_status
        if _in_flight or _st != "route_error":
          return
        _moved_m = 0.0
        if (fused_dr is not None and fused_dr.get("lat") is not None and fused_dr.get("lon") is not None
            and self._route_fail_origin is not None):
          _moved_m = _haversine_m(float(fused_dr["lat"]), float(fused_dr["lon"]), self._route_fail_origin[0], self._route_fail_origin[1])
        if _moved_m < 50.0 and (self._route_fail_count >= 5 or now_mono < self._route_retry_after_mono):
          return
      _o_lat = fused_dr.get('lat') if isinstance(fused_dr, dict) else None
      _o_lon = fused_dr.get('lon') if isinstance(fused_dr, dict) else None
      if self._load_cached_route(dest_key, _o_lat, _o_lon):
        return
    if fused_dr is None or fused_dr.get("lat") is None or fused_dr.get("lon") is None:
      self._route_status = "waiting_for_gps"
      return
    with self._route_lock:
      if self._fetching_route:
        return
      self._fetching_route = True
      self._requested_dest_key = dest_key
      self._route_status = "fetching_osrm"
      self._route_error = ""

    o_lat, o_lon = float(fused_dr["lat"]), float(fused_dr["lon"])
    _spd_h = float(fused_dr.get("speed_mps") or 0.0)
    o_hdg = float(fused_dr["heading_deg"]) if (_spd_h >= 1.5 and isinstance(fused_dr.get("heading_deg"), (int, float)) and math.isfinite(fused_dr["heading_deg"])) else None
    d_text = str(cfg.get("destination_text") or "")
    d_lat, d_lon = cfg.get("destination_lat"), cfg.get("destination_lon")
    my_epoch = self._dest_epoch

    def worker() -> None:
      try:
        try:
          osrm_route, r_lat, r_lon, label = self._route_fetcher(o_lat, o_lon, d_text, d_lat, d_lon, heading_deg=o_hdg)
        except TypeError:
          osrm_route, r_lat, r_lon, label = self._route_fetcher(o_lat, o_lon, d_text, d_lat, d_lon)
        # Never resurrect a stale route cache if destination was cleared or changed in flight!
        cur_cfg = read_config(self.config_path)
        cur_key = self._dest_key(cur_cfg)
        if my_epoch != self._dest_epoch or not cur_cfg.get("enabled") or cur_key != dest_key:
          return
        try:
          _atomic_write_json(
            self.route_cache_path,
            {
              "dest_key": dest_key,
              "label": label,
              "dest_lat": r_lat,
              "dest_lon": r_lon,
              "fetched_at": time.time(),
              "osrm_route": osrm_route,
            },
          )
        except OSError:
          pass
        with self._route_lock:
          if my_epoch != self._dest_epoch:
            return
          self._pending_route = (dest_key, label, osrm_route, r_lat, r_lon)
          self._route_fail_key = None
          self._route_fail_count = 0
          self._route_retry_after_mono = -1e9
          self._route_fail_origin = None
          self._route_status = "route_ready"
          self._route_error = ""
      except Exception as exc:
        with self._route_lock:
          if my_epoch != self._dest_epoch:
            return
          if self._route_fail_key == dest_key:
            self._route_fail_count += 1
          else:
            self._route_fail_key = dest_key
            self._route_fail_count = 1
          _backoff = (5.0, 15.0, 30.0, 30.0, 30.0)[min(4, self._route_fail_count - 1)]
          self._route_retry_after_mono = time.monotonic() + _backoff
          self._route_fail_origin = (o_lat, o_lon)
          self._route_status = "route_error"
          self._route_error = str(exc)[:120]
      finally:
        with self._route_lock:
          self._fetching_route = False

    threading.Thread(target=worker, name="nap_osrm_fetch", daemon=True).start()

  def _consume_pending_route(self) -> None:
    pending = None
    with self._route_lock:
      if self._pending_route is not None:
        pending = self._pending_route
        self._pending_route = None
    if pending is None or self.easy_trip is None or not self._cfg["enabled"]:
      return
    dest_key, label, osrm_route, r_lat, r_lon = pending
    if dest_key != self._dest_key(self._cfg):
      return
    try:
      self._route_gen += 1
      route_id = f"et-{abs(hash(dest_key)) % 100000}-{self._route_gen}"
      self.easy_trip.start_osrm_route(route_id, label, osrm_route)
      self._route_polyline = _polyline_from_osrm(osrm_route)
      self._last_route_prog_m = None
      self._active_dest_key = dest_key
      self._route_fail_key = None
      self._route_fail_count = 0
      self._route_retry_after_mono = -1e9
      self._route_fail_origin = None
      self._route_status = "active"
      self._route_error = ""
      if self._cfg.get("destination_lat") is None or self._cfg.get("destination_lon") is None:
        self._cfg["destination_lat"] = r_lat
        self._cfg["destination_lon"] = r_lon
    except Exception as exc:
      self._route_status = "route_error"
      self._route_error = str(exc)[:120]

  def _refresh_config(self) -> Dict[str, Any]:
    try:
      mtime = self.config_path.stat().st_mtime
    except OSError:
      if self._cfg_mtime != -2.0:
        self._cfg = default_config()
        self._cfg_mtime = -2.0
        self._sync_feature_config()
      return self._cfg
    if mtime != self._cfg_mtime:
      self._cfg = read_config(self.config_path)
      self._cfg_mtime = mtime
      self._sync_feature_config()
    return self._cfg

  def _sync_feature_config(self) -> None:
    if self.easy_trip is None:
      return
    from openpilot.selfdrive.nap.noo_engine.easy_trip_feature import EasyTripMode
    was_enabled = self.easy_trip.enabled
    now_enabled = self._cfg["enabled"]
    self.easy_trip.set_enabled(now_enabled)
    self.easy_trip.set_voice_intent_enabled(self._cfg["voice_intent_enabled"])
    target_mode = (
      EasyTripMode.INTENT_MODE
      if self._cfg["mode"] == "intent"
      else EasyTripMode.ANNOUNCE_ONLY
    )
    was_intent = (self.easy_trip.mode == EasyTripMode.INTENT_MODE)
    if self.easy_trip.mode != target_mode:
      self.easy_trip.set_mode(target_mode)
    if (was_intent and target_mode != EasyTripMode.INTENT_MODE) or (was_enabled and not now_enabled):
      self._release_nav_snapshot(time.monotonic(), "Easy Trip switched to shadow/off")
    if (was_enabled and not now_enabled) or not self._dest_key(self._cfg):
      # Complete revert back to normal mode or immediate clear when dest emptied!
      self._dest_epoch += 1
      self.easy_trip.cancel_route()
      self._release_nav_snapshot(time.monotonic(), "Destination cleared or Easy Trip disabled")
      self._route_polyline = []
      self._last_route_prog_m = None
      self._in_turn_or_arrive = False
      self._active_dest_key = None
      self._requested_dest_key = None
      self._route_fail_key = None
      self._route_fail_count = 0
      self._route_retry_after_mono = -1e9
      self._route_fail_origin = None
      self._last_voice_prompt = ""
      self._held_voice_prompt = ""
      self._voice_hold_until = -1e9
      self._last_good_rm = None
      self._route_status = "disabled"
      self._route_error = ""
      self._release_nav_snapshot(time.monotonic(), "Easy Trip disabled")
    self._sync_nav_maneuvers_param(now_enabled and self._cfg["mode"] == "intent")
    try:
      from openpilot.selfdrive.nap.noo_engine.easy_trip_feature import preflight_check
      self.preflight = preflight_check(map_dir=self.map_dir)
    except Exception:
      pass


  def _build_assistant_authority(self, now_mono: float, cfg: Dict[str, Any], status: Dict[str, Any]) -> Dict[str, Any]:
    """Single truthful view of Easy Trip -> modeld -> 0x45 blinker -> controlsd -> long authority."""
    enabled = bool(cfg.get("enabled"))
    intent_mode = cfg.get("mode") == "intent"
    nav_man = False
    city_on = False
    exit_on = False
    try:
      from openpilot.common.params import Params
      _p = Params()
      nav_man = bool(_p.get_bool("NAPNavigationManeuvers"))
      city_on = bool(_p.get_bool("NAPCityTurns"))
      exit_on = bool(_p.get_bool("NAPHighwayExitAssist"))
    except Exception:
      pass

    dec = {}
    sig = {}
    for path, target in (
      ("/dev/shm/nap_navigation_decision.json", dec),
      ("/dev/shm/nap_navigation_signal_status.json", sig),
    ):
      try:
        with open(path, encoding="utf-8") as _f:
          _raw = _f.read(4097)
        if len(_raw) <= 4096:
          _d = json.loads(_raw)
          if isinstance(_d, dict):
            target.update(_d)
      except (OSError, ValueError, TypeError):
        pass

    dec_fresh = isinstance(dec.get("received_mono"), (int, float)) and 0.0 <= (now_mono - float(dec["received_mono"])) <= 1.2
    sig_fresh = isinstance(sig.get("time"), (int, float)) and 0.0 <= (now_mono - float(sig["time"])) <= 1.0
    nt = dec.get("navigation_turn") if (dec_fresh and isinstance(dec.get("navigation_turn"), dict)) else {}
    nt_req = nt.get("request") if isinstance(nt.get("request"), dict) else {}
    nt_life = nt.get("lifecycle") if isinstance(nt.get("lifecycle"), dict) else {}
    exit_seq = dec.get("exit_sequence") if (dec_fresh and isinstance(dec.get("exit_sequence"), dict)) else {}

    blinker_active = bool(sig_fresh and sig.get("active") is True)
    lamp_verified = bool(nt_req.get("signal_verified") is True)
    turn_phase = str(nt_life.get("phase") or exit_seq.get("phase") or status.get("phase") or "IDLE")
    speed_state = str((self._speed_engine_info or {}).get("state") or "CRUISE")
    can_blink = bool(enabled and intent_mode and nav_man)
    can_city_turn = bool(can_blink and city_on)
    can_exit = bool(can_blink and exit_on)
    dec_reason = str(dec.get("reason") or "") if dec_fresh else ""

    if not enabled:
      state, reason = "OFF", "Easy Trip disabled"
    elif not intent_mode:
      state, reason = "SHADOW", "Shadow mode (no auto blinker/turn)"
    elif not nav_man:
      state, reason = "WAITING_PARAM", "NAPNavigationManeuvers OFF"
    elif not status.get("active"):
      state, reason = "WAIT_ROUTE", "No active route"
    elif status.get("step_type") == "arrive" and float(status.get("distance_m") or 999.0) <= 200.0 and not status.get("moving", True):
      state, reason = "ARRIVING", "Near destination"
    elif dec_fresh and (dec.get("driver_steering_override") is True or "takeover" in dec_reason.lower() or "override" in dec_reason.lower()):
      if status.get("step_type") == "arrive":
        state, reason = "ARMED", "Approaching destination"
      else:
        state, reason = "DRIVER_OVERRIDE", "Driver override cancelled step"
    elif exit_seq.get("phase") in ("ENTER", "COMMIT") and exit_on:
      state, reason = "EXIT_CORRIDOR", "Right exit corridor active"
    elif status.get("step_type") in ("on ramp", "merge") and dec_fresh and dec.get("synthetic_indicator_request") in ("left", "right"):
      state, reason = "ON_RAMP_MERGE", "On-ramp blinker + boost (no auto shift)"
    elif nt_req.get("direction") in (1, 2) and nt_life.get("phase") in ("TURN", "EXIT") and lamp_verified:
      state, reason = "TURN_ACTIVE", f"Nav {('left' if nt_req['direction'] == 1 else 'right')} turn active"
    elif nt_req.get("direction") in (1, 2) and lamp_verified and can_city_turn:
      state, reason = "TURN_AUTHORIZED", "Lamp verified — awaiting entry"
    elif blinker_active or (dec_fresh and dec.get("synthetic_indicator_request") in ("left", "right")):
      state, reason = "BLINKING_WAIT_LAMP", "Synthetic blinker on — awaiting CAN lamp"
    elif status.get("step_type") in ("turn", "end of road") and not city_on:
      state, reason = "BLOCKED", "NAPCityTurns OFF"
    elif dec_fresh and dec_reason and any(k in dec_reason.lower() for k in ("blocked", "disabled", "uncertain", "expired", "cancelled", "missing")):
      state, reason = "BLOCKED", dec_reason[:44]
    else:
      state, reason = "ARMED", "Ready — auto blink + right exit + city turn"

    return {
      "state": state,
      "can_blink": can_blink,
      "can_city_turn": can_city_turn,
      "can_exit": can_exit,
      "blinker_active": blinker_active,
      "lamp_verified": lamp_verified,
      "turn_phase": turn_phase,
      "signal_owner": str(dec.get("signal_owner") or "none") if dec_fresh else "none",
      "source": str(dec.get("source") or "none") if dec_fresh else "none",
      "speed_state": speed_state,
      "reason": reason,
    }

  def _sync_nav_maneuvers_param(self, want_on: bool) -> None:
    """Auto-sync `NAPNavigationManeuvers` to Easy Trip Intent mode, restoring prior value."""
    try:
      from openpilot.common.params import Params
      params = Params()
      cur = bool(params.get_bool("NAPNavigationManeuvers"))
      saved = self._cfg.get("prev_nav_maneuvers")
      if want_on:
        if saved is None:
          self._cfg["prev_nav_maneuvers"] = cur
          write_config({"prev_nav_maneuvers": cur}, path=self.config_path)
          self._cfg_mtime = self.config_path.stat().st_mtime
        if not cur:
          params.put_bool("NAPNavigationManeuvers", True)
      else:
        if isinstance(saved, bool):
          if cur != saved:
            params.put_bool("NAPNavigationManeuvers", saved)
          self._cfg["prev_nav_maneuvers"] = None
          write_config({"prev_nav_maneuvers": None}, path=self.config_path)
          self._cfg_mtime = self.config_path.stat().st_mtime
    except Exception:
      pass

  def _build_fused_dr(
    self,
    *,
    now_mono: float,
    fix: Optional[dict],
    speed_mps: float,
    yaw_rate_cw: float,
    selection: Optional[dict],
  ) -> Optional[dict]:
    if self.localizer is None:
      return None
    fused = self.localizer.predict(now_mono, max(0.0, speed_mps), yaw_rate_cw)
    if fix is not None:
      fix_mono = float(fix.get("mono") or now_mono)
      if fix_mono > self._last_fix_mono:
        self._last_fix_mono = fix_mono
        lon, lat = fix["point"]
        raw_src = str(fix.get("source") or "gpsLocation")
        src = "tesla-can" if "tesla" in raw_src else "gpsLocation"
        acc = fix.get("accuracy_m")
        delay = fix.get("position_delay_s")
        if not (isinstance(acc, (int, float)) and math.isfinite(acc) and acc > 80.0):
          fused = self.localizer.update_gnss(
            mono=fix_mono,
            lat=float(lat),
            lon=float(lon),
            bearing_deg=fix.get("bearing_deg"),
            speed_mps=max(0.0, float(fix.get("speed", speed_mps))),
            source=src,
            accuracy_m=float(acc) if isinstance(acc, (int, float)) else None,
            latency_s=float(delay) if isinstance(delay, (int, float)) else None,
          )
    if not fused.valid or fused.lat is None or fused.lon is None:
      return None
    return {
      "valid": True,
      "source_mono": round(fused.mono, 3),
      "source_age_s": round(max(0.0, now_mono - fused.mono), 3),
      "lat": fused.lat,
      "lon": fused.lon,
      "heading_deg": round(fused.heading_deg, 2) if fused.heading_deg is not None else None,
      "speed_mps": round(fused.speed_mps, 3),
      "sigma_pos_m": round(fused.sigma_pos_m, 2),
      "sigma_heading_deg": round(fused.sigma_heading_deg, 2),
      "time_since_gnss_s": round(fused.time_since_gnss_s, 2),
      "source": f"fused_dr:{fused.source}",
      "last_gnss_status": fused.last_gnss_status,
      "tesla_primary_reason": (selection or {}).get("reason"),
    }

  def update(
    self,
    *,
    now_mono: float,
    fix: Optional[dict],
    selection: Optional[dict] = None,
    speed_mps: Optional[float] = None,
    yaw_rate_cw: float = 0.0,
    road_match: Optional[dict] = None,
    events: Optional[list] = None,
    lat_active: bool = False,
    steering_override: bool = False,
    braking: bool = False,
    physical_stalk_direction: int = 0,
    vehicle_signal_direction: int = 0,
  ) -> Tuple[Optional[dict], Dict[str, Any]]:
    """Return additive `(fused_dr, easy_trip)` dicts for `nap_map_context.json`."""
    cfg = self._refresh_config()
    eff_speed = (
      float(speed_mps)
      if isinstance(speed_mps, (int, float)) and math.isfinite(speed_mps)
      else float((fix or {}).get("speed") or 0.0)
    )
    fused_dr = self._build_fused_dr(
      now_mono=now_mono,
      fix=fix,
      speed_mps=eff_speed,
      yaw_rate_cw=yaw_rate_cw if math.isfinite(yaw_rate_cw) else 0.0,
      selection=selection,
    )

    if not cfg["enabled"] or self.easy_trip is None:
      self._release_nav_snapshot(now_mono, "Easy Trip disabled")
      dest_text = cfg.get("destination_text") or ""
      dest_lat, dest_lon = cfg.get("destination_lat"), cfg.get("destination_lon")
      dest_distance_m = None
      if dest_lat is not None and dest_lon is not None and fused_dr is not None:
        dest_distance_m = round(_haversine_m(fused_dr["lat"], fused_dr["lon"], dest_lat, dest_lon), 1)
      return fused_dr, {
        "schema": "nap_easy_trip_v1",
        "enabled": False,
        "voice_intent_enabled": cfg["voice_intent_enabled"],
        "speed_assist_enabled": bool(cfg.get("speed_assist_enabled", False)),
        "mode": cfg["mode"],
        "active": False,
        "blinker_request": 0,
        "desire": "none",
        "voice_prompt": "",
        "voice_prompt_seq": self._voice_seq,
        "route_status": "disabled",
        "route_error": "",
        "destination": {
          "text": dest_text,
          "lat": dest_lat,
          "lon": dest_lon,
          "distance_m": dest_distance_m,
        },
        "hud_banner": "Easy Trip Off",
        "preflight": self.preflight,
      }

    # Pick up finished OSRM fetch or kick off a new one when destination changes
    self._consume_pending_route()
    self._maybe_start_route_fetch(cfg, fused_dr)

    dest_text = cfg.get("destination_text") or ""
    dest_lat, dest_lon = cfg.get("destination_lat"), cfg.get("destination_lon")
    dest_distance_m = None
    if dest_lat is not None and dest_lon is not None and fused_dr is not None:
      dest_distance_m = round(_haversine_m(fused_dr["lat"], fused_dr["lon"], dest_lat, dest_lon), 1)

    # Consume nap_mapd's single road lock (no competing HMM matcher) and project
    # onto the active OSRM route to get true along-route progress & cross-track.
    unified_hmm = None
    if not (isinstance(road_match, dict) and road_match.get("valid")):
      self._last_route_ambig = True
    if isinstance(road_match, dict) and road_match.get("valid"):
      rm_xt = road_match.get("distance_m")
      prog_m = None
      on_route = True
      if self.easy_trip.active_route is not None and fused_dr is not None and len(self._route_polyline) >= 2:
        proj = _project_onto_polyline(fused_dr["lat"], fused_dr["lon"], self._route_polyline, prev_progress_m=self._last_route_prog_m)
        if proj is not None:
          prog_m, route_xt = proj
          self._last_route_prog_m = prog_m
          rm_xt = route_xt
          _sigma = float((fused_dr or {}).get("sigma_pos_m") or 10.0)
          _on_route_lim = max(35.0, min(55.0, _sigma * 2.5 + 15.0))
          on_route = route_xt <= _on_route_lim
      elif self.easy_trip.active_route is not None and fused_dr is not None and self.easy_trip.active_route.steps:
        prog_m = 0.0
      _raw_hdg = road_match.get("heading_error_deg")
      if eff_speed >= 1.5 and isinstance(_raw_hdg, (int, float)) and math.isfinite(_raw_hdg):
        self._last_moving_hdg_err = float(_raw_hdg)
        _eff_hdg = float(_raw_hdg)
      else:
        # Car has not rolled: keep last valid heading error instead of standstill GPS jitter.
        _eff_hdg = self._last_moving_hdg_err
      # Ambiguity for Easy Trip is relative to Easy Trip's active route, NOT nap_mapd's 300 m ahead curve fork flag.
      # Allow normal cornering yaw inside an active turn box and driveway alignment near arrival.
      _in_turn_box = False
      _in_arrive_zone = False
      if self.easy_trip.active_route is not None and prog_m is not None and on_route:
        _up_step = self.easy_trip.active_route.upcoming_step(prog_m, self.easy_trip.sm.passed_step_ids)
        if _up_step is not None:
          _rem_d = _up_step.progress_m - prog_m
          if _up_step.maneuver_type in ("turn", "end of road", "off ramp", "fork", "on ramp", "merge", "roundabout") and -12.0 <= _rem_d <= 30.0:
            _in_turn_box = True
          elif _up_step.maneuver_type == "arrive" and _rem_d <= 200.0 and eff_speed < 8.0:
            _in_arrive_zone = True
      self._in_turn_or_arrive = bool(_in_turn_box or _in_arrive_zone)
      _hdg_lim = 120.0 if _in_arrive_zone else (95.0 if _in_turn_box else 45.0)
      _route_ambig = not (on_route and (eff_speed < 2.0 or _eff_hdg <= _hdg_lim))
      self._last_route_ambig = _route_ambig
      unified_hmm = {
        "valid": True,
        "ambiguous": _route_ambig,
        "way_id": road_match.get("way_id"),
        "road_name": road_match.get("name"),
        "cross_track_m": rm_xt,
        "route_progress_m": prog_m,
        "on_route": on_route,
        "heading_error_deg": _eff_hdg,
      }

    horizon = None
    if events:
      horizon = {
        "controls": [
          {"type": ev.get("type"), "distance_m": ev.get("distance_m")}
          for ev in events[:6]
          if isinstance(ev, dict) and ev.get("type") in ("stop", "traffic_signals", "give_way")
        ]
      }

    status = self.easy_trip.step(
      now=now_mono,
      fused_dr=fused_dr,
      unified_hmm=unified_hmm,
      horizon=horizon,
      speed_mps=max(0.0, eff_speed),
      lat_active=lat_active,
      driver_steering_override=steering_override,
      driver_braking=braking,
      physical_stalk_direction=physical_stalk_direction,
      vehicle_signal_direction=vehicle_signal_direction,
    )

    # Hold each non-empty voice prompt for 2.5 s so SpokenAudio's polling never misses a 1-tick cue.
    # SpokenAudio deduplicates strictly by `voice_prompt_seq`, so holding never repeats speech!
    # Pull regen brake alerts & live state from EasyTripSpeedEngine (zero extra msgq readers).
    self._speed_engine_info = None
    _se_prompt = ""
    try:
      with open("/dev/shm/nap_speed_engine.json", encoding="utf-8") as _sef:
        _sed = json.loads(_sef.read(2048))
      if isinstance(_sed, dict) and 0.0 <= (now_mono - float(_sed.get("time", -1e9))) <= 1.5:
        self._speed_engine_info = {
          "state": _sed.get("state"),
          "driver_brake_alert": bool(_sed.get("driver_brake_alert")),
          "required_decel_mps2": _sed.get("required_decel_mps2"),
          "target_mps": _sed.get("target_mps"),
          "personality": _sed.get("personality"),
          "reason": _sed.get("reason"),
        }
        _seq = int(_sed.get("voice_seq") or 0)
        _vp = str(_sed.get("voice_prompt") or "")
        if _vp and _seq > self._last_se_voice_seq:
          self._last_se_voice_seq = _seq
          _se_prompt = _vp
    except (OSError, ValueError, TypeError):
      pass

    prompt = _se_prompt or str(status.get("voice_prompt") or "")
    if prompt and cfg["voice_intent_enabled"]:
      if prompt != self._last_voice_prompt or now_mono >= self._voice_hold_until:
        self._voice_seq += 1
        self._last_voice_prompt = prompt
      self._held_voice_prompt = prompt
      self._voice_hold_until = now_mono + 2.5
    elif now_mono < self._voice_hold_until and cfg["voice_intent_enabled"]:
      prompt = self._held_voice_prompt
    else:
      prompt = ""
      self._held_voice_prompt = ""
      self._last_voice_prompt = ""

    # Auto-reroute from current fused position if persistently off_route (e.g., stale cache or missed turn).
    _gps_sig = float((fused_dr or {}).get("sigma_pos_m") or 999.0)
    if (status.get("off_route") and cfg["enabled"] and fused_dr is not None
        and self._dest_key(cfg) and _gps_sig <= 30.0 and eff_speed >= 2.0):
      if self._off_route_since is None:
        self._off_route_since = now_mono
      elif (now_mono - self._off_route_since) >= 8.0 and (now_mono - self._last_reroute_mono) >= 30.0:
        self._last_reroute_mono = now_mono
        self._off_route_since = now_mono
        self._maybe_start_route_fetch(cfg, fused_dr, force=True)
    else:
      self._off_route_since = None

    self._publish_nav_snapshot(now_mono=now_mono, status=status, fused_dr=fused_dr, road_match=road_match, dest_distance_m=dest_distance_m)

    out = dict(status)
    out["schema"] = "nap_easy_trip_v1"
    out["voice_prompt"] = prompt
    out["voice_prompt_seq"] = self._voice_seq
    out["speed_assist_enabled"] = bool(cfg.get("speed_assist_enabled", False))
    out["route_status"] = self._route_status
    out["route_error"] = self._route_error
    out["destination"] = {
      "text": dest_text,
      "lat": dest_lat,
      "lon": dest_lon,
      "distance_m": dest_distance_m,
    }
    if self._speed_engine_info is not None:
      out["speed_engine"] = self._speed_engine_info
    auth = self._build_assistant_authority(now_mono, cfg, status)
    out["assistant_authority"] = auth
    # Guarantee audible blind-spot warning the instant the synthetic exit blinker activates
    # (in sync with the amber HUD 0.75 s clearance-check countdown; gated by voice toggle).
    if cfg.get("voice_intent_enabled") and cfg.get("mode") == "intent" and status.get("step_type") in ("off ramp", "fork"):
      _ex_key = (str(status.get("route_id") or ""), str(status.get("step_maneuver_id") or ""))
      _ex_dist = float(status.get("distance_m") or 9999.0)
      _not_right = False
      try:
        with open("/dev/shm/nap_navigation_decision.json", encoding="utf-8") as _df:
          _dd = json.loads(_df.read(4097))
        _not_right = isinstance(_dd, dict) and _dd.get("exit_corridor_reason") == "exit_blocked_not_in_exit_lane"
      except (OSError, ValueError, TypeError):
        pass
      if (_not_right or (250.0 <= _ex_dist <= 1000.0)) and _ex_key != self._last_move_right_key:
        self._last_move_right_key = _ex_key
        self._voice_seq += 1
        self._last_voice_prompt = "Move to the right lane when clear."
        self._held_voice_prompt = "Move to the right lane when clear."
        self._voice_hold_until = now_mono + 2.5
        out["voice_prompt"] = self._held_voice_prompt
        out["voice_prompt_seq"] = self._voice_seq
      elif (auth.get("blinker_active") and str(auth.get("turn_phase") or "") in ("ANNOUNCE", "CLEARANCE_CHECK")
            and _ex_key != self._last_exit_blindspot_key):
        self._last_exit_blindspot_key = _ex_key
        self._voice_seq += 1
        self._last_voice_prompt = "Driver, check blind spot."
        self._held_voice_prompt = "Driver, check blind spot."
        self._voice_hold_until = now_mono + 2.5
        out["voice_prompt"] = self._held_voice_prompt
        out["voice_prompt_seq"] = self._voice_seq
    out["preflight"] = self.preflight
    return fused_dr, out


def validate_route_offline(
  origin_lat: Optional[float],
  origin_lon: Optional[float],
  dest_lat: float,
  dest_lon: float,
  *,
  osm_db: Path = Path("/data/nap_maps/missouri.sqlite3"),
  cache_path: Path = DEFAULT_ROUTE_CACHE_PATH,
  dest_key: str = "",
  label: str = "",
) -> Tuple[bool, str, Optional[dict]]:
  """Quickly verify a chosen destination snaps & routes offline; returns (ok, message, route_or_none)."""
  if origin_lat is None or origin_lon is None:
    return True, "Saved — waiting for GPS fix to verify route.", None
  if _haversine_m(origin_lat, origin_lon, dest_lat, dest_lon) < 150.0:
    return True, "Already near destination (< 0.1 mi).", None
  try:
    from openpilot.selfdrive.nap.offline_router import route_offline
    route = route_offline(float(origin_lat), float(origin_lon), float(dest_lat), float(dest_lon), osm_db=osm_db, timeout_s=4.5)
    dist_m = float(route.get("distance") or 0.0)
    steps = (route.get("legs") or [{}])[0].get("steps") or []
    if not steps or dist_m <= 0.0:
      return False, "Address did not snap to a drivable road. Try a nearby street or preset.", None
    if dest_key:
      try:
        _atomic_write_json(cache_path, {
          "dest_key": dest_key,
          "label": label or dest_key,
          "dest_lat": float(dest_lat),
          "dest_lon": float(dest_lon),
          "fetched_at": time.time(),
          "osrm_route": route,
        })
      except OSError:
        pass
    return True, f"Verified: {dist_m / 1609.34:.1f} mi · {len(steps)} steps (offline)", route
  except Exception as exc:
    return False, f"Cannot route to destination: {str(exc)[:56]}", None


def save_preset(
  name: str,
  label: str,
  lat: float,
  lon: float,
  *,
  presets_path: Path = Path("/data/nap_destination_presets.json"),
  max_presets: int = 12,
) -> list:
  """Atomically add/update a saved favorite in nap_destination_presets.json."""
  clean_name = str(name or "").strip()[:32]
  if not clean_name:
    raise ValueError("Preset name required")
  if not (math.isfinite(lat) and math.isfinite(lon) and -85.0 <= lat <= 85.0 and -180.0 <= lon <= 180.0):
    raise ValueError("Invalid coordinates")
  data = {"version": 1, "presets": []}
  try:
    if presets_path.is_file():
      raw = json.loads(presets_path.read_text(encoding="utf-8"))
      if isinstance(raw, dict) and isinstance(raw.get("presets"), list):
        data = raw
  except (OSError, ValueError, TypeError):
    pass
  presets = [p for p in data["presets"] if isinstance(p, dict) and str(p.get("name", "")).strip().lower() != clean_name.lower()]
  presets.append({
    "name": clean_name,
    "label": str(label or clean_name).strip()[:96],
    "location": [round(float(lon), 6), round(float(lat), 6)],
  })
  data["version"] = 1
  data["presets"] = presets[-max_presets:]
  _atomic_write_json(presets_path, data)
  return data["presets"]


def delete_preset(
  name: str,
  *,
  presets_path: Path = Path("/data/nap_destination_presets.json"),
) -> list:
  target = str(name or "").strip().lower()
  data = {"version": 1, "presets": []}
  try:
    if presets_path.is_file():
      raw = json.loads(presets_path.read_text(encoding="utf-8"))
      if isinstance(raw, dict) and isinstance(raw.get("presets"), list):
        data["presets"] = [p for p in raw["presets"] if isinstance(p, dict) and str(p.get("name", "")).strip().lower() != target]
        _atomic_write_json(presets_path, data)
  except (OSError, ValueError, TypeError):
    pass
  return data["presets"]

def clear_destination(
  *,
  config_path: Path = DEFAULT_CONFIG_PATH,
  route_cache_path: Path = DEFAULT_ROUTE_CACHE_PATH,
  nav_snapshot_path: Path = DEFAULT_NAV_SNAPSHOT_PATH,
) -> Dict[str, Any]:
  """Clear destination, cached route, and any active Easy Trip nav/UI snapshot immediately."""
  cfg = write_config(
    {"destination_text": "", "destination_lat": None, "destination_lon": None},
    path=config_path,
  )
  try:
    route_cache_path.unlink(missing_ok=True)
  except OSError:
    pass
  if route_cache_path == DEFAULT_ROUTE_CACHE_PATH:
    try:
      Path("/data/nap_active_route.json").unlink(missing_ok=True)
    except OSError:
      pass
  now_mono = time.monotonic()
  try:
    if True:
      _atomic_write_json(
        nav_snapshot_path,
        {
          "enabled": False,
          "route_active": False,
          "route_state": "inactive",
          "received_mono": round(now_mono, 3),
          "expires_mono": round(now_mono + 2.5, 3),
          "pause_reason": "Destination cleared",
        },
      )
  except (OSError, ValueError, TypeError):
    pass
  try:
    _atomic_write_json(
      Path("/dev/shm/nap_nav_ui_status.json"),
      {"time": round(now_mono, 3), "state": "CLEARED", "route_visible": False},
    )
  except OSError:
    pass
  return cfg

