"""Optional NAP World display-only export of nap_mapd's EXISTING OSM cache.

No database access, CAN, vehicle controls, map matching, or GPS writes.
The nap_mapd caller enqueues only a reference and returns; all serialization
and disk IO take place in a daemon worker, with a single replaceable job slot.
Errors are isolated from nap_mapd's normal publisher.
"""
import json
import os
import threading
import time

EXPORT_PATH = "/dev/shm/nap_world_geometry.json"
STATUS_PATH = "/dev/shm/nap_world_export_status.json"
MAX_OUTPUT_BYTES = 1_900_000
_LOCK = threading.Lock()
_QUEUED = None
_LAST_SIG = None
_RUNNING = False


def _atomic_json(path, content):
    blob = json.dumps(content, separators=(",", ":"), ensure_ascii=True).encode("utf-8")
    if len(blob) > MAX_OUTPUT_BYTES:
        raise ValueError("world export exceeds cap")
    tmp = "%s.%d.%d.tmp" % (path, os.getpid(), threading.get_ident())
    try:
        with open(tmp, "wb") as file:
            file.write(blob)
        os.replace(tmp, path)
    finally:
        try:
            os.unlink(tmp)
        except FileNotFoundError:
            pass


def _worker():
    global _QUEUED, _RUNNING
    while True:
        with _LOCK:
            job = _QUEUED
            _QUEUED = None
            if job is None:
                _RUNNING = False
                return
        sig, data, lat, lon, wall_time = job
        try:
            from server.nap_world_map import _snapshot_from_elements
            result = _snapshot_from_elements(data, lat, lon)
            result["cache_timestamp"] = wall_time
            result["exported_at"] = time.time()
            _atomic_json(EXPORT_PATH, result)
            status = {"ok": True, "exported_at": result["exported_at"],
                      "origin": result["origin"], "roads": len(result["roads"]),
                      "controls": len(result["controls"]),
                      "junctions": len(result.get("junctions", []))}
        except Exception as ex:
            # No exception escapes back into the driving map daemon.
            status = {"ok": False, "exported_at": time.time(),
                      "error": type(ex).__name__ + ": " + str(ex)[:160]}
        try:
            _atomic_json(STATUS_PATH, status)
        except Exception:
            pass


def enqueue_world_cache(cache):
    """Fast, non-blocking, optional hook called after map context publishing."""
    global _QUEUED, _LAST_SIG, _RUNNING
    if not isinstance(cache, dict) or not isinstance(cache.get("data"), dict):
        return
    try:
        lat = float(cache["lat"])
        lon = float(cache["lon"])
        wall = float(cache.get("wall_time") or 0)
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            return
    except (TypeError, ValueError, KeyError):
        return
    sig = (wall, lat, lon, id(cache["data"]))
    with _LOCK:
        if sig == _LAST_SIG:
            return
        _LAST_SIG = sig
        _QUEUED = (sig, cache["data"], lat, lon, wall)
        if not _RUNNING:
            _RUNNING = True
            threading.Thread(target=_worker, daemon=True,
                             name="nap-world-display-export").start()
