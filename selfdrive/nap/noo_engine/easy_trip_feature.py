"""Easy Trip Mode — single in-process Navigate on openpilot feature controller.

Designed specifically for the Pre-AP Tesla Model S (comma 3X already at the
15-16 process limit — ZERO extra daemons, ZERO extra cereal sockets).

Unifies every piece into ONE clean feature object called inside
`unified_position_service.py`:
  - Single global location: consumes `fused_dr` from WheelYawFusionLocalizer
  - Single global road lock: consumes UnifiedMatcher's real OSM HMM result
    (no second competing HMM running anywhere!)
  - Anytime mode switching: OFF | ANNOUNCE_ONLY | SHADOW_BLINKER |
    BLINKER_WITH_TURN_INTENT | EASY_TRIP_RIGHT_EXIT (resets blinker latch cleanly)
  - Blinker hysteresis (1.5 s minimum hold prevents ON/OFF flicker at window
    edges, while driver override / brake / opposite stalk cancels in 1 tick!)
  - Smart milestone voice announcements (1 mi move-right, 0.25 mi exit prep,
    blinker onset, city turn, arrival, brake regen-limit, off-route) — never spams
  - Calm off-route detection (3.0 s sustained hysteresis before calling off-route)
  - Upcoming OSM stop-sign / traffic-signal HUD callout from the 450 m horizon
  - Startup preflight conflict check (flags legacy TeslaNavDesireEnabled=1,
    missing OSM DB, or mismatched params!)
  - Single compact dict output merged straight into `/dev/shm/nap_unified_position.json`
    so navigation, HUD, `nav_ui.py`, AND `nap-3d-scene` share ONE atomic snapshot!
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple

try:
  from ..hmm_map_matcher import MatchResult
  from .noo_state_machine import NoOCommand, NoOMode, NoOStateMachine, NoOPhase
  from .route_plan import ActiveRoute, build_route_from_osrm
except ImportError:
  import sys
  sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
  from hmm_map_matcher import MatchResult  # type: ignore[no-redef]
  from noo_engine.noo_state_machine import NoOCommand, NoOMode, NoOStateMachine, NoOPhase  # type: ignore[no-redef]
  from noo_engine.route_plan import ActiveRoute, build_route_from_osrm  # type: ignore[no-redef]


class EasyTripMode(Enum):
  OFF = "off"
  ANNOUNCE_ONLY = "announce_only"                 # Shadow / announce only (no blinkers, no steering)
  SHADOW_BLINKER = "shadow_blinker"               # Shadow blinkers only (zero steering desire)
  BLINKER_WITH_TURN_INTENT = "blinker_turn_intent"  # Blinkers + manual-style city turn pulse
  EASY_TRIP_RIGHT_EXIT = "easy_trip_right_exit"   # Legacy alias for right-lane exits
  INTENT_MODE = "intent_mode"                     # Full Easy Trip: blind-spot cue -> blinker -> right exit + city turn intent (NO auto lane shifts)


_MODE_MAP = {
  EasyTripMode.OFF: NoOMode.OFF,
  EasyTripMode.ANNOUNCE_ONLY: NoOMode.ANNOUNCE_ONLY,
  EasyTripMode.SHADOW_BLINKER: NoOMode.SHADOW_BLINKER,
  EasyTripMode.BLINKER_WITH_TURN_INTENT: NoOMode.BLINKER_WITH_TURN_INTENT,
  EasyTripMode.EASY_TRIP_RIGHT_EXIT: NoOMode.CONFIRM_REQUIRED,  # NO auto lane shifts; right-lane exits OK
  EasyTripMode.INTENT_MODE: NoOMode.CONFIRM_REQUIRED,           # Right-lane exits + city turn intent + blinkers; NO auto lane shifts
}

CONTROL_MODES = frozenset((
  EasyTripMode.SHADOW_BLINKER,
  EasyTripMode.BLINKER_WITH_TURN_INTENT,
  EasyTripMode.EASY_TRIP_RIGHT_EXIT,
  EasyTripMode.INTENT_MODE,
))

# Param keys (read directly via optional Params store; fail closed when missing)
PARAM_EASY_TRIP_ENABLED = "NAPEasyTripEnabled"
PARAM_EASY_TRIP_VOICE_INTENT = "NAPEasyTripVoiceIntent"
PARAM_EASY_TRIP_MODE = "NAPEasyTripMode"  # "shadow" | "intent"


class BlinkerHysteresis:
  """Prevents ON/OFF flicker at distance boundaries while keeping instant cancel."""

  MIN_HOLD_S = 1.5

  def __init__(self) -> None:
    self.dir: int = 0
    self.since: Optional[float] = None

  def reset(self) -> None:
    self.dir = 0
    self.since = None

  def apply(self, requested: int, now: float, *, hard_cancel: bool) -> int:
    if hard_cancel:
      self.reset()
      return 0
    if requested in (1, 2):
      if requested != self.dir:
        self.dir = requested
        self.since = now
      return requested
    # Holding off request: keep blinker steady briefly to absorb boundary jitter
    if self.dir in (1, 2) and self.since is not None and (now - self.since) < self.MIN_HOLD_S:
      return self.dir
    self.reset()
    return 0


class VoiceAnnouncer:
  """Debounced milestone voice cues so the car speaks naturally, never spams."""

  def __init__(self) -> None:
    self._spoken: Set[Tuple[str, str]] = set()
    self._last_any_mono: float = -1e9
    self.MIN_GAP_S = 3.5

  def reset(self) -> None:
    self._spoken.clear()
    self._last_any_mono = -1e9

  def consider(self, key: Tuple[str, str], text: str, now: float, *, urgent: bool = False) -> str:
    if not text or key in self._spoken:
      return ""
    if not urgent and (now - self._last_any_mono) < self.MIN_GAP_S:
      return ""
    self._spoken.add(key)
    self._last_any_mono = now
    return text


def preflight_check(*, params_dir: Path = Path("/data/params/d"), map_dir: Path = Path("/data/nap_maps")) -> Dict[str, object]:
  """Detect legacy conflicts and missing prerequisites (pure read-only)."""
  warnings: List[str] = []
  def _read_flag(name: str) -> Optional[str]:
    try:
      return (params_dir / name).read_text().strip()
    except OSError:
      return None

  legacy_0x3c8 = _read_flag("TeslaNavDesireEnabled")
  if legacy_0x3c8 == "1":
    warnings.append("CONFLICT: legacy TeslaNavDesireEnabled=1 (0x3C8 blind exit trigger) must be set to 0 before enabling Easy Trip Mode.")

  nav_man = _read_flag("NAPNavigationManeuvers")
  exit_ast = _read_flag("NAPHighwayExitAssist")
  if exit_ast == "1" and nav_man == "0":
    warnings.append("MISMATCH: NAPHighwayExitAssist=1 while NAPNavigationManeuvers=0 — exits will stay inactive.")

  has_map = any(map_dir.glob("*.sqlite3")) if map_dir.exists() else False
  if not has_map:
    warnings.append(f"INFO: no offline OSM .sqlite3 found in {map_dir} (expected on comma 3X).")

  return {
    "ok": not any(w.startswith("CONFLICT:") for w in warnings),
    "legacy_0x3c8_enabled": legacy_0x3c8 == "1",
    "has_offline_osm": has_map,
    "warnings": warnings,
  }


def next_horizon_control(horizon: Optional[dict]) -> Optional[dict]:
  """Return the nearest upcoming stop sign or traffic signal on the connected OSM path."""
  if not isinstance(horizon, dict):
    return None
  controls = horizon.get("controls")
  if not isinstance(controls, list) or not controls:
    return None
  best = None
  for c in controls:
    if not isinstance(c, dict):
      continue
    ctype = c.get("type")
    dist = c.get("distance_m")
    if ctype in ("stop", "traffic_signals", "give_way") and isinstance(dist, (int, float)) and math.isfinite(dist) and 0.0 <= dist <= 300.0:
      if best is None or dist < best["distance_m"]:
        best = {"type": ctype, "distance_m": round(float(dist), 1)}
  return best


def _match_from_unified_dict(hmm_dict: Optional[dict], source: str) -> Optional[MatchResult]:
  if not isinstance(hmm_dict, dict):
    return None
  if not hmm_dict.get("valid"):
    return MatchResult(valid=False, reason=str(hmm_dict.get("reason") or "hmm_invalid"), source=source)
  return MatchResult(
    valid=True,
    reason=str(hmm_dict.get("reason") or "matched"),
    seg_id=str(hmm_dict.get("seg_idx") or ""),
    way_id=int(hmm_dict["way_id"]) if isinstance(hmm_dict.get("way_id"), int) else None,
    highway=str(hmm_dict.get("highway") or "unknown"),
    on_route=bool(hmm_dict.get("on_route", True)),
    cross_track_m=float(hmm_dict["cross_track_m"]) if isinstance(hmm_dict.get("cross_track_m"), (int, float)) else None,
    heading_error_deg=float(hmm_dict["heading_error_deg"]) if isinstance(hmm_dict.get("heading_error_deg"), (int, float)) else None,
    fraction_along=float(hmm_dict["fraction_along"]) if isinstance(hmm_dict.get("fraction_along"), (int, float)) else None,
    route_progress_m=float(hmm_dict["route_progress_m"]) if isinstance(hmm_dict.get("route_progress_m"), (int, float)) else None,
    confidence_margin=float(hmm_dict.get("confidence_margin") or 0.0),
    ambiguous=bool(hmm_dict.get("ambiguous", False)),
    source=source,
    is_ramp=bool(hmm_dict.get("is_ramp", False)),
  )


class EasyTripFeature:
  """Single in-process Navigate on openpilot feature (ZERO extra processes)."""

  OFF_ROUTE_HYSTERESIS_S = 3.0
  # When voice intent is ON, speak "Driver, check blind spot." BEFORE activating
  # an automated blinker so the driver hears the warning ahead of the click.
  BLINDSPOT_VOICE_LEAD_S = 1.2

  def __init__(
    self,
    *,
    mode: EasyTripMode = EasyTripMode.OFF,
    enabled: bool = True,
    voice_intent_enabled: bool = False,
  ) -> None:
    self.enabled = bool(enabled)
    self.voice_intent_enabled = bool(voice_intent_enabled)
    self.mode = mode
    self.sm = NoOStateMachine(mode=_MODE_MAP[mode], allow_blindspotless_auto=False)
    self.blinker_hyst = BlinkerHysteresis()
    self.voice = VoiceAnnouncer()
    self._off_route_since: Optional[float] = None
    self._blindspot_warn_since: Dict[Tuple[str, int], float] = {}
    self._last_mode_error: str = ""
    self.active_route: Optional[ActiveRoute] = None
    self.last_status: dict = {
      "active": False,
      "enabled": self.enabled,
      "voice_intent_enabled": self.voice_intent_enabled,
      "mode": mode.value,
      "phase": "off",
    }

  def set_enabled(self, enabled: bool) -> None:
    """Master toggle for Easy Trip Mode (always instant, resets blinker latch on OFF)."""
    self.enabled = bool(enabled)
    if not self.enabled:
      self.blinker_hyst.reset()
      self._blindspot_warn_since.clear()

  def set_voice_intent_enabled(self, enabled: bool) -> None:
    """Separate toggle for spoken driving-intent callouts."""
    self.voice_intent_enabled = bool(enabled)

  def set_mode(self, new_mode: EasyTripMode, *, parked: Optional[bool] = None) -> Tuple[bool, str]:
    """Allow switching Easy Trip modes anytime; reset transient blinker latch cleanly."""
    self.mode = new_mode
    self.sm.mode = _MODE_MAP[new_mode]
    self.blinker_hyst.reset()
    self._blindspot_warn_since.clear()
    self._last_mode_error = ""
    return True, f"Mode set to {new_mode.value}."

  def start_route(self, route: ActiveRoute) -> None:
    """Install a new destination route cleanly (resets all transient latches)."""
    self.active_route = route
    self.sm.start_route(route)
    self.blinker_hyst.reset()
    self.voice.reset()
    self._blindspot_warn_since.clear()
    self._off_route_since = None

  def start_osrm_route(self, route_id: str, destination_name: str, osrm_route: dict) -> ActiveRoute:
    route = build_route_from_osrm(route_id, destination_name, osrm_route)
    self.start_route(route)
    return route

  def cancel_route(self) -> None:
    self.active_route = None
    self.sm.stop_route()
    self.blinker_hyst.reset()
    self.voice.reset()
    self._blindspot_warn_since.clear()
    self._off_route_since = None

  def step(
    self,
    *,
    now: float,
    fused_dr: Optional[dict],
    unified_hmm: Optional[dict] = None,
    horizon: Optional[dict] = None,
    model=None,
    model_frame: int = -1,
    speed_mps: float = 0.0,
    driver_cruise_mps: float = 29.05,
    lat_active: bool = False,
    driver_steering_override: bool = False,
    driver_braking: bool = False,
    physical_stalk_direction: int = 0,
    vehicle_signal_direction: int = 0,
    driver_confirmed_lane_change: bool = False,
    model_accel_mps2: float = 0.0,
    model_curvature: float = 0.0,
    model_should_stop: bool = False,
    has_lead: bool = False,
    lead_accel_mps2: Optional[float] = None,
    experimental_mode_active: bool = True,
  ) -> dict:
    """Run one zero-overhead in-process tick and return the unified UI/HUD/3D payload."""
    upcoming_ctrl = next_horizon_control(horizon)

    if not self.enabled or self.mode == EasyTripMode.OFF or self.active_route is None:
      self.blinker_hyst.reset()
      self._blindspot_warn_since.clear()
      banner = "Easy Trip Disabled" if not self.enabled else ("Easy Trip Ready" if self.mode != EasyTripMode.OFF else "Easy Trip Off")
      self.last_status = {
        "active": False,
        "enabled": self.enabled,
        "voice_intent_enabled": self.voice_intent_enabled,
        "mode": self.mode.value,
        "phase": "off",
        "route_id": self.active_route.route_id if self.active_route else None,
        "blinker_request": 0,
        "desire": "none",
        "hud_banner": banner,
        "hud_subtext": self._last_mode_error,
        "voice_prompt": "",
        "upcoming_control": upcoming_ctrl,
        "off_route": False,
        "driver_brake_alert": False,
        "control_enabled": False,
      }
      return self.last_status

    source = str((fused_dr or {}).get("source") or "unified")
    ext_match = _match_from_unified_dict(unified_hmm, source)

    # Calm off-route hysteresis: only announce after 3.0 s sustained off-route
    off_route = False
    off_route_voice = ""
    if ext_match is not None and ext_match.valid and not ext_match.on_route:
      if self._off_route_since is None:
        self._off_route_since = now
      elif (now - self._off_route_since) >= self.OFF_ROUTE_HYSTERESIS_S:
        off_route = True
        if self.voice_intent_enabled:
          off_route_voice = self.voice.consider(("route", "off_route"), "Off route. Driver has control.", now)
    else:
      self._off_route_since = None

    # Build FixObservation only if we aren't consuming unified_hmm directly
    fix = None
    if ext_match is None and isinstance(fused_dr, dict) and fused_dr.get("valid") and fused_dr.get("lat") is not None:
      from ..hmm_map_matcher import FixObservation
      fix = FixObservation(
        mono=now,
        lat=float(fused_dr["lat"]),
        lon=float(fused_dr["lon"]),
        speed_mps=max(0.0, float(fused_dr.get("speed_mps", speed_mps))),
        bearing_deg=float(fused_dr["heading_deg"]) if fused_dr.get("heading_deg") is not None else None,
        error_budget_m=max(1.5, min(25.0, float(fused_dr.get("sigma_pos_m") or 6.0))),
        source=source,
      )

    cmd: NoOCommand = self.sm.update(
      now=now,
      fix=fix,
      external_match=ext_match,
      external_match_mono=now if ext_match is not None else None,
      model=model,
      model_frame=model_frame,
      model_mono=now,
      speed_mps=speed_mps,
      driver_cruise_mps=driver_cruise_mps,
      lat_active=lat_active,
      experimental_mode_active=experimental_mode_active,
      model_accel_mps2=model_accel_mps2,
      model_curvature=model_curvature,
      model_should_stop=model_should_stop,
      has_lead=has_lead,
      lead_accel_mps2=lead_accel_mps2,
      vehicle_signal_direction=vehicle_signal_direction,
      physical_stalk_direction=physical_stalk_direction,
      driver_steering_override=driver_steering_override,
      driver_braking=driver_braking,
      driver_confirmed_lane_change=driver_confirmed_lane_change,
      blindspot_sensor_available=False,
    )

    # In INTENT_MODE, also grant manual-style city turn pulse intent inside the
    # existing guidance window (<= 25 mph, min(40 m, max(12 m, v * 3 s))).
    city_desire = cmd.desire
    if (self.mode == EasyTripMode.INTENT_MODE and cmd.phase == NoOPhase.CITY_TURN_HANDOFF
        and lat_active and cmd.step_modifier in ("left", "slight left", "right", "slight right")
        and 0.0 <= speed_mps <= self.sm.CITY_TURN_INTENT_MAX_SPEED_MPS
        and cmd.distance_m is not None
        and cmd.distance_m <= min(40.0, max(12.0, max(0.0, speed_mps) * 3.0))
        and not driver_steering_override and not driver_braking):
      city_desire = "turnLeft" if "left" in cmd.step_modifier else "turnRight"

    hard_cancel = bool(
      driver_steering_override or driver_braking
      or cmd.phase in (NoOPhase.DRIVER_OVERRIDE, NoOPhase.ARRIVED, NoOPhase.DEGRADED_ANNOUNCE_ONLY)
      or (physical_stalk_direction in (1, 2) and cmd.blinker_request in (1, 2) and physical_stalk_direction != cmd.blinker_request)
    )

    # Speak "Driver, check blind spot." BEFORE activating an automated blinker
    # (when voice intent toggle is ON). Holds blinker_request=0 for BLINDSPOT_VOICE_LEAD_S
    # so the driver actually hears the warning ahead of the click!
    pre_blinker_req = cmd.blinker_request
    spoken = ""
    blindspot_warn_pending = False
    if (pre_blinker_req in (1, 2) and not hard_cancel and self.voice_intent_enabled
        and self.mode != EasyTripMode.ANNOUNCE_ONLY):
      bkey = (cmd.step_maneuver_id or "nav", pre_blinker_req)
      if bkey not in self._blindspot_warn_since:
        self._blindspot_warn_since[bkey] = now
        spoken = self.voice.consider(
          (bkey[0], f"blindspot_{pre_blinker_req}"),
          "Driver, check blind spot.",
          now,
          urgent=True,
        )
      if (now - self._blindspot_warn_since[bkey]) < self.BLINDSPOT_VOICE_LEAD_S:
        pre_blinker_req = 0
        blindspot_warn_pending = True

    smooth_blinker = self.blinker_hyst.apply(pre_blinker_req, now, hard_cancel=hard_cancel)

    # Driving-intent voice cues (gated strictly behind voice_intent_enabled!)
    if self.voice_intent_enabled and not spoken:
      side_word = "left" if (cmd.blinker_request == 1 or "left" in cmd.step_modifier) else "right"
      if off_route_voice:
        spoken = off_route_voice
      elif cmd.driver_brake_alert:
        spoken = self.voice.consider((cmd.step_maneuver_id, "brake_alert"), "Slowing down. Brake ready.", now, urgent=True)
      elif cmd.phase == NoOPhase.ARRIVED:
        spoken = self.voice.consider(("route", "arrived"), "Arriving now. Please take control.", now, urgent=True)
      elif cmd.phase == NoOPhase.DRIVER_OVERRIDE:
        spoken = self.voice.consider((cmd.step_maneuver_id, "override"), "Driver took over.", now)
      elif cmd.phase == NoOPhase.LANE_CHANGE_SIGNALING:
        spoken = self.voice.consider(
          (cmd.step_maneuver_id, "move_lane"),
          f"Driver, check blind spot. Ready to move {side_word} when you confirm.",
          now,
        )
      elif cmd.phase == NoOPhase.EXIT_COMMIT:
        spoken = self.voice.consider((cmd.step_maneuver_id, "exit_commit"), f"Taking the {side_word} exit now.", now, urgent=True)
      elif cmd.phase == NoOPhase.EXIT_APPROACH and self.mode in (EasyTripMode.ANNOUNCE_ONLY, EasyTripMode.SHADOW_BLINKER):
        spoken = self.voice.consider((cmd.step_maneuver_id, "shadow_exit"), f"Shadow mode: would prepare {side_word} exit.", now)
      elif cmd.phase == NoOPhase.EXIT_APPROACH and smooth_blinker in (1, 2):
        spoken = self.voice.consider((cmd.step_maneuver_id, "exit_prep"), f"Preparing to slow and take the {side_word} exit.", now, urgent=True)
      elif cmd.phase == NoOPhase.CITY_TURN_HANDOFF and city_desire in ("turnLeft", "turnRight"):
        spoken = self.voice.consider((cmd.step_maneuver_id, "city_pulse"), f"Guiding into the {side_word} turn.", now, urgent=True)
      elif cmd.phase == NoOPhase.CITY_TURN_HANDOFF and smooth_blinker in (1, 2):
        label = "Shadow mode: would signal" if self.mode == EasyTripMode.SHADOW_BLINKER else "Signaling for"
        spoken = self.voice.consider((cmd.step_maneuver_id, "city_sig"), f"{label} the {side_word} turn ahead.", now)
      elif cmd.step_type in ("off ramp", "fork") and cmd.distance_m is not None and 350.0 <= cmd.distance_m <= 450.0:
        spoken = self.voice.consider((cmd.step_maneuver_id, "exit_400m"), f"Preparing for {side_word} exit ahead.", now)

    sub = cmd.hud_subtext
    if upcoming_ctrl and upcoming_ctrl["distance_m"] <= 180.0:
      cname = "Stop sign" if upcoming_ctrl["type"] == "stop" else ("Traffic signal" if upcoming_ctrl["type"] == "traffic_signals" else "Yield")
      sub = f"{sub} · {cname} {round(upcoming_ctrl['distance_m'])}m".strip(" ·")

    # Never emit steering desire in shadow/announce modes
    emits_control = self.mode in (
      EasyTripMode.BLINKER_WITH_TURN_INTENT,
      EasyTripMode.EASY_TRIP_RIGHT_EXIT,
      EasyTripMode.INTENT_MODE,
    )
    self.last_status = {
      "active": True,
      "enabled": self.enabled,
      "voice_intent_enabled": self.voice_intent_enabled,
      "mode": self.mode.value,
      "phase": "off_route" if off_route else cmd.phase.value,
      "route_id": self.active_route.route_id,
      "destination": self.active_route.destination_name,
      "step_maneuver_id": cmd.step_maneuver_id,
      "step_type": cmd.step_type,
      "step_modifier": cmd.step_modifier,
      "distance_m": cmd.distance_m,
      "blinker_request": smooth_blinker,
      "blindspot_warn_pending": blindspot_warn_pending,
      "desire": city_desire if emits_control else "none",
      "v_cruise_cap_mps": cmd.v_cruise_cap_mps,
      "a_output_mps2": cmd.a_output_mps2,
      "driver_brake_alert": cmd.driver_brake_alert,
      "lane_position_bias_m": cmd.lane_position_bias_m if self.mode in (EasyTripMode.EASY_TRIP_RIGHT_EXIT, EasyTripMode.INTENT_MODE) else 0.0,
      "confirmation_needed": cmd.confirmation_needed,
      "hud_banner": "Off Route — Waiting for Driver" if off_route else cmd.hud_banner,
      "hud_subtext": sub,
      "voice_prompt": spoken,
      "upcoming_control": upcoming_ctrl,
      "off_route": off_route,
      "reason": cmd.reason,
      "safety_flags": list(cmd.safety_flags),
      "control_enabled": False,  # shadow-safe until explicitly wired into navigation_desire
    }
    return self.last_status
