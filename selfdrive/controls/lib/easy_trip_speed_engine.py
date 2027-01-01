"""Unified Easy Trip longitudinal speed-coordination state engine.

Single-owner, personality-tuned speed coordinator linking existing
navigation_desire.json, SpeedAdvisor targets, advisory mapped stop coasting,
scarab_city_turn_long handoff, and exp_autospeed recovery inside longitudinal_planner.py.

Constraints:
  - Zero new daemons / zero extra msgq readers / zero new C++ Params keys.
  - OFF / SHADOW mode = pure passthrough (no change to normal driving).
  - Pre-AP Model S is regen-only (~-2.5 m/s^2 max); raises driver_brake_alert +
    spoken cue ("Slowing down. Brake ready.") whenever required decel < -2.0 m/s^2.
  - Pressing brake or gas immediately yields longitudinal control (DRIVER_YIELD)
    while leaving lateral steering and latched synthetic blinker untouched.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
import tempfile
import time
from typing import Any, Optional, Tuple


SPEED_ENGINE_SNAPSHOT = "/dev/shm/nap_speed_engine.json"

# Maneuver reference speeds (m/s) matching SpeedAdvisor / turn_context.
REF_EXIT_MPS = 15.65        # ~35 mph
REF_FORK_MPS = 20.10        # ~45 mph
REF_TURN_MPS = 8.50         # ~19.0 mph (avoids over-slowing / inside-corner cutting)
REF_SHARP_TURN_MPS = 4.90   # ~11.0 mph
REF_ROUNDABOUT_MPS = 4.90   # ~11.0 mph
REF_END_ROAD_MPS = 6.25     # ~14.0 mph
REF_ARRIVE_MPS = 3.00       # ~6.7 mph

# Extra acceleration boost for freeway on-ramps / merges (when no lead car).
ON_RAMP_BOOST_MPS2 = {0: 0.55, 1: 0.35, 2: 0.15}
STOP_COAST_MIN_MPS = 2.50   # ~5.6 mph gentle roll (never stops from map alone)

REGEN_ALERT_DECEL_MPS2 = -2.0
BRAKE_ALERT_COOLDOWN_S = 8.0
PEDAL_REARM_DEBOUNCE_S = 0.25

# Personality profiles indexed by LongitudinalPersonality raw enum:
#   0 = aggressive, 1 = standard, 2 = relaxed
PERSONALITY_PROFILES = {
  0: {"name": "aggressive", "a_plan": 1.45, "a_coast": 1.00, "a_recover": 1.85, "buf_scale": 0.80},
  1: {"name": "standard",   "a_plan": 1.15, "a_coast": 0.80, "a_recover": 1.45, "buf_scale": 1.00},
  2: {"name": "relaxed",    "a_plan": 0.90, "a_coast": 0.65, "a_recover": 1.05, "buf_scale": 1.20},
}


@dataclass(frozen=True)
class SpeedEngineOutput:
  state: str                     # CRUISE | PREPARE_DECEL | MANEUVER_HOLD | STOP_COAST | RECOVER_ACCEL | DRIVER_YIELD
  cap_mps: Optional[float]       # Restrictive cruise ceiling (None = no Easy Trip cap)
  accel_upper: Optional[float]   # Optional recovery accel ramp upper bound
  suppress_autospeed: bool       # True while slowing/holding for maneuver or yielding
  driver_brake_alert: bool       # True when required decel exceeds Pre-AP regen comfort (-2.0 m/s^2)
  required_decel_mps2: Optional[float]
  target_mps: Optional[float]
  voice_prompt: str              # "" or "Slowing down. Brake ready."
  voice_seq: int
  reason: str
  personality: str


def _finite(val: Any) -> bool:
  return type(val) in (int, float) and math.isfinite(val)


def _maneuver_ref(maneuver: dict, highway_exit_enabled: bool, buf_scale: float) -> Tuple[Optional[float], float, str]:
  kind = str(maneuver.get("type") or "").strip().lower()
  mod = str(maneuver.get("modifier") or "").strip().lower()
  if kind == "arrive":
    return REF_ARRIVE_MPS, 10.0 * buf_scale, "ARRIVE"
  if kind == "off ramp":
    if not highway_exit_enabled:
      return None, 0.0, ""
    return REF_EXIT_MPS, 30.0 * buf_scale, "EXIT"
  if kind == "fork":
    if not highway_exit_enabled:
      return None, 0.0, ""
    return REF_FORK_MPS, 28.0 * buf_scale, "FORK"
  if kind in ("roundabout", "rotary", "roundabout turn"):
    return REF_ROUNDABOUT_MPS, 18.0 * buf_scale, "ROUNDABOUT"
  if kind == "end of road" and mod in ("sharp left", "sharp right"):
    return REF_SHARP_TURN_MPS, 18.0 * buf_scale, "SHARP_TURN"
  if kind == "turn" and mod in ("sharp left", "sharp right"):
    return REF_SHARP_TURN_MPS, 18.0 * buf_scale, "SHARP_TURN"
  if kind == "end of road" and mod in ("left", "right", "slight left", "slight right"):
    return REF_END_ROAD_MPS, 20.0 * buf_scale, "END_ROAD"
  if kind == "turn" and mod in ("left", "right", "slight left", "slight right"):
    return REF_TURN_MPS, 20.0 * buf_scale, "TURN"
  return None, 0.0, ""


class EasyTripSpeedEngine:
  """Coordinates Easy Trip slowdowns, advisory stop coasting, alerts, and personality recovery."""

  def __init__(self, snapshot_path: str = SPEED_ENGINE_SNAPSHOT):
    self.snapshot_path = snapshot_path
    self.state: str = "CRUISE"
    self._last_now: Optional[float] = None
    self._last_maneuver_key: Optional[Tuple[str, str]] = None
    self._last_cap_mps: Optional[float] = None
    self._recover_cap_mps: Optional[float] = None
    self._pedal_clear_since: Optional[float] = None
    self._last_alert_mono: float = -1e9
    self._alert_key: Optional[Tuple[str, str]] = None
    self._voice_seq: int = 0
    self._last_voice_prompt: str = ""
    self._voice_hold_until: float = -1e9
    self._last_pub_mono: float = -1e9
    self._last_pub_state: str = ""

  def reset(self) -> None:
    self.state = "CRUISE"
    self._last_now = None
    self._last_maneuver_key = None
    self._last_cap_mps = None
    self._recover_cap_mps = None
    self._pedal_clear_since = None

  def _profile(self, personality: Any) -> dict:
    raw = getattr(personality, "raw", personality)
    try:
      idx = int(raw)
    except (TypeError, ValueError):
      idx = 1
    return PERSONALITY_PROFILES.get(idx, PERSONALITY_PROFILES[1])

  def _nav_valid(self, nav: Any, now: float) -> Optional[dict]:
    if not isinstance(nav, dict):
      return None
    if nav.get("enabled") is not True or nav.get("route_state") not in ("active", "arrived"):
      return None
    rcv, exp = nav.get("received_mono"), nav.get("expires_mono")
    if not (_finite(rcv) and _finite(exp) and rcv <= now < exp and 0.0 < exp - rcv <= 3.0):
      return None
    q = nav.get("position_quality")
    if not isinstance(q, dict):
      return None
    if q.get("projection_valid") is not True or q.get("path_ambiguous") is not False:
      return None
    hdg = q.get("heading_error_deg")
    age = q.get("gps_age_s")
    mt = q.get("match_error_m")
    acc = q.get("gps_accuracy_m")
    if not (
      _finite(hdg) and 0.0 <= hdg <= 20.0
      and _finite(mt) and 0.0 <= mt <= 15.0
      and _finite(acc) and 0.0 < acc <= 28.0
      and _finite(age) and 0.0 <= age <= 1.5
      and age + (now - rcv) <= 2.2
    ):
      return None
    return nav

  def _maybe_publish(self, out: SpeedEngineOutput, now: float) -> None:
    if out.state == self._last_pub_state and (now - self._last_pub_mono) < 0.25:
      return
    self._last_pub_state = out.state
    self._last_pub_mono = now
    payload = {
      "time": round(now, 3),
      "state": out.state,
      "cap_mps": round(out.cap_mps, 2) if out.cap_mps is not None else None,
      "target_mps": round(out.target_mps, 2) if out.target_mps is not None else None,
      "required_decel_mps2": round(out.required_decel_mps2, 2) if out.required_decel_mps2 is not None else None,
      "driver_brake_alert": out.driver_brake_alert,
      "voice_prompt": out.voice_prompt,
      "voice_seq": out.voice_seq,
      "reason": out.reason,
      "personality": out.personality,
    }
    tmp = None
    try:
      d = os.path.dirname(self.snapshot_path) or "/dev/shm"
      with tempfile.NamedTemporaryFile(mode="w", dir=d, prefix=".nap-spd-", delete=False) as f:
        tmp = f.name
        json.dump(payload, f, allow_nan=False)
      os.replace(tmp, self.snapshot_path)
    except OSError:
      if tmp:
        try:
          os.unlink(tmp)
        except OSError:
          pass

  def update(
    self,
    *,
    nav: Optional[dict],
    now: float,
    v_ego: float,
    driver_cruise_mps: float,
    personality: Any = 1,
    active: bool = True,
    gas_pressed: bool = False,
    brake_pressed: bool = False,
    has_lead: bool = False,
    highway_exit_enabled: bool = True,
    mapped_stop_enabled: bool = True,
    consumed_stops: Any = (),
    city_turn_acquired: bool = False,
    cancelled_maneuvers=None,
    publish: bool = True,
  ) -> SpeedEngineOutput:
    prof = self._profile(personality)
    dt = 0.05
    if self._last_now is not None and 0.0 < (now - self._last_now) <= 0.5:
      dt = now - self._last_now
    self._last_now = now

    def _finish(state: str, cap: Optional[float], accel_up: Optional[float], sup: bool,
                brk_alert: bool, req_dec: Optional[float], tgt: Optional[float],
                reason: str, v_prompt: str = "") -> SpeedEngineOutput:
      self.state = state
      if v_prompt:
        self._voice_seq += 1
        self._last_voice_prompt = v_prompt
        self._voice_hold_until = now + 2.5
      elif now < self._voice_hold_until:
        v_prompt = self._last_voice_prompt
      out = SpeedEngineOutput(
        state=state,
        cap_mps=cap,
        accel_upper=accel_up,
        suppress_autospeed=sup,
        driver_brake_alert=brk_alert,
        required_decel_mps2=req_dec,
        target_mps=tgt,
        voice_prompt=v_prompt,
        voice_seq=self._voice_seq,
        reason=reason,
        personality=prof["name"],
      )
      if publish:
        self._maybe_publish(out, now)
      return out

    if not active or not (_finite(v_ego) and _finite(driver_cruise_mps)) or driver_cruise_mps <= 0.0:
      self.reset()
      return _finish("CRUISE", None, None, False, False, None, None, "inactive")

    valid_nav = self._nav_valid(nav, now)
    if valid_nav is None:
      # If recovering from a recent maneuver cap, continue smooth quick recovery!
      if self._recover_cap_mps is not None and not gas_pressed and not brake_pressed:
        if has_lead:
          self._recover_cap_mps = None
          return _finish("CRUISE", None, None, False, False, None, None, "lead_yield")
        self._recover_cap_mps = min(driver_cruise_mps, self._recover_cap_mps + prof["a_recover"] * dt)
        if self._recover_cap_mps >= driver_cruise_mps - 0.3:
          self._recover_cap_mps = None
          self._last_cap_mps = None
          return _finish("CRUISE", None, None, False, False, None, None, "recovered")
        return _finish("RECOVER_ACCEL", self._recover_cap_mps, prof["a_recover"], False, False, None, driver_cruise_mps, "recovering_to_cruise")
      self._last_cap_mps = None
      self._last_maneuver_key = None
      return _finish("CRUISE", None, None, False, False, None, None, "no_valid_nav")

    # Driver longitudinal override: ALWAYS yield immediately without fighting or cancelling steering!
    if gas_pressed or brake_pressed:
      self._pedal_clear_since = None
      self._recover_cap_mps = None
      return _finish("DRIVER_YIELD", None, None, True, False, None, None, "driver_gas" if gas_pressed else "driver_brake")
    if self.state == "DRIVER_YIELD":
      if self._pedal_clear_since is None:
        self._pedal_clear_since = now
      if (now - self._pedal_clear_since) < PEDAL_REARM_DEBOUNCE_S:
        return _finish("DRIVER_YIELD", None, None, True, False, None, None, "pedal_debounce")
      self._pedal_clear_since = None

    m_key = (str(valid_nav.get("route_id") or ""), str(valid_nav.get("maneuver_id") or ""))
    _cancelled_set = {
      (str(c[0]), str(c[1]))
      for c in (cancelled_maneuvers or ())
      if isinstance(c, (list, tuple)) and len(c) == 2
    }
    if m_key in _cancelled_set:
      self._last_cap_mps = None
      self._recover_cap_mps = None
      self._last_maneuver_key = m_key
      return _finish("CRUISE", None, None, False, False, None, None, "maneuver_cancelled")
    if self._last_maneuver_key is not None and m_key != self._last_maneuver_key and self._last_cap_mps is not None:
      # Maneuver cleared -> start personality-tuned quick recovery from last held speed!
      self._recover_cap_mps = max(v_ego, self._last_cap_mps)
    self._last_maneuver_key = m_key

    # Evaluate maneuver cap and advisory mapped stop coast cap.
    best_cap: Optional[float] = None
    best_state = "CRUISE"
    best_reason = "on_route_cruise"
    best_target: Optional[float] = None
    best_decel: Optional[float] = None

    maneuver = valid_nav.get("maneuver") or {}
    m_dist = maneuver.get("distance_m")
    tgt_mps, buf_m, tag = _maneuver_ref(maneuver, highway_exit_enabled, prof["buf_scale"])
    if tgt_mps is not None and _finite(m_dist) and -8.0 <= m_dist <= 300.0:
      if city_turn_acquired and tag in ("TURN", "END_ROAD"):
        # Single owner: scarab_city_turn_long owns acquired city turn speed ceiling!
        best_state = "MANEUVER_HOLD"
        best_reason = f"{tag}_CITY_OWNER"
        best_target = tgt_mps
      else:
        eff_dist = max(0.0, float(m_dist) - buf_m)
        env_cap = math.sqrt(tgt_mps * tgt_mps + 2.0 * prof["a_plan"] * eff_dist)
        if env_cap < driver_cruise_mps - 0.5:
          best_cap = env_cap
          best_target = tgt_mps
          if float(m_dist) <= buf_m + 8.0:
            best_state = "MANEUVER_HOLD"
            best_reason = f"{tag}_HOLD"
          else:
            best_state = "PREPARE_DECEL"
            best_reason = f"{tag}_DECEL"
          if v_ego > tgt_mps + 0.5 and float(m_dist) > 1.0:
            best_decel = (tgt_mps * tgt_mps - v_ego * v_ego) / (2.0 * max(1.0, float(m_dist) - 0.5 * buf_m))

    # Advisory mapped stop sign coast-down (gentle roll, NEVER commands full stop from map alone).
    stop = valid_nav.get("mapped_stop_sign")
    if (
      mapped_stop_enabled
      and isinstance(stop, dict)
      and stop.get("id") not in consumed_stops
      and _finite(stop.get("distance_m"))
      and -8.0 <= stop["distance_m"] <= 250.0
      and 0.0 <= v_ego <= 28.0
    ):
      s_dist = float(stop["distance_m"])
      s_buf = 18.0 * prof["buf_scale"]
      s_cap = math.sqrt(STOP_COAST_MIN_MPS * STOP_COAST_MIN_MPS + 2.0 * prof["a_coast"] * max(0.0, s_dist - s_buf))
      if s_cap < driver_cruise_mps - 0.5 and (best_cap is None or s_cap < best_cap):
        best_cap = s_cap
        best_state = "STOP_COAST"
        best_reason = "ADVISORY_STOP_COAST"
        best_target = STOP_COAST_MIN_MPS
        if v_ego > STOP_COAST_MIN_MPS + 0.5 and s_dist > 1.0:
          best_decel = (STOP_COAST_MIN_MPS * STOP_COAST_MIN_MPS - v_ego * v_ego) / (2.0 * max(1.0, s_dist - 0.5 * s_buf))

    if best_cap is not None:
      self._recover_cap_mps = None
      self._last_cap_mps = best_cap
      brk_alert = best_decel is not None and best_decel < REGEN_ALERT_DECEL_MPS2 and v_ego > 6.0
      v_prompt = ""
      if brk_alert and (self._alert_key != m_key or (now - self._last_alert_mono) >= BRAKE_ALERT_COOLDOWN_S):
        self._alert_key = m_key
        self._last_alert_mono = now
        v_prompt = "Slowing down. Brake ready."
      return _finish(best_state, best_cap, None, True, brk_alert, best_decel, best_target, best_reason, v_prompt)

    if best_state == "MANEUVER_HOLD":
      self._recover_cap_mps = None
      return _finish("MANEUVER_HOLD", None, None, True, False, None, best_target, best_reason)

    # Freeway on-ramp / merge extra acceleration boost (clear road only; yields to lead cars).
    m_kind = str(maneuver.get("type") or "").strip().lower()
    if (
      m_kind in ("on ramp", "merge")
      and _finite(m_dist)
      and -30.0 <= float(m_dist) <= 250.0
      and not has_lead
      and v_ego < driver_cruise_mps - 1.0
    ):
      _p_raw = getattr(personality, "raw", personality)
      try:
        _p_idx = int(_p_raw)
      except (TypeError, ValueError):
        _p_idx = 1
      boost = min(2.2, prof["a_recover"] + ON_RAMP_BOOST_MPS2.get(_p_idx, 0.35))
      self._recover_cap_mps = None
      self._last_cap_mps = None
      return _finish("ON_RAMP_BOOST", None, boost, False, False, None, driver_cruise_mps, "ON_RAMP_ACCEL_BOOST")

    # Cleared maneuver -> quick personality-tuned recovery back to driver_cruise_mps!
    if self._recover_cap_mps is not None:
      if has_lead:
        self._recover_cap_mps = None
        self._last_cap_mps = None
        return _finish("CRUISE", None, None, False, False, None, None, "lead_limits_recovery")
      self._recover_cap_mps = min(driver_cruise_mps, self._recover_cap_mps + prof["a_recover"] * dt)
      if self._recover_cap_mps >= driver_cruise_mps - 0.3:
        self._recover_cap_mps = None
        self._last_cap_mps = None
        return _finish("CRUISE", None, None, False, False, None, None, "recovered")
      return _finish("RECOVER_ACCEL", self._recover_cap_mps, prof["a_recover"], False, False, None, driver_cruise_mps, "recovering_to_cruise")

    self._last_cap_mps = None
    return _finish("CRUISE", None, None, False, False, None, None, best_reason)
