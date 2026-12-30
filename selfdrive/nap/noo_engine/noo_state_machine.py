"""Early-Tesla-NoA-style Navigate on openpilot (NOO) orchestrator.

Unifies the existing Pre-AP Model S building blocks into one offline-testable
decision loop:
  1. HMMMapMatcher (topology road lock, frontage-road & jump rejection)
  2. LaneEstimator (modelV2 laneLines + roadEdges + forward leads + OSM lanes)
  3. ExitCorridorGate + real openpilot ExitSequence (3.0 s blinker + 5 fresh frames)
  4. SpeedAdvisor (piggybacks on Experimental Mode + navigation_speed_cap + regen alert)
  5. Pre-exit lane positioning bias (within LanePositionCoordinator's +/-0.30 m envelope)
  6. NavigationSignalController blinker output (1=left, 2=right)
  7. v4 /dev/shm/nap_navigation_desire.json snapshot export for existing modeld/HUD

Hardware safety stance (honest about 2012-2014 Pre-AP Model S):
  - NO rear/side blindspot radar exists on this car (`leftBlindspot`/`rightBlindspot`
    are always False). Default mode is `CONFIRM_REQUIRED` (2018-style early NoA):
    the system schedules lane changes, fires the blinker prompt/request, checks
    adjacent-lane existence & forward obstacles, and waits for driver tap/nudge
    confirmation before issuing `laneChangeLeft` / `laneChangeRight`.
  - Unconfirmed auto lane changes are refused unless `AUTO` mode is selected AND
    either a real rear blindspot sensor is present OR `allow_blindspotless_auto=True`
    is explicitly passed (for offline simulation / future hardware).
  - Driver steering override, braking, or opposite blinker immediately cancels
    the current maneuver in a single tick without fighting the driver.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math
from pathlib import Path
import sys
import time
from typing import Dict, List, Optional, Set, Tuple

PREAP_MODELD = Path("/Users/philipruiz/Documents/openpilot-preap-1.0/selfdrive/modeld")
try:
  from openpilot.selfdrive.modeld.exit_sequence import ExitSequence  # type: ignore[import-not-found]
except ImportError:
  if str(PREAP_MODELD) not in sys.path and PREAP_MODELD.exists():
    sys.path.insert(0, str(PREAP_MODELD))
  try:
    from exit_sequence import ExitSequence  # type: ignore[import-not-found]
  except ImportError:
    ExitSequence = None  # type: ignore[assignment]

try:
  from ..exit_corridor_gate import ExitCorridorGate
  from ..hmm_map_matcher import FixObservation, HMMMapMatcher, MatchResult
except ImportError:
  from exit_corridor_gate import ExitCorridorGate  # type: ignore[no-redef]
  from hmm_map_matcher import FixObservation, HMMMapMatcher, MatchResult  # type: ignore[no-redef]

try:
  from .lane_estimator import LaneEstimator, LaneState
  from .route_plan import ActiveRoute, RouteStep
  from .speed_advisor import SpeedAdvice, SpeedAdvisor
except ImportError:
  from lane_estimator import LaneEstimator, LaneState  # type: ignore[no-redef]
  from route_plan import ActiveRoute, RouteStep  # type: ignore[no-redef]
  from speed_advisor import SpeedAdvice, SpeedAdvisor  # type: ignore[no-redef]


class NoOMode(Enum):
  OFF = "off"
  ANNOUNCE_ONLY = "announce_only"
  SHADOW_BLINKER = "shadow_blinker"             # Fires blinkers for corners/intersections/exits; NEVER steers
  BLINKER_WITH_TURN_INTENT = "blinker_turn_intent"  # Fires blinker + normal manual-style turn pulse inside CityTurnIntent window (no extra authority)
  CONFIRM_REQUIRED = "confirm_required"         # Early Tesla NoA default for Pre-AP (no rear radar!)
  AUTO = "auto"                                 # Requires blindspot sensor or explicit offline opt-in


class NoOPhase(Enum):
  OFF = "off"
  CRUISE_ON_ROUTE = "cruise_on_route"
  LANE_CHANGE_SUGGEST = "lane_change_suggest"
  LANE_CHANGE_SIGNALING = "lane_change_signaling"
  LANE_CHANGE_ACTIVE = "lane_change_active"
  EXIT_APPROACH = "exit_approach"
  EXIT_COMMIT = "exit_commit"
  ON_RAMP = "on_ramp"
  CITY_TURN_HANDOFF = "city_turn_handoff"
  ARRIVED = "arrived"
  DRIVER_OVERRIDE = "driver_override"
  DEGRADED_ANNOUNCE_ONLY = "degraded_announce_only"


@dataclass(frozen=True)
class NoOCommand:
  phase: NoOPhase
  desire: str                     # none | laneChangeLeft | laneChangeRight | keepLeft | keepRight
  blinker_request: int            # 0=none, 1=left, 2=right (for NavigationSignalController)
  v_cruise_cap_mps: float
  a_output_mps2: float
  exp_mode_hint: bool
  driver_brake_alert: bool
  lane_position_bias_m: float     # bounded within [-0.30, +0.30] (+ right, - left)
  hud_banner: str
  hud_subtext: str
  voice_prompt: str
  reason: str
  step_maneuver_id: str = ""
  step_type: str = ""
  step_modifier: str = ""
  distance_m: Optional[float] = None
  match: Optional[MatchResult] = None
  lane_state: Optional[LaneState] = None
  speed_advice: Optional[SpeedAdvice] = None
  confirmation_needed: bool = False
  safety_flags: Tuple[str, ...] = ()

  def to_nav_snapshot_dict(
    self,
    *,
    route_id: str,
    now: float,
    gps_accuracy_m: float = 4.5,
    gps_age_s: float = 0.2,
    ttl_s: float = 1.0,
  ) -> dict:
    """Export a v4 snapshot compatible with openpilot-preap-1.0 navigation_desire.py."""
    m = self.match
    reliable = bool(m is not None and m.valid and not m.ambiguous and m.on_route)
    cross_track = float(m.cross_track_m) if (m is not None and m.cross_track_m is not None) else 99.0
    heading_err = float(m.heading_error_deg) if (m is not None and m.heading_error_deg is not None) else 99.0
    dist = float(self.distance_m) if (self.distance_m is not None and math.isfinite(self.distance_m)) else 9999.0
    return {
      "version": 4,
      "enabled": self.phase != NoOPhase.OFF,
      "route_active": self.phase not in (NoOPhase.OFF, NoOPhase.ARRIVED),
      "route_state": "arrived" if self.phase == NoOPhase.ARRIVED else "active",
      "route_id": route_id,
      "maneuver_id": self.step_maneuver_id or "0",
      "received_mono": float(now),
      "expires_mono": float(now + max(0.2, min(2.5, ttl_s))),
      "pause_reason": "" if reliable else self.reason,
      "maneuver": {
        "type": self.step_type or "continue",
        "modifier": self.step_modifier or "",
        "distance_m": round(dist, 2),
        "instruction": self.hud_banner,
      },
      "position_quality": {
        "projection_valid": reliable,
        "path_ambiguous": bool(m is None or m.ambiguous),
        "heading_error_deg": round(min(180.0, max(0.0, heading_err)), 2),
        "match_error_m": round(max(0.0, cross_track), 2),
        "gps_accuracy_m": round(max(0.1, gps_accuracy_m), 2),
        "gps_age_s": round(max(0.0, gps_age_s), 3),
      },
    }


class NoOStateMachine:
  """Early-Tesla-NoA-style route-level lane change, blinker, and exit orchestrator."""

  LANE_CHANGE_START_DIST_M = 1600.0   # start getting into exit lane ~1 mile out
  LANE_CHANGE_PER_LANE_DIST_M = 500.0 # extra lead for each additional lane away
  LANE_CHANGE_MIN_SPEED_MPS = 11.2    # ~25 mph (above DesireHelper 20 mph floor)
  AUTO_LANE_CHANGE_LEAD_S = 3.0       # blinker lead before auto lane change
  LANE_CHANGE_TIMEOUT_S = 10.0        # matches DesireHelper LANE_CHANGE_TIME_MAX
  LANE_CHANGE_MIN_DURATION_S = 1.5    # avoid premature completion on model flicker
  LANE_CHANGE_COOLDOWN_S = 0.8        # brief settle between consecutive lane changes
  HMM_UPDATE_INTERVAL_S = 0.5         # prevent correlated high-rate GNSS bias compounding
  # Aligned to the meter with openpilot-preap-1.0 navigation_desire.py
  EXIT_BLINKER_MAX_DIST_M = 250.0     # matches EXIT_SIGNAL_DISTANCE_MAX
  EXIT_BLINKER_MIN_DIST_M = 20.0
  EXIT_BLINKER_LEAD_S = 7.0           # matches EXIT_SIGNAL_SECONDS
  EXIT_BLINKER_FLOOR_M = 60.0         # matches EXIT_SIGNAL_DISTANCE_MIN
  LANE_BIAS_EXIT_M = 0.23             # matches LaneCenteringAssist setting +/-2 (9")
  CITY_TURN_HANDOFF_DIST_M = 80.0     # matches navigation_desire.py TURN_CONFIRM_DISTANCE
  CITY_TURN_BLINKER_LEAD_S = 5.0      # matches navigation_desire.py TURN_SIGNAL_SECONDS
  CITY_TURN_BLINKER_MIN_DIST_M = 18.0 # prevent blinking too late when crawling
  CITY_TURN_INTENT_MAX_SPEED_MPS = 25.0 * 0.44704  # matches CityTurnIntent / DesireHelper 25 mph cap

  def __init__(
    self,
    *,
    mode: NoOMode = NoOMode.CONFIRM_REQUIRED,
    allow_blindspotless_auto: bool = False,
  ) -> None:
    self.mode = mode
    self.allow_blindspotless_auto = allow_blindspotless_auto
    self.matcher = HMMMapMatcher()
    self.lane_estimator = LaneEstimator()
    self.corridor_gate = ExitCorridorGate()
    self.exit_sequence = ExitSequence() if ExitSequence is not None else None
    self.speed_advisor = SpeedAdvisor()
    self.route: Optional[ActiveRoute] = None
    self.reset_state()

  def reset_state(self) -> None:
    self.phase = NoOPhase.OFF
    self.last_match: Optional[MatchResult] = None
    self.last_match_mono: Optional[float] = None
    self.last_hmm_update_mono: Optional[float] = None
    self.interp_progress_m: Optional[float] = None
    self.last_update_mono: Optional[float] = None
    self.passed_step_ids: Set[str] = set()
    self.cancelled_step_ids: Set[str] = set()
    self.cancelled_lc_for_step: Set[Tuple[str, int]] = set()
    self.active_lc_dir: int = 0          # 1=left, 2=right
    self.active_lc_since: Optional[float] = None
    self.active_lc_signal_since: Optional[float] = None
    self.last_lc_finished_mono: Optional[float] = None
    self.active_lc_step_id: str = ""
    self.active_lc_target_lane_dist: Optional[int] = None
    self.last_voice_prompt: str = ""
    self.exit_signal_since: Optional[float] = None
    self.lane_estimator.reset_debounce()
    if self.exit_sequence is not None:
      self.exit_sequence.reset()

  def start_route(self, route: ActiveRoute) -> None:
    """Install a new destination route and reset HMM + maneuver state."""
    self.route = route
    self.matcher.reset()
    self.matcher.set_graph(route.segments)
    self.reset_state()
    self.phase = NoOPhase.CRUISE_ON_ROUTE

  def stop_route(self) -> None:
    self.route = None
    self.matcher.reset()
    self.reset_state()

  def _clear_lane_change(self) -> None:
    self.active_lc_dir = 0
    self.active_lc_since = None
    self.active_lc_signal_since = None
    self.active_lc_step_id = ""
    self.active_lc_target_lane_dist = None

  def _emit_voice(self, prompt: str) -> str:
    if prompt and prompt != self.last_voice_prompt:
      self.last_voice_prompt = prompt
      return prompt
    return ""

  def _blindspot_blocked(self, lane: LaneState, direction: int) -> Tuple[bool, Optional[str]]:
    """Honest check distinguishing occupied vs sensor-absent."""
    if not lane.blindspot_sensor_available:
      return False, "no_rear_blindspot_sensor"
    occupied = lane.rear_blindspot_left_occupied if direction == 1 else lane.rear_blindspot_right_occupied
    if occupied is True:
      return True, "blindspot_occupied"
    return False, None

  def _can_auto_lane_change(self, lane: LaneState) -> Tuple[bool, str]:
    if self.mode != NoOMode.AUTO:
      return False, "mode_requires_confirmation"
    if lane.blindspot_sensor_available:
      return True, "rear_blindspot_verified"
    if self.allow_blindspotless_auto:
      return True, "explicit_offline_no_radar_opt_in"
    return False, "blocked_no_rear_blindspot_radar"

  def update(
    self,
    *,
    now: float,
    fix: Optional[FixObservation],
    model,
    model_frame: int,
    model_mono: float,
    speed_mps: float,
    driver_cruise_mps: float,
    lat_active: bool,
    experimental_mode_active: bool = True,
    model_accel_mps2: float = 0.0,
    model_curvature: float = 0.0,
    model_should_stop: bool = False,
    has_lead: bool = False,
    lead_accel_mps2: Optional[float] = None,
    lane_change_prob: float = 1.0,
    vehicle_signal_direction: int = 0,   # actual lamp feedback: 0=none, 1=left, 2=right
    physical_stalk_direction: int = 0,   # physical driver stalk: 0=none, 1=left, 2=right
    driver_steering_override: bool = False,
    driver_braking: bool = False,
    driver_confirmed_lane_change: bool = False,
    blindspot_sensor_available: bool = False,
    left_blindspot: Optional[bool] = None,
    right_blindspot: Optional[bool] = None,
    external_match: Optional[MatchResult] = None,
    external_match_mono: Optional[float] = None,
  ) -> NoOCommand:
    safety_flags: List[str] = []
    if not blindspot_sensor_available:
      safety_flags.append("no_rear_blindspot_radar")
    safety_flags.append("regen_only_braking")

    if self.route is None or self.mode == NoOMode.OFF:
      self.phase = NoOPhase.OFF
      adv = self.speed_advisor.advise(
        v_ego_mps=speed_mps, driver_cruise_mps=driver_cruise_mps, step=None, distance_m=None,
        on_ramp=False, experimental_mode_active=experimental_mode_active,
        model_accel_mps2=model_accel_mps2, model_curvature=model_curvature,
        model_should_stop=model_should_stop, has_lead=has_lead, lead_accel_mps2=lead_accel_mps2,
      )
      return NoOCommand(
        phase=NoOPhase.OFF, desire="none", blinker_request=0,
        v_cruise_cap_mps=adv.v_cruise_cap_mps, a_output_mps2=adv.a_output_mps2,
        exp_mode_hint=False, driver_brake_alert=adv.driver_brake_alert,
        lane_position_bias_m=0.0, hud_banner="NOO Off", hud_subtext="",
        voice_prompt="", reason="inactive", speed_advice=adv, safety_flags=tuple(safety_flags),
      )

    # 1. Use single external HMM match when provided (e.g., from unified_position_service.py)
    # so we NEVER run two competing HMM road matchers on the device.
    dt_step = (now - self.last_update_mono) if (self.last_update_mono is not None and 0.0 <= now - self.last_update_mono <= 0.5) else 0.0
    self.last_update_mono = now
    if external_match is not None:
      match = external_match
      self.last_match = match
      if match.valid:
        self.last_match_mono = external_match_mono if external_match_mono is not None else now
        self.interp_progress_m = match.route_progress_m
    elif fix is None:
      match = MatchResult(valid=False, reason="fix_missing")
    elif (self.last_match is None or not self.last_match.valid or self.last_hmm_update_mono is None
          or (now - self.last_hmm_update_mono) >= self.HMM_UPDATE_INTERVAL_S
          or now < self.last_hmm_update_mono):
      match = self.matcher.update(fix)
      self.last_hmm_update_mono = now
      self.last_match = match
      if match.valid:
        self.last_match_mono = now
        self.interp_progress_m = match.route_progress_m
    else:
      # Propagate locked progress using measured speed between HMM ticks
      if self.interp_progress_m is not None:
        self.interp_progress_m += max(0.0, speed_mps) * dt_step
      prev = self.last_match
      match = MatchResult(
        valid=prev.valid, reason=prev.reason, seg_id=prev.seg_id, way_id=prev.way_id,
        highway=prev.highway, on_route=prev.on_route, cross_track_m=prev.cross_track_m,
        heading_error_deg=prev.heading_error_deg, fraction_along=prev.fraction_along,
        route_progress_m=round(self.interp_progress_m, 2) if self.interp_progress_m is not None else prev.route_progress_m,
        confidence_margin=prev.confidence_margin, ambiguous=prev.ambiguous,
        source=prev.source, is_ramp=prev.is_ramp,
      )
      if match.valid:
        self.last_match_mono = now
    match_ok = bool(match.valid and not match.ambiguous and match.on_route and match.route_progress_m is not None)

    # 2. Identify active upcoming step
    step: Optional[RouteStep] = None
    distance_m: Optional[float] = None
    if match_ok and match.route_progress_m is not None:
      step = self.route.upcoming_step(match.route_progress_m, self.passed_step_ids)
      if step is not None:
        distance_m = self.route.remaining_distance_m(step, match.route_progress_m)
        if distance_m <= 0.0 and step.maneuver_type != "arrive":
          self.passed_step_ids.add(step.maneuver_id)
          step = self.route.upcoming_step(match.route_progress_m, self.passed_step_ids)
          distance_m = self.route.remaining_distance_m(step, match.route_progress_m) if step is not None else None

    # 3. Estimate ego lane position from vision + OSM lane hint
    lane = self.lane_estimator.estimate(
      model,
      osm_lanes_total=step.lanes_total if step is not None else None,
      blindspot_sensor_available=blindspot_sensor_available,
      left_blindspot=left_blindspot,
      right_blindspot=right_blindspot,
    )

    # 4. Longitudinal speed recommendation (piggybacks on ExpMode!)
    adv = self.speed_advisor.advise(
      v_ego_mps=speed_mps,
      driver_cruise_mps=driver_cruise_mps,
      step=step,
      distance_m=distance_m,
      on_ramp=bool(match.valid and match.is_ramp),
      experimental_mode_active=experimental_mode_active,
      model_accel_mps2=model_accel_mps2,
      model_curvature=model_curvature,
      model_should_stop=model_should_stop,
      has_lead=has_lead,
      lead_accel_mps2=lead_accel_mps2,
      match_reliable=match_ok,
    )
    if adv.driver_brake_alert:
      safety_flags.append("driver_brake_alert_regen_limit")

    def mk(
      phase: NoOPhase,
      *,
      desire: str = "none",
      blinker: int = 0,
      bias: float = 0.0,
      banner: str = "",
      sub: str = "",
      voice: str = "",
      reason: str = "",
      confirm: bool = False,
    ) -> NoOCommand:
      self.phase = phase
      return NoOCommand(
        phase=phase, desire=desire, blinker_request=blinker,
        v_cruise_cap_mps=adv.v_cruise_cap_mps, a_output_mps2=adv.a_output_mps2,
        exp_mode_hint=adv.exp_mode_hint, driver_brake_alert=adv.driver_brake_alert,
        lane_position_bias_m=round(max(-0.30, min(0.30, bias)), 3),
        hud_banner=banner, hud_subtext=sub, voice_prompt=self._emit_voice(voice),
        reason=reason,
        step_maneuver_id=step.maneuver_id if step is not None else "",
        step_type=step.maneuver_type if step is not None else "",
        step_modifier=step.modifier if step is not None else "",
        distance_m=round(distance_m, 2) if distance_m is not None else None,
        match=match, lane_state=lane, speed_advice=adv,
        confirmation_needed=confirm, safety_flags=tuple(safety_flags),
      )

    # 5. Arrival check
    if step is not None and step.maneuver_type == "arrive" and distance_m is not None and distance_m <= 25.0:
      self._clear_lane_change()
      return mk(
        NoOPhase.ARRIVED,
        banner=f"Arriving: {self.route.destination_name}",
        sub="Please take control",
        voice="You have arrived at your destination. Please take control.",
        reason="arrived",
      )

    # 6. Degradation gate (GPS jump, off-route, ambiguous HMM match, stale fix)
    if not match_ok:
      self._clear_lane_change()
      if self.exit_sequence is not None:
        self.exit_sequence.withdraw()
      deg_why = (
        "off_route" if not match.on_route
        else ("ambiguous_match" if match.ambiguous
              else ("no_route_progress" if match.route_progress_m is None else match.reason))
      )
      safety_flags.append(f"match_{deg_why}")
      return mk(
        NoOPhase.DEGRADED_ANNOUNCE_ONLY,
        banner="NOO Paused — Check Position",
        sub=f"Match: {deg_why}",
        reason=f"degraded:{deg_why}",
      )

    # 7. Driver override gate (steering press, brake, or opposite stalk immediately wins)
    expected_dir = 0
    if step is not None and step.maneuver_type in ("off ramp", "fork", "on ramp", "merge", "turn", "end of road"):
      expected_dir = 1 if "left" in step.modifier else (2 if "right" in step.modifier else 0)
    intended_dir = self.active_lc_dir or expected_dir
    opposite_stalk = physical_stalk_direction in (1, 2) and intended_dir in (1, 2) and physical_stalk_direction != intended_dir

    # Longitudinal takeover (brake/gas) is separated from lateral steering & blinker.
    # Only steering override or opposite physical stalk cancels the maneuver.
    if driver_steering_override or opposite_stalk:
      override_reason = (
        "opposite_stalk_cancel" if opposite_stalk
        else "driver_steering_override"
      )
      if self.active_lc_dir and self.active_lc_step_id:
        self.cancelled_lc_for_step.add((self.active_lc_step_id, self.active_lc_dir))
      elif self.phase == NoOPhase.LANE_CHANGE_SIGNALING and step is not None and intended_dir in (1, 2):
        self.cancelled_lc_for_step.add((step.maneuver_id, intended_dir))
      elif step is not None and distance_m is not None and distance_m <= self.EXIT_BLINKER_MAX_DIST_M:
        self.cancelled_step_ids.add(step.maneuver_id)
      self._clear_lane_change()
      if self.exit_sequence is not None:
        self.exit_sequence.withdraw()
      return mk(
        NoOPhase.DRIVER_OVERRIDE,
        banner="Driver Has Control",
        sub=override_reason.replace("_", " ").title(),
        reason=override_reason,
      )

    # 8. On-ramp following phase (blinker off, ExpMode ramp curve speed active)
    if match.is_ramp:
      self._clear_lane_change()
      if self.exit_sequence is not None:
        self.exit_sequence.withdraw()
      return mk(
        NoOPhase.ON_RAMP,
        banner="On Ramp",
        sub=f"Target {adv.v_cruise_cap_mps * 2.23694:.0f} mph" + (" · BRAKE!" if adv.driver_brake_alert else ""),
        reason="following_ramp",
      )

    # 9. City turn / intersection blinker timing & normal manual-style turn pulse intent
    if (step is not None and step.maneuver_type in ("turn", "end of road")
        and distance_m is not None and distance_m <= self.CITY_TURN_HANDOFF_DIST_M):
      self._clear_lane_change()
      turn_dir = 1 if "left" in step.modifier else (2 if "right" in step.modifier else 0)
      # Match navigation_desire.py's 5 s timing so slow city crawls don't blink 30-40 s early.
      blinker_window_m = min(self.CITY_TURN_HANDOFF_DIST_M, max(self.CITY_TURN_BLINKER_MIN_DIST_M, max(0.0, speed_mps) * self.CITY_TURN_BLINKER_LEAD_S))
      allow_blink = (
        (lat_active or self.mode in (NoOMode.SHADOW_BLINKER, NoOMode.BLINKER_WITH_TURN_INTENT))
        and distance_m <= blinker_window_m
        and step.maneuver_id not in self.cancelled_step_ids
      )
      # Match navigation_city_turn.py's exact guidance window: min(40 m, max(12 m, v * 3 s))
      guidance_window_m = min(40.0, max(12.0, max(0.0, speed_mps) * 3.0))
      desire = "none"
      reason = "shadow_blinker_city_turn" if self.mode == NoOMode.SHADOW_BLINKER else "city_turn_handoff"
      if (self.mode == NoOMode.BLINKER_WITH_TURN_INTENT and turn_dir in (1, 2)
          and lat_active and step.maneuver_id not in self.cancelled_step_ids
          and 0.0 <= speed_mps <= self.CITY_TURN_INTENT_MAX_SPEED_MPS
          and distance_m <= guidance_window_m):
        # Same pulse intent as a normal manual blinker — NO extra authority.
        desire = "turnLeft" if turn_dir == 1 else "turnRight"
        reason = "blinker_turn_intent_pulse"
      elif self.mode == NoOMode.BLINKER_WITH_TURN_INTENT:
        reason = "blinker_turn_intent_announce"
      return mk(
        NoOPhase.CITY_TURN_HANDOFF,
        desire=desire,
        blinker=turn_dir if allow_blink else 0,
        banner=step.instruction,
        sub=f"In {max(0, round(distance_m))} m · {reason.replace('_', ' ').title()}",
        voice=f"{step.instruction} in {max(0, round(distance_m))} meters.",
        reason=reason,
      )

    # 10. Active lane-change execution (tracks completion & auto-cancels blinker)
    if self.active_lc_dir in (1, 2) and self.active_lc_since is not None:
      lc_desire = "laneChangeLeft" if self.active_lc_dir == 1 else "laneChangeRight"
      side_name = "left" if self.active_lc_dir == 1 else "right"
      elapsed = now - self.active_lc_since
      # Complete if model lane_change_prob collapsed OR lane distance-from-edge decremented
      cur_lanes_to_exit = lane.lanes_from_left_edge if self.active_lc_dir == 1 else lane.lanes_from_right_edge
      lane_shifted = (
        self.active_lc_target_lane_dist is not None
        and cur_lanes_to_exit is not None
        and cur_lanes_to_exit <= self.active_lc_target_lane_dist
      )
      if not lat_active or elapsed > self.LANE_CHANGE_TIMEOUT_S or (elapsed >= self.LANE_CHANGE_MIN_DURATION_S and (lane_change_prob < 0.05 or lane_shifted)):
        self._clear_lane_change()
        self.last_lc_finished_mono = now
        return mk(
          NoOPhase.CRUISE_ON_ROUTE,
          banner="Lane Change Complete",
          sub=step.instruction if step is not None else "",
          reason="lane_change_complete" if (lane_change_prob < 0.05 or lane_shifted) else "lane_change_timeout_or_inactive",
        )
      return mk(
        NoOPhase.LANE_CHANGE_ACTIVE,
        desire=lc_desire,
        blinker=self.active_lc_dir,
        banner=f"Changing Lanes {side_name.title()}",
        sub="Preparing for upcoming exit",
        reason="lane_change_executing",
      )

    # 11. Exit approach & vision-gated ramp entry (off ramp / fork)
    if (step is not None and step.maneuver_type in ("off ramp", "fork")
        and distance_m is not None and step.maneuver_id not in self.cancelled_step_ids):
      exit_dir = 1 if "left" in step.modifier else (2 if "right" in step.modifier else 0)
      side_name = "left" if exit_dir == 1 else "right"
      lanes_to_exit = lane.lanes_from_left_edge if exit_dir == 1 else lane.lanes_from_right_edge
      adj_exists = lane.left_adjacent_exists if exit_dir == 1 else lane.right_adjacent_exists
      fwd_obstacle = lane.forward_left_obstacle if exit_dir == 1 else lane.forward_right_obstacle
      bsm_blocked, bsm_note = self._blindspot_blocked(lane, exit_dir)
      if bsm_note:
        safety_flags.append(bsm_note)

      # 11a. Pre-exit lane change scheduling (early Tesla NoA style!)
      # Schedule earlier if multiple lanes away from the exit lane.
      if (exit_dir in (1, 2) and lanes_to_exit is not None and lanes_to_exit > 0
          and distance_m > self.EXIT_BLINKER_MIN_DIST_M
          and speed_mps >= self.LANE_CHANGE_MIN_SPEED_MPS
          and (self.last_lc_finished_mono is None or now - self.last_lc_finished_mono >= self.LANE_CHANGE_COOLDOWN_S)
          and (step.maneuver_id, exit_dir) not in self.cancelled_lc_for_step):
        lc_horizon = self.LANE_CHANGE_START_DIST_M + max(0, lanes_to_exit - 1) * self.LANE_CHANGE_PER_LANE_DIST_M
        if distance_m <= lc_horizon and adj_exists:
          if fwd_obstacle or bsm_blocked:
            self.active_lc_signal_since = None
            return mk(
              NoOPhase.LANE_CHANGE_SUGGEST,
              blinker=0,
              banner=f"Move {side_name.title()} for Exit (Wait)",
              sub="Vehicle detected ahead in target lane",
              reason="waiting_for_adjacent_gap",
              confirm=(self.mode == NoOMode.CONFIRM_REQUIRED),
            )
          if self.mode in (NoOMode.ANNOUNCE_ONLY, NoOMode.SHADOW_BLINKER, NoOMode.BLINKER_WITH_TURN_INTENT):
            return mk(
              NoOPhase.LANE_CHANGE_SUGGEST,
              blinker=0,
              banner=f"Move {side_name.title()} for {step.exit_label or 'Exit'}",
              sub=f"{lanes_to_exit} lane(s) over · {round(distance_m)} m",
              voice=f"Move {side_name} for {step.exit_label or 'your exit'}.",
              reason="announce_lane_change",
            )
          if self.active_lc_signal_since is None:
            self.active_lc_signal_since = now
          auto_ok, auto_reason = self._can_auto_lane_change(lane)
          confirmed = driver_confirmed_lane_change or (physical_stalk_direction == exit_dir)
          lead_ok = (now - self.active_lc_signal_since) >= self.AUTO_LANE_CHANGE_LEAD_S
          if lat_active and (confirmed or (auto_ok and lead_ok)):
            self.active_lc_dir = exit_dir
            self.active_lc_since = now
            self.active_lc_step_id = step.maneuver_id
            self.active_lc_target_lane_dist = max(0, lanes_to_exit - 1)
            self.active_lc_signal_since = None
            lc_desire = "laneChangeLeft" if exit_dir == 1 else "laneChangeRight"
            return mk(
              NoOPhase.LANE_CHANGE_ACTIVE,
              desire=lc_desire,
              blinker=exit_dir,
              banner=f"Changing Lanes {side_name.title()}",
              sub=f"Moving toward {step.exit_label or 'exit'} lane",
              reason="confirmed_lane_change" if confirmed else auto_reason,
            )
          return mk(
            NoOPhase.LANE_CHANGE_SIGNALING,
            blinker=exit_dir if lat_active else 0,
            bias=self.LANE_BIAS_EXIT_M * (-1.0 if exit_dir == 1 else 1.0),
            banner=f"Check Mirror & Tap to Move {side_name.title()}" if self.mode == NoOMode.CONFIRM_REQUIRED else f"Moving {side_name.title()} in {max(0.0, self.AUTO_LANE_CHANGE_LEAD_S - (now - self.active_lc_signal_since)):.1f}s",
            sub=f"{step.exit_label or 'Exit'} in {round(distance_m)} m · {lanes_to_exit} lane(s) over" + ("" if lane.blindspot_sensor_available else " (No Rear Radar)"),
            voice=f"Check your {side_name} mirror and tap stalk to change lanes." if self.mode == NoOMode.CONFIRM_REQUIRED else f"Changing lanes {side_name} for {step.exit_label or 'your exit'}.",
            reason=auto_reason,
            confirm=(self.mode == NoOMode.CONFIRM_REQUIRED),
          )

      # 11b. Exit corridor approach (in exit lane, speed-scaled 60-250 m window matching navigation_desire.py)
      exit_blink_window_m = min(
        self.EXIT_BLINKER_MAX_DIST_M,
        max(self.EXIT_BLINKER_FLOOR_M, max(0.0, speed_mps) * self.EXIT_BLINKER_LEAD_S),
      )
      if exit_dir in (1, 2) and self.EXIT_BLINKER_MIN_DIST_M <= distance_m <= exit_blink_window_m:
        blinker = exit_dir if ((lat_active or self.mode in (NoOMode.SHADOW_BLINKER, NoOMode.BLINKER_WITH_TURN_INTENT)) and physical_stalk_direction in (0, exit_dir)) else 0
        if self.mode in (NoOMode.SHADOW_BLINKER, NoOMode.BLINKER_WITH_TURN_INTENT):
          # Shadow blinker / city-turn-intent mode: fire exit blinker to test timing, NEVER emit ramp steering desire!
          return mk(
            NoOPhase.EXIT_APPROACH,
            desire="none",
            blinker=blinker,
            bias=0.0,
            banner=f"Shadow Blinker: {step.exit_label or 'Exit'} ({side_name.title()})",
            sub=f"{round(distance_m)} m · No ramp steering desire",
            voice=f"{step.instruction} in {round(distance_m)} meters.",
            reason="shadow_blinker_exit",
          )
        if self.exit_signal_since is None and vehicle_signal_direction == exit_dir:
          self.exit_signal_since = now
        elif vehicle_signal_direction != exit_dir:
          self.exit_signal_since = None

        # Exit-lane-only safety gate: NEVER commit an auto freeway exit across
        # another lane (Pre-AP has no blindspot radar). Only allow ExitSequence
        # to commit keepLeft/keepRight when confirmed in the exit lane (or when
        # lane count is unavailable on a single-lane ramp taper and corridor
        # geometry itself passes ExitCorridorGate).
        in_exit_lane = (lanes_to_exit is None or lanes_to_exit == 0)
        if not in_exit_lane:
          if self.exit_sequence is not None:
            self.exit_sequence.withdraw()
          bias = self.LANE_BIAS_EXIT_M * (-1.0 if exit_dir == 1 else 1.0)
          return mk(
            NoOPhase.EXIT_APPROACH,
            desire="none",
            blinker=0,
            bias=0.0,
            banner=f"Not in Exit Lane — Take {step.exit_label or 'Exit'} Manually",
            sub=f"{round(distance_m)} m · {lanes_to_exit} lane(s) from {side_name} edge (No Rear Radar)",
            voice=f"Move {side_name} manually for {step.exit_label or 'your exit'}.",
            reason="exit_blocked_not_in_exit_lane",
            confirm=True,
          )

        assessment = self.corridor_gate.assess(
          route_id=self.route.route_id,
          maneuver_id=step.maneuver_id,
          direction=exit_dir,
          distance_m=distance_m,
          now=now,
          match=match,
          match_mono=self.last_match_mono,
          model=model,
          model_frame=model_frame,
          model_mono=model_mono,
          speed_mps=speed_mps,
          blindspot_occupied=bsm_blocked,
          branch_bearing_diff_deg=step.branch_bearing_diff_deg,
        )
        desire = "none"
        seq_reason = assessment.reason
        committed = False
        if self.exit_sequence is not None and self.mode not in (NoOMode.ANNOUNCE_ONLY, NoOMode.SHADOW_BLINKER):
          decision = self.exit_sequence.update(
            route_id=self.route.route_id,
            maneuver_id=step.maneuver_id,
            direction=exit_dir,
            now=now,
            distance_m=distance_m,
            route_fresh=match_ok,
            inputs_valid=True,
            lateral_active=lat_active,
            signal_announced=bool(blinker == exit_dir or vehicle_signal_direction == exit_dir),
            vehicle_signal_matches=(vehicle_signal_direction == exit_dir),
            driver_override=driver_steering_override,
            braking=driver_braking,
            opposite_signal=opposite_stalk,
            model_frame=model_frame,
            evidence=assessment.evidence,
          )
          desire = decision.desire
          seq_reason = decision.reason
          committed = decision.phase in ("ENTER", "COMMIT") and desire in ("keepLeft", "keepRight")

        bias = self.LANE_BIAS_EXIT_M * (-1.0 if exit_dir == 1 else 1.0)
        sub_txt = f"{round(distance_m)} m · ExpMode {adv.v_cruise_cap_mps * 2.23694:.0f} mph"
        if adv.driver_brake_alert:
          sub_txt += " · BRAKE (Regen Limit)"
        if committed:
          return mk(
            NoOPhase.EXIT_COMMIT,
            desire=desire,
            blinker=blinker,
            bias=bias,
            banner=f"Taking {step.exit_label or 'Exit'}",
            sub=sub_txt,
            reason=f"exit_committed:{seq_reason}",
          )
        return mk(
          NoOPhase.EXIT_APPROACH,
          desire="none",
          blinker=blinker,
          bias=bias,
          banner=f"Preparing {step.exit_label or 'Exit'} ({side_name.title()})",
          sub=f"{sub_txt} · {assessment.reason}",
          voice=f"{step.instruction} in {round(distance_m)} meters.",
          reason=f"exit_approach:{seq_reason}",
        )

    # 12. Ordinary highway / road cruising along active route
    self.active_lc_signal_since = None
    if self.exit_sequence is not None:
      self.exit_sequence.withdraw()
    banner = step.instruction if step is not None else f"En route to {self.route.destination_name}"
    sub = f"In {round(distance_m)} m" if (step is not None and distance_m is not None) else ""
    if lane.valid and lane.lanes_from_right_edge is not None and lane.estimated_total_lanes is not None:
      sub += f" · Lane {lane.lanes_from_left_edge + 1}/{lane.estimated_total_lanes}"
    return mk(
      NoOPhase.CRUISE_ON_ROUTE,
      banner=banner,
      sub=sub.strip(" ·"),
      reason="following_route",
    )
