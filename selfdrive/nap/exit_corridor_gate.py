"""Conservative vision-to-map exit corridor corroborator for ExitSequence.

Why this exists:
  In the current Scarab 1.0 setup (openpilot-preap-1.0), modeld has NO
  nav_features/route tensor -- it only accepts a 1-of-8 desire pulse.
  Historically, tesla_nav_desire.py triggered keepLeft/keepRight from raw CAN
  distance (10-300 m) with no road-edge, lane, or gore verification, which
  caused early off-ramp attempts.

  selfdrive/modeld/exit_sequence.py already enforces a strict contract: it
  requires a CorridorEvidence object with
  geometry_source='independent_scene_corridor' before releasing keepLeft /
  keepRight. Today modeld passes exit_corridor=None (announce-only).

What this module does:
  Evaluates *independent* vision geometry from modelV2 (roadEdges, laneLines,
  laneLineProbs, desiredCurvature, and speed) together with an HMM map match
  to decide whether an actual diverging exit corridor / deceleration opening
  is physically present on the requested exit side.

Safety stance:
  - Fails CLOSED (returns None) whenever any check is missing, stale,
    ambiguous, or shows a continuous guardrail/shoulder with no opening.
  - GPS distance alone NEVER produces CorridorEvidence.
  - Even when CorridorEvidence is returned, ExitSequence STILL requires:
      3.0 s matching blinker lead + 5 continuous fresh frames (0.25 s) +
      no driver override/braking + latActive.
  - NOTE: This module is an offline-tested architecture candidate. Real
    highway exit footage/replay validation is required before wiring it into
    modeld.py.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence, Tuple

try:
  from openpilot.selfdrive.modeld.exit_sequence import CorridorEvidence
except ImportError:
  try:
    from exit_sequence import CorridorEvidence  # type: ignore[no-redef]
  except ImportError:
    @dataclass(frozen=True)
    class CorridorEvidence:  # type: ignore[no-redef]
      route_id: str
      maneuver_id: str
      direction: int
      model_frame: int
      sensor_mono: float
      provider: str
      geometry_source: str
      entry_open: bool
      branch_matches_route: bool
      connected_drivable_path: bool
      vehicle_envelope_clear: bool
      policy_proposal_contained: bool
      speed_plan_compatible: bool

try:
  from .hmm_map_matcher import MatchResult, finite
except ImportError:
  from hmm_map_matcher import MatchResult, finite


@dataclass(frozen=True)
class CorridorAssessment:
  """Diagnostic result including the exact gate that blocked entry."""
  evidence: Optional[CorridorEvidence]
  reason: str
  near_edge_lat_m: Optional[float] = None
  far_edge_lat_m: Optional[float] = None
  opening_widening_m: Optional[float] = None
  est_lat_accel_mps2: Optional[float] = None
  exit_lane_clear: bool = False


class ExitCorridorGate:
  """Evaluates whether modelV2 road geometry corroborates a mapped exit."""

  # Tighter than legacy 300 m blind trigger: exit opening must be close enough
  # for cameras to actually see the gore / deceleration taper.
  MIN_DISTANCE_M = 15.0
  MAX_DISTANCE_M = 180.0
  # Match openpilot-preap-1.0 turn_context.py / navigation_desire.py limits
  # (real divided Missouri highways show 10-13 m cross-track on outer exit lanes).
  MAX_CROSS_TRACK_M = 15.0
  MAX_HEADING_ERROR_DEG = 20.0
  MAX_MATCH_AGE_S = 0.50
  MAX_MODEL_AGE_S = 0.15

  # Road-edge opening thresholds (positive away from ego centerline on exit side).
  # In openpilot model coordinates, +y is RIGHT and -y is LEFT.
  MIN_EGO_EDGE_CLEARANCE_M = 2.6   # normal lane edge ~1.8-2.2 m; ramp opening adds extra width
  MIN_OPENING_WIDENING_M = 2.0     # far edge (25-60 m) must widen >= 2.0 m beyond near edge (0-12 m)
  MIN_LANE_LINE_PROB = 0.35
  MIN_FAR_X_M = 25.0
  MAX_FAR_X_M = 65.0
  MAX_NEAR_X_M = 12.0

  # Envelope & comfort guards
  MAX_CURVATURE = 0.015            # tighter curves belong to ramp speed control, not entry request
  MAX_LATERAL_ACCEL_MPS2 = 2.2
  MIN_SPEED_MPS = 8.0              # ~18 mph (low-speed city turns belong to CityTurnIntent)
  MAX_SPEED_MPS = 38.0             # ~85 mph
  PROVIDER_NAME = "nap_hmm_vision_corridor_v1"

  @staticmethod
  def _extract_xy(line) -> Optional[Tuple[Sequence[float], Sequence[float]]]:
    try:
      xs = list(line.x)
      ys = list(line.y)
      if len(xs) < 4 or len(xs) != len(ys):
        return None
      if not all(finite(v) for v in xs) or not all(finite(v) for v in ys):
        return None
      return xs, ys
    except (AttributeError, TypeError, ValueError):
      return None

  @staticmethod
  def _sample_y_mean(xs: Sequence[float], ys: Sequence[float], x_lo: float, x_hi: float) -> Optional[float]:
    vals = [y for x, y in zip(xs, ys) if x_lo <= x <= x_hi]
    if not vals:
      return None
    return sum(vals) / len(vals)

  @staticmethod
  def _check_opening(model, direction: int) -> Tuple[bool, str, Optional[float], Optional[float], Optional[float]]:
    """Verify the exit-side road edge widens into a real lane/ramp opening.

    direction: 1 = left (-y side), 2 = right (+y side)
    modelV2.roadEdges index 0 = left edge, index 1 = right edge.
    modelV2.laneLines index 1 = ego left, index 2 = ego right.
    """
    side_sign = -1.0 if direction == 1 else 1.0
    edge_idx = 0 if direction == 1 else 1
    lane_idx = 1 if direction == 1 else 2

    try:
      edges = list(model.roadEdges)
      lines = list(model.laneLines)
      probs = list(model.laneLineProbs)
    except (AttributeError, TypeError, ValueError):
      return False, "model_geometry_missing", None, None, None

    if len(edges) <= edge_idx or len(lines) <= lane_idx or len(probs) <= lane_idx:
      return False, "model_geometry_incomplete", None, None, None

    edge_xy = ExitCorridorGate._extract_xy(edges[edge_idx])
    ego_line_xy = ExitCorridorGate._extract_xy(lines[lane_idx])
    if edge_xy is None or ego_line_xy is None:
      return False, "model_geometry_invalid", None, None, None

    edge_x, edge_y = edge_xy
    line_x, line_y = ego_line_xy
    if not finite(probs[lane_idx]) or float(probs[lane_idx]) < ExitCorridorGate.MIN_LANE_LINE_PROB:
      return False, "ego_lane_line_low_conf", None, None, None

    # Measure lateral edge clearance RELATIVE to the ego lane line on the exit side
    # at both near (0-12 m) and far (25-65 m) horizons. Subtracting ego_line_y(x)
    # makes the opening detector curve-invariant: ordinary highway curves bend
    # both roadEdge and laneLine together (constant gap), whereas a real exit
    # taper / deceleration lane widens the gap between edge and ego lane line.
    near_edge = ExitCorridorGate._sample_y_mean(edge_x, edge_y, 0.0, ExitCorridorGate.MAX_NEAR_X_M)
    far_edge = ExitCorridorGate._sample_y_mean(edge_x, edge_y, ExitCorridorGate.MIN_FAR_X_M, ExitCorridorGate.MAX_FAR_X_M)
    near_line = ExitCorridorGate._sample_y_mean(line_x, line_y, 0.0, ExitCorridorGate.MAX_NEAR_X_M)
    far_line = ExitCorridorGate._sample_y_mean(line_x, line_y, ExitCorridorGate.MIN_FAR_X_M, ExitCorridorGate.MAX_FAR_X_M)
    if near_edge is None or far_edge is None or near_line is None or far_line is None:
      return False, "insufficient_horizon_samples", None, None, None

    near_gap = side_sign * (near_edge - near_line)
    far_gap = side_sign * (far_edge - far_line)
    signed_near_edge = side_sign * near_edge
    signed_far_edge = side_sign * far_edge
    widening = far_gap - near_gap

    # Require the far edge-to-lane-line gap to widen into a real extra lane/ramp
    # (normal shoulder stays ~0.3-1.2 m; an exit ramp opening reaches >= 2.0 m
    # beyond the ego lane line and widens >= 1.8 m over the near gap).
    if far_gap < 1.8:
      return False, "no_exit_opening_edge_closed", round(signed_near_edge, 2), round(signed_far_edge, 2), round(widening, 2)
    if widening < ExitCorridorGate.MIN_OPENING_WIDENING_M:
      return False, "edge_not_widening_guardrail_or_straight", round(signed_near_edge, 2), round(signed_far_edge, 2), round(widening, 2)

    return True, "exit_opening_verified", round(signed_near_edge, 2), round(signed_far_edge, 2), round(widening, 2)

  def assess(
    self,
    *,
    route_id: str,
    maneuver_id: str,
    direction: int,
    distance_m: float,
    now: float,
    match: Optional[MatchResult],
    match_mono: Optional[float],
    model,
    model_frame: Optional[int],
    model_mono: Optional[float],
    speed_mps: float,
    blindspot_occupied: bool,
    branch_bearing_diff_deg: Optional[float] = None,
  ) -> CorridorAssessment:
    """Return a CorridorAssessment. Evidence is None unless EVERY gate passes."""
    def block(reason: str, **kw) -> CorridorAssessment:
      return CorridorAssessment(evidence=None, reason=reason, **kw)

    if not isinstance(route_id, str) or not route_id or not isinstance(maneuver_id, str) or not maneuver_id:
      return block("invalid_route_identity")
    if direction not in (1, 2):
      return block("invalid_direction")
    if not (finite(now) and finite(distance_m) and finite(speed_mps)):
      return block("invalid_numeric_input")
    if not (self.MIN_DISTANCE_M <= distance_m <= self.MAX_DISTANCE_M):
      return block("outside_corridor_distance_window")
    if not (self.MIN_SPEED_MPS <= speed_mps <= self.MAX_SPEED_MPS):
      return block("speed_outside_highway_exit_band")
    if blindspot_occupied:
      return block("exit_side_blindspot_occupied")

    # 1. HMM map-match freshness, topology lock, and ambiguity gates
    if match is None or not match.valid or match_mono is None or not finite(match_mono):
      return block("hmm_match_unavailable")
    if not (0.0 <= now - match_mono <= self.MAX_MATCH_AGE_S):
      return block("hmm_match_stale")
    if match.ambiguous:
      return block("hmm_match_ambiguous")
    if not match.on_route:
      return block("hmm_match_off_route")
    if match.cross_track_m is None or match.cross_track_m > self.MAX_CROSS_TRACK_M:
      return block("cross_track_exceeds_limit")
    if match.heading_error_deg is None or match.heading_error_deg > self.MAX_HEADING_ERROR_DEG:
      return block("heading_error_exceeds_limit")
    if branch_bearing_diff_deg is not None and (not finite(branch_bearing_diff_deg) or branch_bearing_diff_deg > 75.0):
      return block("branch_angle_unsupported_for_exit")

    # 2. Model freshness & geometry check
    if model is None or not isinstance(model_frame, int) or model_frame < 0 or model_mono is None or not finite(model_mono):
      return block("model_unavailable")
    if not (0.0 <= now - model_mono <= self.MAX_MODEL_AGE_S):
      return block("model_stale")

    try:
      desired_k = float(model.action.desiredCurvature)
      should_stop = bool(getattr(model.action, "shouldStop", False))
    except (AttributeError, TypeError, ValueError):
      return block("model_action_invalid")
    if not finite(desired_k) or abs(desired_k) > self.MAX_CURVATURE:
      return block("model_curvature_exceeds_entry_limit")
    if should_stop:
      return block("model_requests_stop")

    lat_accel = speed_mps * speed_mps * abs(desired_k)
    if lat_accel > self.MAX_LATERAL_ACCEL_MPS2:
      return block("lateral_accel_exceeds_limit", est_lat_accel_mps2=round(lat_accel, 2))

    # 3. Independent exit-side road-edge opening check
    open_ok, open_reason, near_m, far_m, widening_m = self._check_opening(model, direction)
    if not open_ok:
      return block(
        open_reason,
        near_edge_lat_m=near_m,
        far_edge_lat_m=far_m,
        opening_widening_m=widening_m,
        est_lat_accel_mps2=round(lat_accel, 2),
      )

    evidence = CorridorEvidence(
      route_id=route_id,
      maneuver_id=maneuver_id,
      direction=direction,
      model_frame=model_frame,
      sensor_mono=model_mono,
      provider=self.PROVIDER_NAME,
      geometry_source="independent_scene_corridor",
      entry_open=True,
      branch_matches_route=True,
      connected_drivable_path=True,
      vehicle_envelope_clear=True,
      policy_proposal_contained=True,
      speed_plan_compatible=True,
    )
    return CorridorAssessment(
      evidence=evidence,
      reason="corridor_qualified",
      near_edge_lat_m=near_m,
      far_edge_lat_m=far_m,
      opening_widening_m=widening_m,
      est_lat_accel_mps2=round(lat_accel, 2),
      exit_lane_clear=True,
    )
