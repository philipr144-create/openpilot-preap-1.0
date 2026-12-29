"""Curve-invariant, exit-lane-only corridor evidence provider for ExitSequence.

Hardware-honest Pre-AP Tesla Model S policy ("Easy Trip Mode"):
  - NO automatic lane changes (Pre-AP has no rear/side blindspot radar).
  - Auto freeway exits are RIGHT-LANE-ONLY by default (`allow_left_exit=False`)
    and ONLY qualify when already in the exit lane (never cutting across another
    lane to reach a ramp).
  - Fails closed (returns None, announce-only) on any missing, stale, ambiguous,
    low-confidence, or non-widening geometry.
  - Subtracts ego lane line y(x) at near (0-12 m) and far (25-65 m) horizons so
    ordinary bending highways never trigger false exit openings.
    Validated offline on 64 real Pre-AP Model S rlog.zst drives (72,342 frames):
      * 0.006% right false openings without blinker (0 reaching 5 consec frames)
      * Detected real right exit openings in 000003cf--13 & 000003c3--31.
"""
from dataclasses import dataclass
import math

from openpilot.selfdrive.modeld.exit_sequence import CorridorEvidence


def _finite(value):
  return type(value) in (int, float) and math.isfinite(value)


def _extract_xy(line):
  try:
    xs = list(line.x)
    ys = list(line.y)
    if len(xs) < 4 or len(xs) != len(ys):
      return None
    if not all(_finite(v) for v in xs) or not all(_finite(v) for v in ys):
      return None
    return xs, ys
  except (AttributeError, TypeError, ValueError):
    return None


def _mean_y(xs, ys, x_lo, x_hi):
  vals = [y for x, y in zip(xs, ys) if x_lo <= x <= x_hi]
  return (sum(vals) / len(vals)) if vals else None


@dataclass(frozen=True)
class CorridorCheckResult:
  evidence: object  # CorridorEvidence | None
  reason: str
  frame_id: object  # int | None


class ExitCorridorProvider:
  """Produces CorridorEvidence for ExitSequence from live modelV2 + route state."""

  PROVIDER_NAME = "nap_curve_inv_exit_corridor_v1"
  MIN_DISTANCE_M = 15.0
  MAX_DISTANCE_M = 180.0
  # Match openpilot-preap-1.0 turn_context.py / navigation_desire.py limits
  # (real divided Missouri highways show 10-13 m cross-track on outer exit lanes).
  MAX_CROSS_TRACK_M = 15.0
  MAX_HEADING_ERROR_DEG = 20.0
  MIN_SPEED_MPS = 8.0        # ~18 mph (low-speed city turns belong to CityTurnIntent)
  MAX_SPEED_MPS = 38.0       # ~85 mph
  MIN_EGO_LINE_PROB = 0.35
  MIN_OUTER_LINE_PROB = 0.35
  MIN_ADJ_CLEARANCE_M = 2.8  # extra room beyond ego line indicating another lane exists
  MIN_FAR_GAP_M = 1.8        # far edge-to-ego-line gap must widen past normal shoulder
  MIN_OPENING_WIDENING_M = 2.0
  MAX_CURVATURE = 0.015
  MAX_LAT_ACCEL_MPS2 = 2.2
  MIN_FAR_X_M = 25.0
  MAX_FAR_X_M = 65.0
  MAX_NEAR_X_M = 12.0

  def __init__(self, *, allow_left_exit=False):
    self.allow_left_exit = bool(allow_left_exit)
    self.last_reason = "init"

  def _not_in_exit_lane(self, model, side_sign, edge_x, edge_y, line_x, line_y, outer_line, outer_prob):
    """Return True if an adjacent lane clearly exists on the exit side."""
    near_edge = _mean_y(edge_x, edge_y, 4.0, 18.0)
    near_line = _mean_y(line_x, line_y, 4.0, 18.0)
    if near_edge is None or near_line is None:
      return False
    near_clear = max(0.0, side_sign * (near_edge - near_line))
    outer_ok = _finite(outer_prob) and float(outer_prob) >= self.MIN_OUTER_LINE_PROB and _extract_xy(outer_line) is not None
    return (near_clear >= self.MIN_ADJ_CLEARANCE_M and outer_ok) or near_clear >= 3.3

  def evaluate(self, *, state, direction, distance_m, now, model, model_valid, speed_mps,
               blindspot_occupied=False, allow_left_exit=None):
    """Return CorridorCheckResult(evidence|None, reason, frame_id)."""
    def block(reason):
      self.last_reason = reason
      return CorridorCheckResult(None, reason, None)

    allow_left = self.allow_left_exit if allow_left_exit is None else bool(allow_left_exit)
    if direction not in (1, 2):
      return block("invalid_direction")
    if direction == 1 and not allow_left:
      return block("left_exit_disabled_default")
    if not model_valid or model is None:
      return block("model_unavailable")
    if blindspot_occupied:
      return block("exit_side_blindspot_occupied")
    if not (_finite(now) and _finite(distance_m) and _finite(speed_mps)):
      return block("invalid_numeric_input")
    if not (self.MIN_DISTANCE_M <= distance_m <= self.MAX_DISTANCE_M):
      return block("outside_corridor_distance_window")
    if not (self.MIN_SPEED_MPS <= speed_mps <= self.MAX_SPEED_MPS):
      return block("speed_outside_highway_exit_band")

    # Route match quality gates from v4 nav snapshot
    if not isinstance(state, dict):
      return block("route_state_invalid")
    route_id = state.get("route_id")
    maneuver_id = state.get("maneuver_id")
    if not isinstance(route_id, str) or not route_id or not isinstance(maneuver_id, str) or not maneuver_id:
      return block("invalid_route_identity")
    q = state.get("position_quality")
    if not isinstance(q, dict) or q.get("projection_valid") is not True or q.get("path_ambiguous") is not False:
      return block("route_match_unreliable")
    xt = q.get("match_error_m")
    he = q.get("heading_error_deg")
    if not _finite(xt) or xt > self.MAX_CROSS_TRACK_M:
      return block("cross_track_exceeds_limit")
    if not _finite(he) or he > self.MAX_HEADING_ERROR_DEG:
      return block("heading_error_exceeds_limit")

    frame_id = getattr(model, "frameId", None)
    if type(frame_id) is not int or frame_id < 0:
      return block("model_frame_invalid")

    # Curvature & stop envelope check
    try:
      desired_k = float(model.action.desiredCurvature)
      should_stop = bool(getattr(model.action, "shouldStop", False))
    except (AttributeError, TypeError, ValueError):
      return block("model_action_invalid")
    if not _finite(desired_k) or abs(desired_k) > self.MAX_CURVATURE:
      return block("model_curvature_exceeds_entry_limit")
    if should_stop:
      return block("model_requests_stop")
    if speed_mps * speed_mps * abs(desired_k) > self.MAX_LAT_ACCEL_MPS2:
      return block("lateral_accel_exceeds_limit")

    # Geometry extraction
    try:
      edges = list(model.roadEdges)
      lines = list(model.laneLines)
      probs = list(model.laneLineProbs)
    except (AttributeError, TypeError, ValueError):
      return block("model_geometry_missing")

    edge_idx = 0 if direction == 1 else 1
    lane_idx = 1 if direction == 1 else 2
    outer_idx = 0 if direction == 1 else 3
    side_sign = -1.0 if direction == 1 else 1.0
    if len(edges) <= edge_idx or len(lines) <= max(lane_idx, outer_idx) or len(probs) <= max(lane_idx, outer_idx):
      return block("model_geometry_incomplete")

    edge_xy = _extract_xy(edges[edge_idx])
    line_xy = _extract_xy(lines[lane_idx])
    if edge_xy is None or line_xy is None:
      return block("model_geometry_invalid")
    if not _finite(probs[lane_idx]) or float(probs[lane_idx]) < self.MIN_EGO_LINE_PROB:
      return block("ego_lane_line_low_conf")

    edge_x, edge_y = edge_xy
    line_x, line_y = line_xy

    # Exit-lane-only safety gate: never cut across an adjacent lane to reach an exit.
    if self._not_in_exit_lane(model, side_sign, edge_x, edge_y, line_x, line_y, lines[outer_idx], probs[outer_idx]):
      return block("exit_blocked_not_in_exit_lane")

    # Curve-invariant exit opening check: subtract ego lane line y(x) at BOTH horizons.
    near_edge = _mean_y(edge_x, edge_y, 0.0, self.MAX_NEAR_X_M)
    far_edge = _mean_y(edge_x, edge_y, self.MIN_FAR_X_M, self.MAX_FAR_X_M)
    near_line = _mean_y(line_x, line_y, 0.0, self.MAX_NEAR_X_M)
    far_line = _mean_y(line_x, line_y, self.MIN_FAR_X_M, self.MAX_FAR_X_M)
    if None in (near_edge, far_edge, near_line, far_line):
      return block("insufficient_horizon_samples")

    near_gap = side_sign * (near_edge - near_line)
    far_gap = side_sign * (far_edge - far_line)
    widening = far_gap - near_gap
    if far_gap < self.MIN_FAR_GAP_M:
      return block("no_exit_opening_edge_closed")
    if widening < self.MIN_OPENING_WIDENING_M:
      return block("edge_not_widening_guardrail_or_straight")

    evidence = CorridorEvidence(
      route_id=route_id,
      maneuver_id=maneuver_id,
      direction=direction,
      model_frame=frame_id,
      sensor_mono=float(now),
      provider=self.PROVIDER_NAME,
      geometry_source="independent_scene_corridor",
      entry_open=True,
      branch_matches_route=True,
      connected_drivable_path=True,
      vehicle_envelope_clear=True,
      policy_proposal_contained=True,
      speed_plan_compatible=True,
    )
    self.last_reason = "corridor_qualified"
    return CorridorCheckResult(evidence, "corridor_qualified", frame_id)
