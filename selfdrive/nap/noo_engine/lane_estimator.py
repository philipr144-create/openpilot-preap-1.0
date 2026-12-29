"""Honest lane-position & adjacent-lane estimator for Pre-AP Tesla Model S.

Uses ONLY sensors actually present on this car:
  - modelV2.laneLines[0..3] & laneLineProbs (forward camera)
  - modelV2.roadEdges[0..1] (forward camera)
  - modelV2.leadsV3 (forward camera / Bosch front radar)
  - Optional OSM road lane count hint (from offline_roads / UnifiedPosition)

Critical hardware honesty:
  - Pre-AP Model S has NO rear/side blindspot radar (DAS_blindSpotRearLeft/Right
    do not exist on this car). `blindspot_sensor_available` defaults to False so
    downstream planners NEVER mistake "no sensor" for "adjacent lane is clear".
  - Forward lead/cut-in checks only cover x > 0 m ahead of the bumper.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence, Tuple

try:
  from ..hmm_map_matcher import finite
except ImportError:
  from hmm_map_matcher import finite  # type: ignore[no-redef]


@dataclass(frozen=True)
class LaneState:
  valid: bool
  reason: str
  ego_lane_offset_m: float = 0.0
  ego_lane_width_m: Optional[float] = None
  ego_line_conf_left: float = 0.0
  ego_line_conf_right: float = 0.0
  left_adjacent_exists: bool = False
  right_adjacent_exists: bool = False
  left_edge_clearance_m: Optional[float] = None
  right_edge_clearance_m: Optional[float] = None
  lanes_from_left_edge: Optional[int] = None   # 0 = leftmost lane
  lanes_from_right_edge: Optional[int] = None  # 0 = rightmost lane
  estimated_total_lanes: Optional[int] = None
  forward_left_obstacle: bool = False
  forward_right_obstacle: bool = False
  blindspot_sensor_available: bool = False
  rear_blindspot_left_occupied: Optional[bool] = None
  rear_blindspot_right_occupied: Optional[bool] = None


class LaneEstimator:
  """Estimates ego lane position relative to road edges from modelV2 + OSM."""

  MIN_EGO_LINE_PROB = 0.45
  MIN_OUTER_LINE_PROB = 0.35
  MIN_ADJACENT_CLEARANCE_M = 2.8  # need >= 2.8 m beyond ego line for a real lane (not a narrow shoulder)
  LANE_WIDTH_NOMINAL_M = 3.55
  FORWARD_OBSTACLE_MAX_X_M = 35.0
  FORWARD_OBSTACLE_MIN_PROB = 0.45
  DEBOUNCE_FRAMES = 10            # ~0.5 s at 20 Hz to eliminate single-frame lane-count flicker

  def __init__(self) -> None:
    self._stable_left: Optional[int] = None
    self._stable_right: Optional[int] = None
    self._cand_left: Optional[int] = None
    self._cand_left_n: int = 0
    self._cand_right: Optional[int] = None
    self._cand_right_n: int = 0

  def reset_debounce(self) -> None:
    self._stable_left = None
    self._stable_right = None
    self._cand_left = None
    self._cand_left_n = 0
    self._cand_right = None
    self._cand_right_n = 0

  def _debounce(self, raw: int, side: str) -> int:
    stable = self._stable_left if side == "left" else self._stable_right
    cand = self._cand_left if side == "left" else self._cand_right
    cand_n = self._cand_left_n if side == "left" else self._cand_right_n
    if stable is None:
      stable, cand, cand_n = raw, raw, 1
    elif raw == stable:
      cand, cand_n = raw, 0
    elif raw == cand:
      cand_n += 1
      if cand_n >= self.DEBOUNCE_FRAMES:
        stable, cand_n = raw, 0
    else:
      cand, cand_n = raw, 1
    if side == "left":
      self._stable_left, self._cand_left, self._cand_left_n = stable, cand, cand_n
    else:
      self._stable_right, self._cand_right, self._cand_right_n = stable, cand, cand_n
    return stable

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
  def _mean_y(xs: Sequence[float], ys: Sequence[float], x_lo: float, x_hi: float) -> Optional[float]:
    vals = [y for x, y in zip(xs, ys) if x_lo <= x <= x_hi]
    if not vals:
      return None
    return sum(vals) / len(vals)

  def estimate(
    self,
    model,
    *,
    osm_lanes_total: Optional[int] = None,
    blindspot_sensor_available: bool = False,
    left_blindspot: Optional[bool] = None,
    right_blindspot: Optional[bool] = None,
  ) -> LaneState:
    """Estimate ego lane index, adjacent-lane presence, and forward obstacles.

    In openpilot model coordinates, +y is RIGHT and -y is LEFT.
    laneLines: [0]=outer left, [1]=ego left, [2]=ego right, [3]=outer right.
    roadEdges: [0]=left edge, [1]=right edge.
    """
    if model is None:
      return LaneState(valid=False, reason="model_missing", blindspot_sensor_available=blindspot_sensor_available)

    try:
      lines = list(model.laneLines)
      probs = [float(p) for p in model.laneLineProbs]
      edges = list(model.roadEdges)
    except (AttributeError, TypeError, ValueError):
      return LaneState(valid=False, reason="model_geometry_missing", blindspot_sensor_available=blindspot_sensor_available)

    if len(lines) < 4 or len(probs) < 4 or len(edges) < 2:
      return LaneState(valid=False, reason="model_geometry_incomplete", blindspot_sensor_available=blindspot_sensor_available)
    if not all(finite(p) and 0.0 <= p <= 1.0 for p in probs[:4]):
      return LaneState(valid=False, reason="lane_probs_invalid", blindspot_sensor_available=blindspot_sensor_available)

    ego_l = self._extract_xy(lines[1])
    ego_r = self._extract_xy(lines[2])
    out_l = self._extract_xy(lines[0])
    out_r = self._extract_xy(lines[3])
    edge_l = self._extract_xy(edges[0])
    edge_r = self._extract_xy(edges[1])
    if None in (ego_l, ego_r, edge_l, edge_r):
      return LaneState(valid=False, reason="lane_or_edge_invalid", blindspot_sensor_available=blindspot_sensor_available)

    conf_l, conf_r = probs[1], probs[2]
    if min(conf_l, conf_r) < self.MIN_EGO_LINE_PROB:
      return LaneState(
        valid=False,
        reason="ego_lane_low_confidence",
        ego_line_conf_left=round(conf_l, 2),
        ego_line_conf_right=round(conf_r, 2),
        blindspot_sensor_available=blindspot_sensor_available,
      )

    yl = self._mean_y(ego_l[0], ego_l[1], 4.0, 18.0)
    yr = self._mean_y(ego_r[0], ego_r[1], 4.0, 18.0)
    el = self._mean_y(edge_l[0], edge_l[1], 4.0, 18.0)
    er = self._mean_y(edge_r[0], edge_r[1], 4.0, 18.0)
    if None in (yl, yr, el, er):
      return LaneState(valid=False, reason="insufficient_near_samples", blindspot_sensor_available=blindspot_sensor_available)

    width = yr - yl
    if not (2.4 <= width <= 4.8):
      return LaneState(
        valid=False,
        reason="ego_lane_width_unreasonable",
        ego_lane_width_m=round(width, 2),
        blindspot_sensor_available=blindspot_sensor_available,
      )

    lane_center = 0.5 * (yl + yr)
    # Positive offset means car is shifted RIGHT of lane center.
    ego_offset = -lane_center

    # Outward clearance from each ego lane boundary to the road edge.
    left_clear = max(0.0, yl - el)
    right_clear = max(0.0, er - yr)

    # Confirm an adjacent lane using BOTH road-edge room and outer lane line confidence
    # (or wide enough road edge >= 3.3 m even if outer dashed line is briefly faded).
    outer_left_ok = probs[0] >= self.MIN_OUTER_LINE_PROB and out_l is not None
    outer_right_ok = probs[3] >= self.MIN_OUTER_LINE_PROB and out_r is not None

    left_adj = (left_clear >= self.MIN_ADJACENT_CLEARANCE_M and outer_left_ok) or left_clear >= 3.3
    right_adj = (right_clear >= self.MIN_ADJACENT_CLEARANCE_M and outer_right_ok) or right_clear >= 3.3

    # Estimate how many full lanes sit to our left/right from road edges.
    left_lanes_est = int(math.floor((left_clear + 0.45) / self.LANE_WIDTH_NOMINAL_M))
    right_lanes_est = int(math.floor((right_clear + 0.45) / self.LANE_WIDTH_NOMINAL_M))
    if not left_adj:
      left_lanes_est = 0
    elif left_lanes_est == 0:
      left_lanes_est = 1
    if not right_adj:
      right_lanes_est = 0
    elif right_lanes_est == 0:
      right_lanes_est = 1

    est_total = left_lanes_est + 1 + right_lanes_est
    if osm_lanes_total is not None and 1 <= osm_lanes_total <= 12:
      # Respect OSM lane count ceiling when road edges include wide paved shoulders
      if est_total > osm_lanes_total:
        est_total = osm_lanes_total
        # Keep the side that actually reports no adjacent lane as 0
        if not left_adj:
          left_lanes_est = 0
          right_lanes_est = max(0, est_total - 1)
        elif not right_adj:
          right_lanes_est = 0
          left_lanes_est = max(0, est_total - 1)

    # Debounce lane-edge integer estimates to suppress transient dashed-line flicker
    # observed on real highway rlogs (e.g., 13-24 spurious toggles/min without debounce).
    left_lanes_est = self._debounce(left_lanes_est, "left")
    right_lanes_est = self._debounce(right_lanes_est, "right")
    est_total = left_lanes_est + 1 + right_lanes_est
    if osm_lanes_total is not None and 1 <= osm_lanes_total <= 12 and est_total > osm_lanes_total:
      est_total = osm_lanes_total

    fwd_left = False
    fwd_right = False
    for lead in getattr(model, "leadsV3", ()):
      try:
        prob = float(getattr(lead, "prob", 0.0))
        xs = list(lead.x)
        ys = list(lead.y)
        if not xs or not ys or prob < self.FORWARD_OBSTACLE_MIN_PROB:
          continue
        x0, y0 = float(xs[0]), float(ys[0])
        if not (finite(x0) and finite(y0)) or not (0.0 < x0 <= self.FORWARD_OBSTACLE_MAX_X_M):
          continue
        # Adjacent left lane is roughly [-5.4 m, -1.6 m], right lane is [+1.6 m, +5.4 m]
        if -5.4 <= y0 <= -1.6:
          fwd_left = True
        elif 1.6 <= y0 <= 5.4:
          fwd_right = True
      except (AttributeError, TypeError, ValueError):
        continue

    return LaneState(
      valid=True,
      reason="ok",
      ego_lane_offset_m=round(ego_offset, 3),
      ego_lane_width_m=round(width, 2),
      ego_line_conf_left=round(conf_l, 2),
      ego_line_conf_right=round(conf_r, 2),
      left_adjacent_exists=left_adj,
      right_adjacent_exists=right_adj,
      left_edge_clearance_m=round(left_clear, 2),
      right_edge_clearance_m=round(right_clear, 2),
      lanes_from_left_edge=left_lanes_est,
      lanes_from_right_edge=right_lanes_est,
      estimated_total_lanes=est_total,
      forward_left_obstacle=fwd_left,
      forward_right_obstacle=fwd_right,
      blindspot_sensor_available=blindspot_sensor_available,
      rear_blindspot_left_occupied=bool(left_blindspot) if blindspot_sensor_available and left_blindspot is not None else None,
      rear_blindspot_right_occupied=bool(right_blindspot) if blindspot_sensor_available and right_blindspot is not None else None,
    )
