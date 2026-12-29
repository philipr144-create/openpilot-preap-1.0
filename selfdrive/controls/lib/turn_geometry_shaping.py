"""Rear-axle swept-path and L-entry shaping for low-speed turns.

Offline candidate addressing 2026-12-25 rolling left-turn shortcutting:
  - Previously, LowSpeedTurnGeometry._entry_ceiling() only shaped rolling RIGHT
    turns (turn_sign > 0) and returned full apex_limit immediately on rolling
    LEFT turns (turn_sign < 0), letting the model cut a diagonal sweeping arc
    across the intersection (seen on 61b--51, 61c--55, 61c--04) while stopped
    left turns (61c--27, 61c--30, 61d--03) rolled out more squarely.
  - Adds rolling LEFT L-entry shaping (not self.from_stop and turn_sign < 0):
    starts with a gentle ceiling (0.018 at low speed tapering to 0.010 at >=15 mph)
    and rolls forward 1.2-5.2 m (or 8-24 deg yaw) before releasing to full lock.
  - Keeps stopped-turn shaping conservative (only mildly tighter than live so
    stopped left turns that already behave well are not delayed across traffic).
  - Also raises the post-clamp catch-up rate (0.25 -> 0.40 1/m/s) so the wheel
    smoothly cuts in once rolled into the intersection.
"""
from __future__ import annotations
import math

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL


def _clamp(value: float, low: float, high: float) -> float:
  return max(low, min(high, value))


def _smoothstep(edge0: float, edge1: float, x: float) -> float:
  if edge1 <= edge0:
    return 1.0
  t = _clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0)
  return t * t * (3.0 - 2.0 * t)


def rear_offtrack_curvature_limit(wheelbase: float, max_offtrack_m: float) -> float:
  """Return maximum centerline curvature keeping rear-axle inward off-tracking <= max_offtrack_m."""
  if not math.isfinite(wheelbase) or not math.isfinite(max_offtrack_m) or wheelbase <= 0.0 or max_offtrack_m <= 0.0:
    return 0.10
  return (2.0 * max_offtrack_m) / (max_offtrack_m * max_offtrack_m + wheelbase * wheelbase)


def right_road_edge_clearance(model) -> float | None:
  """Minimum near-path Euclidean distance (m) from centerline to right road edge."""
  try:
    road_edges = getattr(model, "roadEdges", None)
    pos = getattr(model, "position", None)
    if road_edges is None or pos is None or len(road_edges) < 2:
      return None
    px, py = list(pos.x), list(pos.y)
    rx, ry = list(road_edges[1].x), list(road_edges[1].y)
    if len(px) < 3 or len(px) != len(py) or len(rx) < 3 or len(rx) != len(ry):
      return None
    if not all(math.isfinite(v) for v in (*px[:15], *py[:15], *rx[:20], *ry[:20])):
      return None
    min_dist = None
    for i in range(min(15, len(px))):
      if px[i] < 0.0 or px[i] > 6.5:
        continue
      d_i = min(math.hypot(px[i] - rx[j], py[i] - ry[j]) for j in range(min(20, len(rx))))
      if min_dist is None or d_i < min_dist:
        min_dist = d_i
    return min_dist
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return None


class LowSpeedTurnGeometry:
  """Shapes turn-in rollout and rear-track swept-path curvature for low-speed turns.

  Leaves highway driving, non-turning lane keeping, driver overrides, and exit
  unwinding (curvature magnitude decreasing toward zero) unmodified.
  """

  ENABLE_SPEED_MPH = 25.0
  DEFAULT_WHEELBASE_M = 2.96
  RIGHT_MAX_OFFTRACK_M = 0.47
  LEFT_MAX_OFFTRACK_M = 0.42

  STOP_ARM_SPEED_MPS = 0.25
  ROLLING_COUNT_SPEED_MPS = 0.30
  ACTIVE_CURVATURE = 0.008
  RELEASE_CURVATURE = 0.005
  ENTRY_RELEASE_START_YAW = math.radians(18.0)
  ENTRY_RELEASE_END_YAW = math.radians(36.0)

  # Rolling left L-entry rollout parameters (prevent sweeping diagonal shortcut):
  ROLLING_LEFT_START_CURV_LOW = 0.018    # <= ~6.7 mph (3.0 m/s)
  ROLLING_LEFT_START_CURV_HIGH = 0.010   # >= ~15.7 mph (7.0 m/s)
  ROLLING_LEFT_DIST_START_M = 1.2
  ROLLING_LEFT_DIST_END_M = 5.2
  ROLLING_LEFT_YAW_START_DEG = 8.0
  ROLLING_LEFT_YAW_END_DEG = 24.0

  # Conservative stop-bar L-entry rollout (stopped turns already roll out better):
  STOP_LEFT_START_CURV = 0.024
  STOP_LEFT_ROLLOUT_START_M = 0.5
  STOP_LEFT_ROLLOUT_END_M = 3.0
  STOP_RIGHT_START_CURV = 0.026
  STOP_RIGHT_ROLLOUT_START_M = 0.4
  STOP_RIGHT_ROLLOUT_END_M = 2.4
  STOP_YAW_START_DEG = 8.0
  STOP_YAW_END_DEG = 22.0
  RELEASE_RATE_PER_S = 0.40

  def __init__(self, wheelbase: float = DEFAULT_WHEELBASE_M):
    self.wheelbase = wheelbase if math.isfinite(wheelbase) and wheelbase > 0.5 else self.DEFAULT_WHEELBASE_M
    self.reset()

  def reset(self, curvature: float = 0.0) -> None:
    self.active = False
    self.turn_sign = 0
    self.from_stop = False
    self.started_stopped = False
    self.rolling_entry_limit = None
    self._was_clamped = False
    self.rollout_dist = 0.0
    self.turn_dist = 0.0
    self.turn_yaw = 0.0
    self.entry_release = 0.0
    self.prev_curvature = float(curvature) if math.isfinite(curvature) else 0.0

  def _max_apex_curvature(self, turn_sign: int, v_ego: float) -> float:
    max_offtrack = self.LEFT_MAX_OFFTRACK_M if turn_sign < 0 else self.RIGHT_MAX_OFFTRACK_M
    base_limit = rear_offtrack_curvature_limit(self.wheelbase, max_offtrack)
    finish_blend = _smoothstep(math.radians(35.0), math.radians(60.0), self.turn_yaw)
    tight_allowance = (0.011 if turn_sign < 0 else 0.007) * finish_blend
    parking_allowance = 0.012 * _clamp((1.5 - v_ego) / 1.5, 0.0, 1.0) if (v_ego < 1.5 and self.turn_yaw >= math.radians(35.0)) else 0.0
    return base_limit + max(tight_allowance, parking_allowance)

  HALF_WIDTH_M = 0.98
  RIGHT_EDGE_SAFETY_BUFFER_M = 0.20

  def _entry_ceiling(self, turn_sign: int, v_ego: float) -> tuple[float, float]:
    apex_limit = self._max_apex_curvature(turn_sign, v_ego)
    if not self.from_stop:
      if (turn_sign < 0 and v_ego >= 5.5 and self.turn_yaw < math.radians(self.ROLLING_LEFT_YAW_END_DEG)):
        # Rolling left turns (>= 12.3 mph) can cut a short sweeping diagonal
        # across the intersection instead of rolling forward then making a crisp
        # L-turn. Do not suppress very sharp committed/late requests below apex.
        yaw_prog = _smoothstep(
          math.radians(self.ROLLING_LEFT_YAW_START_DEG),
          math.radians(self.ROLLING_LEFT_YAW_END_DEG),
          self.turn_yaw,
        )
        dist_prog = _smoothstep(self.ROLLING_LEFT_DIST_START_M, self.ROLLING_LEFT_DIST_END_M, self.turn_dist)
        progress = max(yaw_prog, dist_prog)
        speed_scale = _clamp((v_ego - 5.5) / 1.5, 0.0, 1.0)
        start_curv = self.ROLLING_LEFT_START_CURV_LOW - (
          self.ROLLING_LEFT_START_CURV_LOW - self.ROLLING_LEFT_START_CURV_HIGH
        ) * speed_scale
        ceiling = start_curv + progress * max(0.0, apex_limit - start_curv)
        return min(ceiling, apex_limit), progress
      if turn_sign > 0 and v_ego >= 1.5 and self.turn_yaw < math.radians(24.0):
        yaw_prog = _smoothstep(math.radians(6.0), math.radians(22.0), self.turn_yaw)
        dist_prog = _smoothstep(0.6, 3.6, self.turn_dist)
        progress = max(yaw_prog, dist_prog)
        speed_scale = _clamp((v_ego - 3.0) / 6.0, 0.0, 1.0)
        start_curv = 0.036 - 0.016 * speed_scale
        ceiling = start_curv + progress * max(0.0, apex_limit - start_curv)
        return min(ceiling, apex_limit), progress
      return apex_limit, 1.0
    yaw_progress = _smoothstep(math.radians(self.STOP_YAW_START_DEG), math.radians(self.STOP_YAW_END_DEG), self.turn_yaw)
    if turn_sign < 0:
      dist_progress = _smoothstep(self.STOP_LEFT_ROLLOUT_START_M, self.STOP_LEFT_ROLLOUT_END_M, self.rollout_dist)
      start_curv = self.STOP_LEFT_START_CURV
    else:
      dist_progress = _smoothstep(self.STOP_RIGHT_ROLLOUT_START_M, self.STOP_RIGHT_ROLLOUT_END_M, self.rollout_dist)
      start_curv = self.STOP_RIGHT_START_CURV
    progress = max(dist_progress, yaw_progress)
    ceiling = start_curv + progress * max(0.0, apex_limit - start_curv)
    return min(ceiling, apex_limit), progress

  def update(
    self,
    desired_curvature: float,
    *,
    v_ego: float,
    actual_curvature: float,
    steering_angle_deg: float,
    left_blinker: bool,
    right_blinker: bool,
    lat_active: bool,
    steering_pressed: bool,
    city_turn_path: bool = False,
    dt: float = DT_CTRL,
    enabled: bool = True,
    model=None,
  ) -> float:
    self.rolling_entry_limit = None
    if not all(math.isfinite(x) for x in (desired_curvature, v_ego, actual_curvature, steering_angle_deg, dt)) or dt <= 0.0:
      self.reset(0.0)
      return float(desired_curvature) if math.isfinite(desired_curvature) else 0.0

    raw = float(desired_curvature)
    speed = max(0.0, float(v_ego))
    if not enabled or not lat_active or speed >= self.ENABLE_SPEED_MPH * CV.MPH_TO_MS:
      self.reset(raw)
      return raw

    one_blinker = bool(left_blinker) != bool(right_blinker)
    signal_sign = (-1 if left_blinker else 1) if one_blinker else 0

    if self.from_stop and speed > self.ROLLING_COUNT_SPEED_MPS:
      self.rollout_dist += speed * dt
      if self.rollout_dist > 8.0:
        self.from_stop = False

    if steering_pressed:
      if signal_sign != 0 or city_turn_path or self.active:
        if signal_sign != 0:
          self.turn_sign = signal_sign
        elif self.turn_sign == 0 and abs(actual_curvature) >= self.ACTIVE_CURVATURE:
          self.turn_sign = -1 if actual_curvature < 0.0 else 1
        self.active = self.turn_sign != 0
        if self.active and (abs(actual_curvature) >= self.ACTIVE_CURVATURE or abs(raw) >= self.ACTIVE_CURVATURE):
          self.turn_dist += speed * dt
          self.turn_yaw = max(0.0, self.turn_yaw + self.turn_sign * actual_curvature * speed * dt)
        self.prev_curvature = float(actual_curvature)
      else:
        self.reset(raw)
      return raw

    if (
      (signal_sign != 0 or city_turn_path)
      and speed <= self.STOP_ARM_SPEED_MPS
      and abs(actual_curvature) < 0.015
      and abs(steering_angle_deg) < 25.0
    ):
      if not self.from_stop or self.rollout_dist < 0.3:
        self.from_stop = True
        self.started_stopped = True
        self.rollout_dist = 0.0
      if not self.active:
        self.turn_dist = 0.0
        self.turn_yaw = 0.0
        self.entry_release = 0.0

    if signal_sign != 0:
      if self.turn_sign != signal_sign:
        self.turn_dist = 0.0
        self.turn_yaw = 0.0
        self.entry_release = 0.0
        if not self.from_stop:
          self.rollout_dist = 0.0
          self.started_stopped = False
      self.turn_sign = signal_sign
      self.active = True
    elif city_turn_path and abs(raw) >= self.ACTIVE_CURVATURE:
      inferred_sign = -1 if raw < 0.0 else 1
      if self.turn_sign != inferred_sign:
        self.turn_dist = 0.0
        self.turn_yaw = 0.0
        self.entry_release = 0.0
        if not self.from_stop:
          self.started_stopped = False
      self.turn_sign = inferred_sign
      self.active = True
    elif self.active:
      if (
        abs(raw) < self.RELEASE_CURVATURE
        and abs(self.prev_curvature) < self.RELEASE_CURVATURE
        and abs(steering_angle_deg) < 10.0
      ):
        self.reset(raw)
        return raw
    else:
      self.prev_curvature = raw
      return raw

    if abs(raw) >= self.ACTIVE_CURVATURE or abs(actual_curvature) >= self.ACTIVE_CURVATURE:
      self.turn_dist += speed * dt
      self.turn_yaw = max(0.0, self.turn_yaw + self.turn_sign * actual_curvature * speed * dt)

    if city_turn_path or signal_sign != 0:
      distance_release = _smoothstep(2.8, max(4.5, 1.6 * self.wheelbase), self.turn_dist)
      yaw_release = _smoothstep(self.ENTRY_RELEASE_START_YAW, self.ENTRY_RELEASE_END_YAW, self.turn_yaw)
      self.entry_release = max(self.entry_release, min(distance_release, yaw_release))

    if raw * self.turn_sign <= 0.0:
      self.prev_curvature = raw
      return raw

    prev_same_sign = self.prev_curvature * self.turn_sign > 0.0
    unwinding = prev_same_sign and abs(raw) <= abs(self.prev_curvature) + 1e-4
    if unwinding:
      self.prev_curvature = raw
      return raw

    ceiling, progress = self._entry_ceiling(self.turn_sign, speed)
    # Never collapse curvature below the current delivered steering angle on mid-turn takeover release.
    if prev_same_sign and actual_curvature * self.turn_sign > 0.0:
      ceiling = max(ceiling, min(self._max_apex_curvature(self.turn_sign, speed), abs(actual_curvature)))
    # Preserve immediate full authority on mid-turn takeover releases already past entry (>0.030)
    # or urgent tight left requests (>0.075).
    if (not self.from_stop and self.turn_sign < 0
        and (abs(actual_curvature) >= 0.030 or abs(raw) >= 0.075)):
      ceiling = max(ceiling, self._max_apex_curvature(self.turn_sign, speed))
    mag = min(abs(raw), ceiling)
    mag += self.entry_release * (abs(raw) - mag)

    if (
      self.turn_sign > 0
      and model is not None
      and self.turn_yaw < math.radians(24.0)
      and self.turn_dist < 5.0
    ):
      edge_dist = right_road_edge_clearance(model)
      edge_stds = getattr(model, "roadEdgeStds", None)
      std_ok = (
        edge_stds is None
        or len(edge_stds) < 2
        or not math.isfinite(edge_stds[1])
        or float(edge_stds[1]) <= 1.25
      )
      envelope = self.HALF_WIDTH_M + self.RIGHT_EDGE_SAFETY_BUFFER_M
      if std_ok and edge_dist is not None and edge_dist < envelope + self.RIGHT_MAX_OFFTRACK_M:
        avail_offtrack = max(0.08, edge_dist - envelope)
        edge_limit = max(0.020, rear_offtrack_curvature_limit(self.wheelbase, avail_offtrack))
        mag = min(mag, edge_limit)

    geometry_clamped = mag < abs(raw) - 1e-6
    prev_mag = abs(self.prev_curvature) if prev_same_sign else 0.0

    if prev_same_sign and mag < prev_mag:
      mag = max(mag, prev_mag - 0.20 * dt)

    if self.turn_dist < 2.5 and not self._was_clamped:
      entry_rate = (0.55 + 0.30 * progress) if self.from_stop else 0.80
      mag = min(mag, prev_mag + entry_rate * dt)
    elif self._was_clamped or geometry_clamped:
      mag = min(mag, prev_mag + self.RELEASE_RATE_PER_S * dt)

    self._was_clamped = geometry_clamped or (self._was_clamped and mag < abs(raw) - 1e-5)

    shaped = self.turn_sign * mag
    if (city_turn_path and signal_sign == self.turn_sign and not self.started_stopped
        and speed >= 1.5 and self.turn_yaw < self.ENTRY_RELEASE_END_YAW
        and 0.0 < mag < abs(raw)):
      self.rolling_entry_limit = shaped
    self.prev_curvature = shaped
    return shaped

  def rolling_entry_rate(self, v_ego: float, rate_in_end: float = 0.32) -> float | None:
    if not self.active or self.turn_sign == 0 or self.from_stop or not math.isfinite(v_ego) or v_ego < 5.2:
      return None
    yaw_prog = _smoothstep(math.radians(5.0), math.radians(22.0), self.turn_yaw)
    dist_prog = min(
      _smoothstep(math.radians(2.0), math.radians(8.0), self.turn_yaw),
      _smoothstep(3.0, 11.0, self.turn_dist),
    )
    prog = max(yaw_prog, dist_prog)
    r0 = 0.18 - 0.12 * _smoothstep(5.2, 6.2, float(v_ego))
    return r0 + prog * max(0.0, float(rate_in_end) - r0)

  def constrain_rolling_entry(self, request: float) -> float:
    limit = self.rolling_entry_limit
    if limit is not None and limit * request > 0.0 and abs(request) > abs(limit):
      return limit
    return request
