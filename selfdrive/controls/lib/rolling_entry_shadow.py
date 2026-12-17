"""Read-only shadow evaluator for experimental distance-weighted rolling city turns.

Never modifies steering, desired curvature, or actuator commands. All outputs
are telemetry/diagnostic only (`steering_modified=False`, `geometry_verified=False`).
"""
import math

from openpilot.common.constants import CV


def _interp(xs: list[float], ys: list[float], x: float) -> float:
  if x <= xs[0]:
    return ys[0]
  if x >= xs[-1]:
    return ys[-1]
  for i in range(len(xs) - 1):
    if xs[i] <= x <= xs[i + 1]:
      span = xs[i + 1] - xs[i]
      if span <= 0.0:
        return ys[i]
      return ys[i] + (ys[i + 1] - ys[i]) * (x - xs[i]) / span
  return ys[-1]


def _rolling_profiles(forecast: list[float], speeds: list[float], direction: int):
  """Transfer yaw from the early rise to the late rise, weighted by travel distance."""
  k = [direction * value for value in forecast]
  if not k or min(k) < 0.0:
    return
  first_fall = next((i for i, (a, b) in enumerate(zip(k, k[1:])) if a > b + 1e-12), len(k) - 1)
  peak = max(k[:first_fall + 1])
  end = next(i for i, x in enumerate(k) if x >= peak - 1e-12)
  if peak <= 0.0 or end < 3:
    return
  weight = [v * (1.0 - v / peak) for v in k[:end]]
  total = sum(speeds[:end])
  if total <= 0.0:
    return
  distance = 0.0
  stations = []
  for v in speeds[:end]:
    stations.append((distance + 0.5 * v) / total)
    distance += v
  mass = sum(v * w for v, w in zip(speeds, weight))
  if mass <= 0.0:
    return
  center = sum(s * v * w for s, v, w in zip(stations, speeds, weight)) / mass
  for gain in (0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875, 1.0):
    rise = [a + gain * w * (s - center) for a, w, s in zip(k, weight, stations)]
    if min(rise) < 0.0 or max(rise) > peak or any(a > b + 1e-12 for a, b in zip(rise, rise[1:] + [k[end]])):
      continue
    yield tuple(direction * a for a in rise) + tuple(forecast[end:])


def _epas_first_order(commands: tuple[float, ...], dt: float = 0.1, tau: float = 0.14) -> tuple[float, ...]:
  if not commands or tau <= 0.0:
    return commands
  alpha = 1.0 - math.exp(-dt / tau)
  out = [commands[0]]
  for cmd in commands[1:]:
    out.append(out[-1] + alpha * (cmd - out[-1]))
  return tuple(out)


class RollingEntryShadow:
  """Evaluate experimental rolling-entry redistribution in shadow mode only."""

  ENABLE_SPEED_MPH = 22.0
  SAMPLE_DT = 0.1
  EPAS_TAU_S = 0.14

  def __init__(self):
    self.last_result = None
    self.last_frame = None

  def reset(self) -> None:
    self.last_result = None

  def update(
    self,
    model,
    *,
    v_ego: float,
    actual_curvature: float,
    requested_curvature: float,
    clipped_curvature: float,
    rolling_entry_limit: float | None,
    started_stopped: bool,
    city_turn_path: bool,
    one_blinker: bool,
    steering_pressed: bool,
    lat_active: bool,
    enabled: bool,
  ) -> dict | None:
    if (
      not enabled
      or not lat_active
      or steering_pressed
      or started_stopped
      or not (city_turn_path or one_blinker)
      or not all(math.isfinite(x) for x in (v_ego, actual_curvature, requested_curvature, clipped_curvature))
      or not (1.5 <= v_ego < self.ENABLE_SPEED_MPH * CV.MPH_TO_MS)
    ):
      self.reset()
      return None

    frame_id = getattr(model, 'frameId', None)
    if frame_id is not None and frame_id == self.last_frame and self.last_result is not None:
      return self.last_result

    result = {
      'version': 1,
      'mode': 'shadow_only',
      'frame': frame_id,
      'geometry_verified': False,
      'steering_modified': False,
      'reason': 'model_boundaries_unverified',
      'rolling_limit_active': rolling_entry_limit is not None,
      'rolling_limit_clamped': (
        rolling_entry_limit is not None
        and rolling_entry_limit * requested_curvature > 0.0
        and abs(requested_curvature) > abs(rolling_entry_limit) + 1e-6
      ),
      'candidate_count': 0,
      'shadow_early_delta_k': 0.0,
      'shadow_epas_peak_k': None,
      'road_edges_straight_only': None,
      'road_edge_stds': None,
      'lane_line_probs': None,
    }

    try:
      pos = getattr(model, 'position', None)
      ori = getattr(model, 'orientation', None)
      if pos is None or ori is None:
        result['reason'] = 'model_missing'
        self.last_result = result
        self.last_frame = frame_id
        return result

      ts = list(pos.t)
      xs = list(pos.x)
      ys = list(pos.y)
      yaws = list(ori.z)
      if (
        len(ts) < 6 or len(xs) != len(ts) or len(ys) != len(ts) or len(yaws) != len(ts)
        or not all(math.isfinite(v) for v in (*ts, *xs, *ys, *yaws))
        or any(b <= a for a, b in zip(ts, ts[1:]))
        or ts[-1] < 2.0
      ):
        result['reason'] = 'invalid_model_trajectory'
        self.last_result = result
        self.last_frame = frame_id
        return result

      # Inspect whether model roadEdges track the turning path or stay straight-through X_IDXS.
      road_edges = getattr(model, 'roadEdges', None)
      if road_edges is not None and len(road_edges) >= 2:
        rx0, ry0 = list(road_edges[0].x), list(road_edges[0].y)
        rx1, ry1 = list(road_edges[1].x), list(road_edges[1].y)
        if (len(rx0) >= 4 and len(rx0) == len(ry0) and len(rx1) >= 4 and len(rx1) == len(ry1)
            and all(math.isfinite(v) for v in (*rx0, *ry0, *rx1, *ry1))):
          # Compare final path lateral offset against roadEdges span
          max_path_y = max(abs(y) for y in ys)
          max_edge_y = max(max(abs(y) for y in ry0), max(abs(y) for y in ry1))
          result['road_edges_straight_only'] = bool(max_path_y > 8.0 and max_edge_y < 0.5 * max_path_y)
      edge_stds = getattr(model, 'roadEdgeStds', None)
      if edge_stds is not None:
        stds = [float(s) for s in list(edge_stds)]
        if stds and all(math.isfinite(s) for s in stds):
          result['road_edge_stds'] = [round(s, 3) for s in stds[:2]]
      probs = getattr(model, 'laneLineProbs', None)
      if probs is not None:
        ps = [float(p) for p in list(probs)]
        if ps and all(math.isfinite(p) for p in ps):
          result['lane_line_probs'] = [round(p, 3) for p in ps[:4]]

      # Resample model trajectory at 0.1 s intervals over the available horizon (up to 4.5 s).
      horizon_s = min(4.5, ts[-1])
      n_steps = int(horizon_s / self.SAMPLE_DT)
      if n_steps < 5:
        result['reason'] = 'horizon_too_short'
        self.last_result = result
        self.last_frame = frame_id
        return result

      forecast = []
      speeds = []
      for i in range(n_steps):
        t0 = i * self.SAMPLE_DT
        t1 = (i + 1) * self.SAMPLE_DT
        x0, y0, yaw0 = _interp(ts, xs, t0), _interp(ts, ys, t0), _interp(ts, yaws, t0)
        x1, y1, yaw1 = _interp(ts, xs, t1), _interp(ts, ys, t1), _interp(ts, yaws, t1)
        ds = math.hypot(x1 - x0, y1 - y0)
        spd = max(1.5, ds / self.SAMPLE_DT)
        dyaw = math.remainder(yaw1 - yaw0, math.tau)
        curv = dyaw / max(ds, 0.15)
        forecast.append(curv)
        speeds.append(spd)

      net_yaw = sum(v * k * self.SAMPLE_DT for v, k in zip(speeds, forecast))
      if abs(net_yaw) < math.radians(10.0):
        result['reason'] = 'no_turn_horizon'
        self.last_result = result
        self.last_frame = frame_id
        return result

      direction = 1 if net_yaw > 0.0 else -1
      profiles = list(_rolling_profiles(forecast, speeds, direction))
      result['candidate_count'] = len(profiles)
      if profiles:
        # Summarize the strongest candidate's first-second entry reduction and 1st-order EPAS peak.
        cand = profiles[-1]
        early_n = min(10, len(cand))
        deltas = [cand[i] - forecast[i] for i in range(early_n)]
        # Most negative signed delta in turn direction (reduction of early turn-in)
        worst_early = min(deltas, key=lambda d: direction * d)
        result['shadow_early_delta_k'] = round(worst_early, 6)
        epas = _epas_first_order(cand, dt=self.SAMPLE_DT, tau=self.EPAS_TAU_S)
        result['shadow_epas_peak_k'] = round(max(epas, key=abs), 6)
      else:
        result['reason'] = 'no_monotonic_rise_profile'
    except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
      result['reason'] = 'model_parse_error'

    self.last_result = result
    self.last_frame = frame_id
    return result
