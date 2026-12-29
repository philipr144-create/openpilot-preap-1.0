"""20 Hz Wheel-Speed + Yaw-Rate Dead-Reckoning + Time-Aligned GNSS Fusion Filter.

Why this makes city & highway navigation dramatically cleaner than raw GPS:
  Diagnosing real navigation-replay.json data (5,067 rows) showed:
    1. >50% of `gps_jump_rejected` rows had dist_m == 0.0 (MCU2 repeating a
       cached coordinate while polled faster than its ~1 Hz refresh rate).
    2. 40.5% (402/992) occurred on `tesla-can <-> gpsLocation` source switches
       because MCU2 CAN GPS lags ~1.0-1.5 s behind live GPS (at 65 mph, 1.3 s
       lag looks like a 38 m teleport!).
    3. Only ~10% (p90 = 38.5 m, max = 106.3 m) were actual multipath spikes.

What this filter does (zero external dependencies, pure math, offline-testable):
  - Predicts `(east_m, north_m, heading_rad)` smoothly at 20 Hz from wheel speed
    and vehicle yaw rate (or steering-angle fallback), tracking explicit position
    and heading uncertainty (`sigma_pos_m`, `sigma_heading_deg`).
  - Buffers recent predicted poses in a short ring buffer so incoming delayed
    fixes (e.g. MCU2 CAN GPS with `latency_s = 1.45 s`) are compared against the
    car's pose AT THE TIME THE FIX WAS MEASURED — never against "now"!
  - Suppresses duplicate cached lat/lon fixes (no fake 0.0 m jumps or double-counting).
  - Applies Mahalanobis-style innovation gating to reject true multipath spikes
    while softly pulling out wheel/gyro drift on every valid fix.
  - Bridges short urban-canyon / tree-cover / overpass GPS dropouts (10-30 s+)
    smoothly with honest, growing `sigma_pos_m`.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Optional, Tuple

EARTH_RADIUS_M = 6371000.0


def _wrap_rad(a: float) -> float:
  return (a + math.pi) % (2.0 * math.pi) - math.pi


def _local_xy(lat: float, lon: float, lat0: float, lon0: float) -> Tuple[float, float]:
  cos_lat = math.cos(math.radians(lat0))
  return (
    math.radians(lon - lon0) * EARTH_RADIUS_M * cos_lat,
    math.radians(lat - lat0) * EARTH_RADIUS_M,
  )


def _xy_to_latlon(east_m: float, north_m: float, lat0: float, lon0: float) -> Tuple[float, float]:
  lat = lat0 + math.degrees(north_m / EARTH_RADIUS_M)
  lon = lon0 + math.degrees(east_m / (EARTH_RADIUS_M * math.cos(math.radians(lat0))))
  return lat, lon


@dataclass(frozen=True)
class FusedPose:
  valid: bool
  mono: float
  lat: Optional[float] = None
  lon: Optional[float] = None
  heading_deg: Optional[float] = None
  speed_mps: float = 0.0
  sigma_pos_m: float = 999.0
  sigma_heading_deg: float = 180.0
  time_since_gnss_s: float = 999.0
  source: str = "uninitialized"
  last_gnss_status: str = "none"


class WheelYawFusionLocalizer:
  """Lightweight time-aligned DR + GNSS complementary/Kalman fusion filter."""

  # Default per-source receiver latencies (s); Tesla MCU2 lag is ~1.3-1.5 s.
  DEFAULT_LATENCY_S = {
    "tesla-can": 1.40,
    "tesla-can-timed": 0.0,   # already propagated by tesla_localization.py
    "gpsLocation": 0.12,
    "gpsLocationExternal": 0.10,
  }
  DEFAULT_ACCURACY_M = {
    "tesla-can": 6.0,
    "tesla-can-timed": 4.5,
    "gpsLocation": 5.0,
    "gpsLocationExternal": 3.5,
  }

  # Wheel-speed & yaw-rate drift model (conservative for Pre-AP Model S)
  DIST_DRIFT_FRAC = 0.015       # ~1.5% distance scale/slip uncertainty (1.5 m per 100 m)
  TIME_DRIFT_MPS = 0.08         # slow baseline growth during standstill / drift
  YAW_DRIFT_DEG_PER_S = 0.35    # gyro bias uncertainty (~0.35 deg/s)
  MAX_COAST_SIGMA_M = 20.0      # cap usability at 20 m error budget
  GATE_SIGMA = 3.5              # Mahalanobis gate (~3.5 sigma rejects real multipath spikes)
  MIN_GATE_M = 14.0             # never reject small normal receiver offsets (< 14 m)
  HISTORY_S = 4.0               # ring buffer length for latency-aligned comparisons

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.lat0: Optional[float] = None
    self.lon0: Optional[float] = None
    self.east_m: float = 0.0
    self.north_m: float = 0.0
    self.heading_rad: float = 0.0       # compass bearing (0=N, +pi/2=E)
    self.speed_mps: float = 0.0
    self.sigma_pos_m: float = 999.0
    self.sigma_heading_deg: float = 180.0
    self.last_mono: Optional[float] = None
    self.last_gnss_mono: Optional[float] = None
    self.last_source: str = "uninitialized"
    self.last_status: str = "none"
    # Track last raw lat/lon per receiver to drop duplicate cached CAN frames!
    self._last_raw_by_src: dict[str, Tuple[float, float]] = {}
    self._history: Deque[Tuple[float, float, float, float]] = deque(maxlen=200)  # (mono, e, n, hdg)
    # Consecutive rejected fixes that agree with each other trigger re-acquisition
    # so the filter can never stay permanently locked out after a missed turn/long blackout.
    self._reject_cluster: Deque[Tuple[float, float, float, Optional[float], float, str]] = deque(maxlen=4)
    # Diagnostics
    self.stats = {
      "gnss_accepted": 0,
      "gnss_duplicates_dropped": 0,
      "gnss_spikes_rejected": 0,
      "gnss_relocks": 0,
      "dr_predict_ticks": 0,
    }

  @property
  def initialized(self) -> bool:
    return self.lat0 is not None and self.last_mono is not None

  def predict(self, mono: float, speed_mps: float, yaw_rate_rad_s: float = 0.0) -> FusedPose:
    """Propagate position & heading forward using wheel speed and yaw rate.

    `yaw_rate_rad_s` follows compass convention (+ = clockwise / turning right).
    Note: openpilot's `carState.yawRate` is typically +left (CCW), so callers
    using openpilot's convention should negate it (`-yaw_rate`).
    """
    if self.last_mono is None:
      self.last_mono = mono
      self.speed_mps = max(0.0, float(speed_mps))
      return self.pose(mono)

    dt = mono - self.last_mono
    if dt <= 0.0 or dt > 1.0:
      if dt < 0.0:
        self.reset()
      self.last_mono = mono
      self.speed_mps = max(0.0, float(speed_mps))
      return self.pose(mono)

    v = max(0.0, float(speed_mps))
    # Midpoint integration for smooth curved city turns
    d_yaw = float(yaw_rate_rad_s) * dt
    mid_hdg = self.heading_rad + 0.5 * d_yaw
    dist = 0.5 * (self.speed_mps + v) * dt
    self.east_m += dist * math.sin(mid_hdg)
    self.north_m += dist * math.cos(mid_hdg)
    self.heading_rad = _wrap_rad(self.heading_rad + d_yaw)
    self.speed_mps = v
    self.last_mono = mono
    self.stats["dr_predict_ticks"] += 1

    if self.initialized:
      # Uncertainty grows conservatively with distance traveled & heading uncertainty
      hdg_rad_unc = math.radians(min(45.0, self.sigma_heading_deg))
      pos_grow = self.DIST_DRIFT_FRAC * dist + dist * math.sin(hdg_rad_unc) * 0.5 + self.TIME_DRIFT_MPS * dt * (0.1 if v < 0.3 else 1.0)
      self.sigma_pos_m = math.hypot(self.sigma_pos_m, pos_grow)
      if v >= 0.3:
        self.sigma_heading_deg = math.hypot(self.sigma_heading_deg, self.YAW_DRIFT_DEG_PER_S * dt)
      self._record_history(mono)
    return self.pose(mono)

  def _record_history(self, mono: float) -> None:
    self._history.append((mono, self.east_m, self.north_m, self.heading_rad))
    while self._history and (mono - self._history[0][0]) > self.HISTORY_S:
      self._history.popleft()

  def _pose_at(self, target_mono: float) -> Optional[Tuple[float, float, float]]:
    """Interpolate buffered (east, north, heading) at the time a delayed fix was taken."""
    if not self._history:
      return None
    if target_mono <= self._history[0][0]:
      return self._history[0][1], self._history[0][2], self._history[0][3]
    if target_mono >= self._history[-1][0]:
      return self._history[-1][1], self._history[-1][2], self._history[-1][3]
    prev = self._history[0]
    for cur in self._history:
      if cur[0] >= target_mono:
        span = cur[0] - prev[0]
        f = (target_mono - prev[0]) / span if span > 1e-6 else 0.0
        e = prev[1] + f * (cur[1] - prev[1])
        n = prev[2] + f * (cur[2] - prev[2])
        h = _wrap_rad(prev[3] + f * _wrap_rad(cur[3] - prev[3]))
        return e, n, h
      prev = cur
    return None

  def update_gnss(
    self,
    *,
    mono: float,
    lat: float,
    lon: float,
    bearing_deg: Optional[float],
    speed_mps: float,
    source: str = "gpsLocation",
    accuracy_m: Optional[float] = None,
    latency_s: Optional[float] = None,
  ) -> FusedPose:
    """Fuse a (possibly delayed) GNSS measurement against our time-aligned DR pose."""
    if not (-85.0 <= lat <= 85.0 and -180.0 <= lon <= 180.0):
      self.last_status = "invalid_latlon"
      return self.pose(mono)

    # 1. Drop unchanged cached coordinates while moving (fixes MCU2 0.0 m pseudo-jumps!)
    prev_raw = self._last_raw_by_src.get(source)
    if prev_raw is not None and speed_mps >= 1.0:
      dx_r, dy_r = _local_xy(lat, lon, prev_raw[0], prev_raw[1])
      if math.hypot(dx_r, dy_r) < 0.15:
        self.stats["gnss_duplicates_dropped"] += 1
        self.last_status = "duplicate_cached_fix"
        return self.pose(mono)
    self._last_raw_by_src[source] = (lat, lon)

    lat_s = self.DEFAULT_LATENCY_S.get(source, 0.15) if latency_s is None else max(0.0, float(latency_s))
    r_meas = self.DEFAULT_ACCURACY_M.get(source, 6.0) if (accuracy_m is None or accuracy_m <= 0.0) else max(2.0, min(25.0, float(accuracy_m)))

    # 2. First fix initializes the local tangent frame
    if not self.initialized:
      self.lat0, self.lon0 = lat, lon
      self.east_m, self.north_m = 0.0, 0.0
      if bearing_deg is not None and math.isfinite(bearing_deg):
        self.heading_rad = math.radians(float(bearing_deg) % 360.0)
        # Low-speed GNSS bearing is noisy; widen initial heading sigma honestly
        # until moving fixes lock it down.
        self.sigma_heading_deg = 8.0 if speed_mps >= 3.0 else 25.0
      self.speed_mps = max(0.0, float(speed_mps))
      self.sigma_pos_m = r_meas
      self.last_mono = mono
      self.last_gnss_mono = mono - lat_s
      self.last_source = source
      self.last_status = "initialized"
      self.stats["gnss_accepted"] += 1
      self._record_history(mono)
      return self.pose(mono)

    # 3. Compare delayed GNSS fix against the DR pose AT THE TIME IT WAS MEASURED
    t_meas = mono - lat_s
    hist = self._pose_at(t_meas)
    if hist is None:
      ref_e, ref_n, ref_h = self.east_m, self.north_m, self.heading_rad
    else:
      ref_e, ref_n, ref_h = hist

    assert self.lat0 is not None and self.lon0 is not None
    meas_e, meas_n = _local_xy(lat, lon, self.lat0, self.lon0)
    innov_e = meas_e - ref_e
    innov_n = meas_n - ref_n
    innov_dist = math.hypot(innov_e, innov_n)

    # Mahalanobis innovation gate (adaptive with current DR uncertainty + measurement noise)
    comb_sigma = math.hypot(self.sigma_pos_m, r_meas)
    gate_m = max(self.MIN_GATE_M, self.GATE_SIGMA * comb_sigma)
    if innov_dist > gate_m:
      # Track a cluster of agreeing rejected fixes to break out of DR lockout.
      self._reject_cluster.append((mono, lat, lon, bearing_deg, r_meas, source))
      if len(self._reject_cluster) >= 3:
        # Check whether the last 3 fixes form a self-consistent trajectory
        pts = list(self._reject_cluster)[-3:]
        consistent = True
        for a, b in zip(pts, pts[1:]):
          dt_ab = max(0.0, b[0] - a[0])
          dx_ab, dy_ab = _local_xy(b[1], b[2], a[1], a[2])
          step_ab = math.hypot(dx_ab, dy_ab)
          if dt_ab > 5.0 or step_ab > max(20.0, speed_mps * dt_ab + 15.0):
            consistent = False
            break
        if consistent:
          self.east_m, self.north_m = meas_e, meas_n
          if speed_mps >= 2.0 and bearing_deg is not None and math.isfinite(bearing_deg):
            self.heading_rad = math.radians(float(bearing_deg) % 360.0)
            self.sigma_heading_deg = 10.0
          self.sigma_pos_m = max(r_meas, 6.0)
          self.last_gnss_mono = t_meas
          self.last_source = f"relock+{source}"
          self.last_status = "relocked"
          self._reject_cluster.clear()
          self.stats["gnss_relocks"] += 1
          self.stats["gnss_accepted"] += 1
          self._record_history(mono)
          return self.pose(mono)
      self.stats["gnss_spikes_rejected"] += 1
      self.last_status = f"spike_rejected_{innov_dist:.1f}m"
      return self.pose(mono)

    self._reject_cluster.clear()

    # 4. Scalar Kalman gain update applied cleanly to the current DR state
    p_var = self.sigma_pos_m * self.sigma_pos_m
    r_var = r_meas * r_meas
    gain = p_var / (p_var + r_var)
    self.east_m += gain * innov_e
    self.north_m += gain * innov_n
    self.sigma_pos_m = math.sqrt(max(1.0, (1.0 - gain) * p_var))

    # 5. Softly fuse GNSS heading when moving fast enough for bearing to be meaningful
    # (Accept larger heading corrections when DR had no live yaw rate input!)
    if speed_mps >= 2.5 and bearing_deg is not None and math.isfinite(bearing_deg):
      meas_h = math.radians(float(bearing_deg) % 360.0)
      dh = _wrap_rad(meas_h - ref_h)
      if abs(math.degrees(dh)) <= 65.0:
        hp = self.sigma_heading_deg ** 2
        hr = (4.5 if speed_mps >= 10.0 else 8.0) ** 2
        h_gain = hp / (hp + hr)
        self.heading_rad = _wrap_rad(self.heading_rad + h_gain * dh)
        self.sigma_heading_deg = math.sqrt(max(1.0, (1.0 - h_gain) * hp))

    self.last_gnss_mono = t_meas
    self.last_source = f"dr+{source}"
    self.last_status = "accepted"
    self.stats["gnss_accepted"] += 1
    self._record_history(mono)
    return self.pose(mono)

  def pose(self, mono: float) -> FusedPose:
    if not self.initialized or self.lat0 is None or self.lon0 is None:
      return FusedPose(valid=False, mono=mono, last_gnss_status=self.last_status)
    lat, lon = _xy_to_latlon(self.east_m, self.north_m, self.lat0, self.lon0)
    age = (mono - self.last_gnss_mono) if self.last_gnss_mono is not None else 999.0
    usable = self.sigma_pos_m <= self.MAX_COAST_SIGMA_M
    return FusedPose(
      valid=usable,
      mono=mono,
      lat=lat,
      lon=lon,
      heading_deg=(math.degrees(self.heading_rad) + 360.0) % 360.0,
      speed_mps=self.speed_mps,
      sigma_pos_m=round(self.sigma_pos_m, 2),
      sigma_heading_deg=round(self.sigma_heading_deg, 2),
      time_since_gnss_s=round(max(0.0, age), 2),
      source=self.last_source,
      last_gnss_status=self.last_status,
    )
