"""Vehicle-aware trajectory feasibility checks for Pre-AP Tesla Model S.

Pure math, zero I/O, zero extra processes/sockets. Uses the real Pre-AP
EPAS and regen-only braking bounds from `opendbc.car.tesla.values`:
  - EPAS angle fault ceiling: 360 deg (advisory margin 340 deg)
  - EPAS angle rate limit: 5 deg / 20 ms frame @ 50 Hz = 250 deg/s
  - Lateral accel comfort: 2.3 m/s^2 (max safe margin 3.2 vs ~3.6 m/s^2 ISO)
  - Pre-AP regen-only braking comfort: -2.0 m/s^2
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional

EPAS_MAX_ANGLE_DEG = 360.0
EPAS_ADVISORY_ANGLE_DEG = 330.0
EPAS_MAX_ANGLE_RATE_DEG_S = 250.0  # 5 deg / 20 ms frame
EPAS_SAFE_RATE_DEG_S = 210.0       # 84% margin
COMFORT_LAT_ACCEL_MPS2 = 2.3
MAX_SAFE_LAT_ACCEL_MPS2 = 3.2
PREAP_REGEN_COMFORT_DECEL_MPS2 = -2.0


@dataclass(frozen=True)
class FeasibilityResult:
  feasible: bool
  feasible_speed_mps: Optional[float]
  pred_steer_deg: float
  pred_steer_rate_deg_s: float
  required_decel_mps2: Optional[float]
  brake_required: bool
  reason: str


def _finite(x) -> bool:
  return type(x) in (int, float) and math.isfinite(x)


def evaluate_trajectory_feasibility(
  peak_curvature: float,
  v_ego_mps: float,
  steer_ratio: Optional[float] = None,
  wheelbase: Optional[float] = None,
  actual_steer_deg: float = 0.0,
  distance_m: Optional[float] = None,
  comfort_lat_accel: float = COMFORT_LAT_ACCEL_MPS2,
) -> FeasibilityResult:
  """Check whether predicted turn curvature fits Pre-AP EPAS and regen limits."""
  if not (_finite(peak_curvature) and _finite(v_ego_mps)) or v_ego_mps < 0.0:
    return FeasibilityResult(False, None, 0.0, 0.0, None, False, "INVALID_INPUT")

  abs_k = abs(float(peak_curvature))
  v = max(0.0, float(v_ego_mps))
  if abs_k < 1e-4:
    return FeasibilityResult(True, None, 0.0, 0.0, None, False, "OK")

  sr = float(steer_ratio) if (_finite(steer_ratio) and steer_ratio > 0.0) else 15.0
  wb = float(wheelbase) if (_finite(wheelbase) and wheelbase > 0.0) else 2.959
  act_deg = float(actual_steer_deg) if _finite(actual_steer_deg) else 0.0

  # Bicycle-model steering angle demand at peak curvature.
  pred_deg = math.degrees(math.atan(abs_k * wb)) * sr
  lat_cap_v = math.sqrt(max(0.5, float(comfort_lat_accel)) / abs_k)
  safe_lat_v = math.sqrt(MAX_SAFE_LAT_ACCEL_MPS2 / abs_k)

  # Estimate required EPAS steering slew rate over approach/entry time.
  if _finite(distance_m) and distance_m > 0.5 and v > 0.5:
    lead_s = max(0.4, min(3.0, float(distance_m) / v))
  else:
    lead_s = 1.0
  delta_deg = abs(pred_deg - abs(act_deg))
  pred_rate = delta_deg / lead_s

  feasible_v = lat_cap_v
  reason = "OK"
  feasible = True

  if pred_deg > EPAS_ADVISORY_ANGLE_DEG:
    # Near physical rack fault limit: clamp entry speed gently to <= 8 mph.
    feasible_v = min(feasible_v, 3.6)
    feasible = False
    reason = "STEER_ANGLE_LIMIT"
  elif pred_rate > EPAS_SAFE_RATE_DEG_S and delta_deg > 1.0:
    # Scale max feasible speed so steer slew fits inside EPAS rate envelope.
    rate_scale = EPAS_SAFE_RATE_DEG_S / pred_rate
    feasible_v = min(feasible_v, max(2.5, v * rate_scale))
    feasible = pred_rate <= EPAS_MAX_ANGLE_RATE_DEG_S
    reason = "STEER_RATE_LIMIT"
  elif v * v * abs_k > MAX_SAFE_LAT_ACCEL_MPS2:
    feasible_v = min(feasible_v, safe_lat_v)
    feasible = False
    reason = "LAT_ACCEL_LIMIT"

  req_decel: Optional[float] = None
  brake_req = False
  if _finite(distance_m) and distance_m > 1.0 and v > feasible_v + 0.5:
    req_decel = (feasible_v * feasible_v - v * v) / (2.0 * float(distance_m))
    if req_decel < PREAP_REGEN_COMFORT_DECEL_MPS2:
      brake_req = True
      if reason == "OK":
        reason = "REGEN_BRAKE_LIMIT"
      feasible = False

  return FeasibilityResult(
    feasible=feasible,
    feasible_speed_mps=round(feasible_v, 3),
    pred_steer_deg=round(pred_deg, 1),
    pred_steer_rate_deg_s=round(pred_rate, 1),
    required_decel_mps2=round(req_decel, 2) if req_decel is not None else None,
    brake_required=brake_req,
    reason=reason,
  )
