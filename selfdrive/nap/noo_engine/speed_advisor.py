"""Experimental-Mode-aware exit & maneuver speed advisor for Pre-AP Model S.

Directly mirrors openpilot-preap-1.0's longitudinal_planner.py contracts:
  - Exit ramp speed target: 15.65 m/s (~35 mph) for off ramps, 20.1 m/s (~45 mph)
    for slight forks (from turn_context.route_reference_speed).
  - Deceleration envelope: sqrt(target^2 + 2 * a_plan * max(0, dist - buffer)),
    buffer=30 m for exits, 20 m for turns, 10 m for arrival.
  - Piggybacks cleanly on Experimental Mode's `approaching_ceiling` arbitration
    (`min(model_accel, mpc_accel)`): vision decel for leads/stops/curves and map
    exit deceleration always let the MORE conservative request win.
  - Pre-AP Tesla Model S is REGEN-ONLY (~-2.5 m/s^2 max, NO friction brakes).
    When required deceleration exceeds REGEN_ALERT_MPS2 (-2.0 m/s^2), raises
    `driver_brake_alert=True` so the driver knows to step in.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Tuple

try:
  from .route_plan import RouteStep
except ImportError:
  from route_plan import RouteStep  # type: ignore[no-redef]


REGEN_MAX_DECEL_MPS2 = -2.5
REGEN_ALERT_MPS2 = -2.0
PLAN_DECEL_MPS2 = 1.0
COMFORT_LAT_ACCEL_MPS2 = 1.8
CRUISE_ACCEL_KP = 0.6
MAX_CRUISE_ACCEL_MPS2 = 0.85


@dataclass(frozen=True)
class SpeedAdvice:
  v_cruise_cap_mps: float
  a_mpc_target_mps2: float
  a_output_mps2: float
  exp_mode_hint: bool
  exp_arbiter_state: str          # CRUISE | VERIFIED_EXIT | VERIFIED_MODEL | VERIFIED_LEAD | STOP
  approaching_ceiling: bool
  driver_brake_alert: bool
  required_decel_mps2: Optional[float]
  maneuver_target_mps: Optional[float]
  reason: str


class SpeedAdvisor:
  """Coordinates map exit/turn speed caps with Experimental Mode vision decel."""

  EXIT_SPEED_MPS = 15.65          # ~35 mph (matches turn_context.route_reference_speed)
  FORK_SPEED_MPS = 20.1           # ~45 mph (matches turn_context.route_reference_speed)
  CITY_TURN_SPEED_MPS = 7.0       # ~15.7 mph
  END_OF_ROAD_SPEED_MPS = 5.0     # ~11.2 mph
  ARRIVAL_SPEED_MPS = 3.0         # ~6.7 mph

  @classmethod
  def reference_speed_mps(cls, step: Optional[RouteStep]) -> Tuple[Optional[float], float]:
    if step is None:
      return None, 0.0
    k = step.maneuver_type
    if k == "arrive":
      return cls.ARRIVAL_SPEED_MPS, 10.0
    if k in ("off ramp", "fork"):
      if step.ramp_advisory_mps is not None and math.isfinite(step.ramp_advisory_mps) and step.ramp_advisory_mps > 3.0:
        return float(step.ramp_advisory_mps), 30.0
      if step.modifier in ("slight left", "slight right"):
        return cls.FORK_SPEED_MPS, 30.0
      return cls.EXIT_SPEED_MPS, 30.0
    if k == "end of road":
      return cls.END_OF_ROAD_SPEED_MPS, 20.0
    if k == "turn" and step.modifier in ("left", "right", "slight left", "slight right"):
      return cls.CITY_TURN_SPEED_MPS, 20.0
    return None, 0.0

  def advise(
    self,
    *,
    v_ego_mps: float,
    driver_cruise_mps: float,
    step: Optional[RouteStep],
    distance_m: Optional[float],
    on_ramp: bool,
    experimental_mode_active: bool,
    model_accel_mps2: float,
    model_curvature: float = 0.0,
    model_should_stop: bool = False,
    has_lead: bool = False,
    lead_accel_mps2: Optional[float] = None,
    match_reliable: bool = True,
  ) -> SpeedAdvice:
    """Compute a unified longitudinal recommendation honoring Pre-AP regen limits."""
    driver_cruise = max(0.0, float(driver_cruise_mps))
    v_ego = max(0.0, float(v_ego_mps))
    caps = [driver_cruise]
    maneuver_target: Optional[float] = None
    required_decel: Optional[float] = None
    exp_hint = False
    reason = "cruise"

    # 1. Maneuver distance-based speed ceiling (matching longitudinal_planner.py)
    if match_reliable and step is not None and distance_m is not None and math.isfinite(distance_m):
      ref_v, buffer_m = self.reference_speed_mps(step)
      if ref_v is not None and -8.0 <= distance_m <= 450.0:
        maneuver_target = ref_v
        cap = math.sqrt(ref_v * ref_v + 2.0 * PLAN_DECEL_MPS2 * max(0.0, distance_m - buffer_m))
        caps.append(cap)
        if v_ego > ref_v + 1.5 and (distance_m - buffer_m) >= 5.0:
          eff_dist = distance_m - buffer_m
          required_decel = (ref_v * ref_v - v_ego * v_ego) / (2.0 * eff_dist)
        if step.maneuver_type in ("off ramp", "fork") and distance_m <= 350.0:
          exp_hint = True
          reason = "exit_speed_taper"
        elif step.maneuver_type in ("turn", "end of road") and distance_m <= 180.0:
          exp_hint = True
          reason = "turn_speed_taper"
        elif step.maneuver_type == "arrive" and distance_m <= 150.0:
          exp_hint = True
          reason = "arrival_taper"

    # 2. On-ramp speed ceiling (stay at ramp advisory speed until connector)
    if on_ramp:
      exp_hint = True
      ramp_v = self.EXIT_SPEED_MPS
      if abs(model_curvature) > 1e-4:
        curve_v = math.sqrt(COMFORT_LAT_ACCEL_MPS2 / abs(model_curvature))
        ramp_v = min(ramp_v, max(6.0, curve_v))
      caps.append(ramp_v)
      maneuver_target = ramp_v if maneuver_target is None else min(maneuver_target, ramp_v)
      reason = "on_ramp_curve_cap"

    # 3. Vision road-curvature comfort speed
    if math.isfinite(model_curvature) and abs(model_curvature) > 0.0025:
      curve_cap = max(5.0, math.sqrt(COMFORT_LAT_ACCEL_MPS2 / abs(model_curvature)))
      caps.append(curve_cap)
      if curve_cap < driver_cruise - 0.5 and reason == "cruise":
        reason = "curve_cap"

    v_cap = max(0.0, min(caps))

    # Proportional MPC cruise/cap target (bounded by regen-only lower limit)
    a_mpc = max(REGEN_MAX_DECEL_MPS2, min(MAX_CRUISE_ACCEL_MPS2, CRUISE_ACCEL_KP * (v_cap - v_ego)))
    if has_lead and lead_accel_mps2 is not None and math.isfinite(lead_accel_mps2):
      a_mpc = min(a_mpc, max(REGEN_MAX_DECEL_MPS2, float(lead_accel_mps2)))

    approaching_ceiling = v_cap < driver_cruise - 0.30 and v_ego >= v_cap - 0.30
    model_a = float(model_accel_mps2) if math.isfinite(model_accel_mps2) else 0.0

    # Match longitudinal_planner.py's Experimental Mode arbitration:
    # Verified constraints (stop, lead, exit/curve ceiling, model braking)
    # immediately take min(model_accel, mpc_accel).
    if model_should_stop:
      state = "STOP"
      a_out = min(a_mpc, model_a, -0.8)
      reason = "model_stop"
    elif has_lead:
      state = "VERIFIED_LEAD"
      a_out = min(a_mpc, model_a) if experimental_mode_active else a_mpc
    elif approaching_ceiling:
      state = "VERIFIED_EXIT"
      a_out = min(a_mpc, model_a) if experimental_mode_active else a_mpc
    elif experimental_mode_active and model_a < -0.20:
      state = "VERIFIED_MODEL"
      a_out = min(a_mpc, model_a)
    else:
      state = "CRUISE"
      a_out = min(a_mpc, model_a) if (experimental_mode_active and model_a < a_mpc) else a_mpc

    # Clamp to Pre-AP Model S regen-only envelope (-2.5 m/s^2, no friction brakes!)
    driver_brake_alert = False
    if required_decel is not None and required_decel < REGEN_ALERT_MPS2:
      driver_brake_alert = True
    if a_out < REGEN_ALERT_MPS2:
      driver_brake_alert = True
    a_out = max(REGEN_MAX_DECEL_MPS2, min(MAX_CRUISE_ACCEL_MPS2, a_out))

    return SpeedAdvice(
      v_cruise_cap_mps=round(v_cap, 3),
      a_mpc_target_mps2=round(a_mpc, 3),
      a_output_mps2=round(a_out, 3),
      exp_mode_hint=exp_hint,
      exp_arbiter_state=state,
      approaching_ceiling=approaching_ceiling,
      driver_brake_alert=driver_brake_alert,
      required_decel_mps2=round(required_decel, 3) if required_decel is not None else None,
      maneuver_target_mps=round(maneuver_target, 3) if maneuver_target is not None else None,
      reason=reason,
    )
