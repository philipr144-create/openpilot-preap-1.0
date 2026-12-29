"""Safety-gated openpilot 1.0-style Experimental Mode autospeed (Standard/Aggressive).

Mirrors the core upstream accel_boost structure:
  - First-order filtered projected 10 s mean speed error (endx/pt - max(v_ego, 1))
  - Smooth scale ramp over [-1.2, +0.5] m/s
  - Instant-down / slow-up offset filter + proportional gain on positive request
  - Personality tiers: Relaxed (2: raw model), Standard (1), Aggressive (0)

Safety gates prevent the failure modes identified in the 4eb23de5 and 00000627 audits:
  - Rejects invalid/incomplete forecasts and |v0 - v_ego| > 2.0 m/s
  - Rejects planned stops, near-term braking, hardBrakePredicted, close/closing/decelerating leads
  - Distant non-closing, non-decelerating leads (> 4.0 s, vRel >= -0.5 m/s, aLead >= -0.5 m/s^2)
    do not lock out autospeed; MPC still enforces the hard lead ceiling every frame and any
    closing/decelerating lead resets offset to 0 immediately
  - Rejects turn signals, curves (|k|*v^2 >= max_lat_accel or |yaw|*v >= max_lat_accel), stale/invalid services
  - Rejects driver gas/brake override and resets offset to 0 on model_accel < min_req
  - Hard ceiling at min(mpc_accel, v_cruise-aware envelope); never exceeds set speed
    or speed-limit ceilings
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class PersonalityBoost:
  offset_max: float  # m/s^2
  pos_gain: float    # dimensionless multiplier on max(0, model_accel)


# Note: openpilot LongitudinalPersonality raw values on this fork:
#   0 = aggressive, 1 = standard, 2 = relaxed
PERSONALITY_BOOST = {
  0: PersonalityBoost(offset_max=0.35, pos_gain=0.30),  # Aggressive
  1: PersonalityBoost(offset_max=0.25, pos_gain=0.20),  # Standard
  2: PersonalityBoost(offset_max=0.00, pos_gain=0.00),  # Relaxed (raw E2E model)
}


@dataclass(frozen=True)
class AutospeedResult:
  accel_out: float
  boost_applied: float
  scale: float
  offset: float
  reason: str


def lead_blocks_autospeed(
    has_lead: bool,
    lead_one,
    lead_two,
    leads_v3,
    v_ego: float,
    *,
    min_far_gap_s: float = 4.0,
    min_v_rel_ms: float = -0.5,
    min_a_lead_ms2: float = -0.5,
    max_vision_prob: float = 0.35,
    has_continuity_constraint: bool = False,
) -> tuple[bool, float]:
  """Return (blocks, vision_lead_prob) for ExpAutospeed lead gating.

  Only clears lockout when every active radar/vision lead is finite, farther
  than min_far_gap_s, not closing (vRel >= min_v_rel_ms), and not decelerating
  (aLead >= min_a_lead_ms2). Transient continuity constraints always block.
  """
  if not math.isfinite(v_ego) or v_ego < 0.0:
    return True, float("nan")
  if has_continuity_constraint:
    return True, float("nan")

  v_denom = max(float(v_ego), 1.0)
  any_radar_active = False
  for lead in (lead_one, lead_two):
    if lead is None or not bool(getattr(lead, "status", False)):
      continue
    any_radar_active = True
    d_rel = float(getattr(lead, "dRel", float("nan")))
    v_rel = float(getattr(lead, "vRel", float("nan")))
    a_lead = float(getattr(lead, "aLeadK", float("nan")))
    if not (math.isfinite(d_rel) and math.isfinite(v_rel) and math.isfinite(a_lead)):
      return True, float("nan")
    if d_rel / v_denom <= min_far_gap_s or v_rel < min_v_rel_ms or a_lead < min_a_lead_ms2:
      return True, float("nan")

  if has_lead and not any_radar_active:
    return True, float("nan")

  max_prob = 0.0
  for vl in (leads_v3 or ()):
    prob = float(getattr(vl, "prob", float("nan")))
    if not math.isfinite(prob):
      return True, float("nan")
    if prob > max_prob:
      max_prob = prob
    if prob >= max_vision_prob:
      xs = getattr(vl, "x", ())
      vs = getattr(vl, "v", ())
      as_ = getattr(vl, "a", ())
      if not len(xs) or not len(vs) or not len(as_):
        return True, prob
      lx, lv, la = float(xs[0]), float(vs[0]), float(as_[0])
      if not (math.isfinite(lx) and math.isfinite(lv) and math.isfinite(la)):
        return True, prob
      if lx / v_denom <= min_far_gap_s or (lv - v_ego) < min_v_rel_ms or la < min_a_lead_ms2:
        return True, prob

  # All active radar and vision leads are safely distant, non-closing, and non-decelerating.
  return False, 0.0


class ExpAutospeed:
  def __init__(self, *, min_req: float = -0.15, max_drop: float = 0.60, min_speed_error: float = 0.50,
               mean_filter_div: float = 7.0, offset_rise_div: float = 21.0,
               speed_ramp_lo: float = -1.2, speed_ramp_span: float = 1.7,
               set_speed_taper_m: float = 1.5, max_boost: float = 0.50,
               max_lat_accel: float = 2.0, max_vision_lead_prob: float = 0.35):
    self.min_req = float(min_req)
    self.max_drop = float(max_drop)
    self.min_speed_error = float(min_speed_error)
    self.mean_filter_div = float(mean_filter_div)
    self.offset_rise_div = float(offset_rise_div)
    self.speed_ramp_lo = float(speed_ramp_lo)
    self.speed_ramp_span = float(speed_ramp_span)
    self.set_speed_taper_m = float(set_speed_taper_m)
    self.max_boost = float(max_boost)
    self.max_lat_accel = float(max_lat_accel)
    self.max_vision_lead_prob = float(max_vision_lead_prob)
    self.reset()

  def reset(self):
    self.filt_mean = None
    self.offset = 0.0
    self.last_reason = "RESET"

  def _deny(self, raw_min: float, reason: str) -> AutospeedResult:
    self.filt_mean = None
    self.offset = 0.0
    self.last_reason = reason
    return AutospeedResult(raw_min, 0.0, 0.0, 0.0, reason)

  def update(self, *, model_accel: float, mpc_accel: float, v_ego: float, v_cruise: float,
             personality: int, forecast_valid: bool, full_horizon: bool,
             planned_stop: bool, near_braking: bool, endx: float, pt: float,
             v_traj: tuple | list, has_lead: bool, vision_lead_prob: float,
             should_stop: bool, hard_brake_predicted: bool, signal_active: bool,
             gas_pressed: bool, brake_pressed: bool, inputs_fresh: bool,
             lat_accel_now: float, peak_proj_lat_accel: float) -> AutospeedResult:
    # Always preserve restrictive baseline selection as the floor for braking / denied states.
    if not math.isfinite(mpc_accel):
      return self._deny(min(model_accel, 0.0) if math.isfinite(model_accel) else 0.0, "INVALID_MPC")
    if not math.isfinite(model_accel):
      return self._deny(min(mpc_accel, 0.0), "INVALID_MODEL")
    raw_min = min(model_accel, mpc_accel)

    cfg = PERSONALITY_BOOST.get(int(personality), PERSONALITY_BOOST[2])
    if cfg.offset_max <= 0.0 and cfg.pos_gain <= 0.0:
      return self._deny(raw_min, "PERSONALITY_RELAXED")

    # Immediate hard denials (instant reset — zero lag when yielding to braking/hazards)
    if not inputs_fresh:
      return self._deny(raw_min, "STALE_OR_INVALID")
    if gas_pressed or brake_pressed:
      return self._deny(raw_min, "DRIVER_PEDAL")
    if should_stop or planned_stop or hard_brake_predicted:
      return self._deny(raw_min, "STOP_OR_HARD_BRAKE")
    if has_lead or not math.isfinite(vision_lead_prob) or vision_lead_prob >= self.max_vision_lead_prob:
      return self._deny(raw_min, "LEAD_PRESENT")
    if signal_active:
      return self._deny(raw_min, "TURN_SIGNAL")
    if not (math.isfinite(v_ego) and math.isfinite(v_cruise) and v_ego >= 5.0 and v_cruise > 0.0):
      return self._deny(raw_min, "SPEED_INVALID")
    if not math.isfinite(lat_accel_now) or not math.isfinite(peak_proj_lat_accel) or abs(lat_accel_now) >= self.max_lat_accel or abs(peak_proj_lat_accel) >= self.max_lat_accel:
      return self._deny(raw_min, "CURVE_LIMIT")
    if not forecast_valid or not full_horizon or near_braking:
      return self._deny(raw_min, "FORECAST_INVALID_OR_BRAKING")
    if not (math.isfinite(endx) and math.isfinite(pt) and pt >= 9.9 and len(v_traj) >= 3):
      return self._deny(raw_min, "FORECAST_INCOMPLETE")
    if any(not math.isfinite(x) for x in v_traj):
      return self._deny(raw_min, "FORECAST_NAN")
    if min(v_traj) < v_traj[0] - self.max_drop:
      return self._deny(raw_min, "FORECAST_DIP")
    if model_accel < self.min_req:
      return self._deny(raw_min, "MODEL_DECEL")
    if mpc_accel <= 0.0:
      return self._deny(raw_min, "MPC_CEILING")

    speed_err = v_cruise - v_ego
    if speed_err <= self.min_speed_error:
      return self._deny(raw_min, "AT_SET_SPEED")

    # Upstream openpilot 1.0-style filtered projected mean velocity delta
    mean_err = endx / pt - max(v_ego, 1.0)
    if self.filt_mean is None:
      self.filt_mean = mean_err
    else:
      self.filt_mean += (mean_err - self.filt_mean) / self.mean_filter_div

    scale = max(0.0, min(1.0, (self.filt_mean - self.speed_ramp_lo) / self.speed_ramp_span))
    # Taper smoothly as the vehicle approaches the set speed / speed-limit ceiling
    set_taper = max(0.0, min(1.0, (speed_err - self.min_speed_error) / self.set_speed_taper_m))
    aim = cfg.offset_max * scale * set_taper

    # Instant down, slow up (prevents boost lag on easing forecasts)
    self.offset = min(aim, self.offset)
    self.offset += (aim - self.offset) / self.offset_rise_div

    extra = self.offset + scale * set_taper * cfg.pos_gain * max(0.0, model_accel)
    extra = max(0.0, min(self.max_boost, extra))
    if extra <= 0.0:
      self.last_reason = "SCALE_ZERO"
      return AutospeedResult(raw_min, 0.0, scale, self.offset, "SCALE_ZERO")

    # Always respect MPC ceiling (which enforces v_cruise, speed limits, and lead distance).
    boosted = min(mpc_accel, model_accel + extra)
    if boosted <= raw_min:
      self.last_reason = "MPC_LIMITED"
      return AutospeedResult(raw_min, 0.0, scale, self.offset, "MPC_LIMITED")

    self.last_reason = "OP1_BOOST"
    return AutospeedResult(boosted, boosted - raw_min, scale, self.offset, "OP1_BOOST")
