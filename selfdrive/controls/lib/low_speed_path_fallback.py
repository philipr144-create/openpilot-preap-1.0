"""Low-speed modelV2.orientationRate fallback for unmarked signaled turns.

On very tight, unmarked turns (< 12 mph), the model action head can severely
under-report curvature (or briefly point the wrong way) compared to its own
instantaneous modelV2.orientationRate.z[0] / v_ego curvature. Unlike a fixed
8 m position lookahead (which can turn early at a stop bar), orientationRate
stays quiet on straight approaches and tracks actual turn timing closely.
All downstream controlsd/carcontroller/safety limits remain authoritative.
"""
import math


def _clip(value: float, low: float, high: float) -> float:
  return min(high, max(low, value))


def instant_curvature_from_model(model, v_ego: float):
  """Return signed instantaneous curvature orientationRate.z[0] / max(v_ego, 1.0)."""
  if model is None or not math.isfinite(v_ego):
    return None
  ori_rate = getattr(model, "orientationRate", None)
  z = getattr(ori_rate, "z", None) if ori_rate is not None else None
  if z is None or len(z) == 0:
    return None
  yaw_rate = float(z[0])
  if not math.isfinite(yaw_rate):
    return None
  return yaw_rate / max(v_ego, 1.0)


class LowSpeedPathFallback:
  MIN_SPEED_MPS = 1.0      # ~2.2 mph: never saw the wheel at a dead stop
  FULL_SPEED_MPS = 1.8     # ~4.0 mph
  FADE_START_MPS = 4.5     # ~10.1 mph
  MAX_SPEED_MPS = 5.4      # ~12.1 mph
  MIN_INST_CURV = 0.06     # Sharp intersection turn only
  LAG_MARGIN = 0.03        # Action head must lag orientationRate by >= 0.03 1/m
  MAX_CURV = 0.20          # Bounded within Pre-AP 360 deg low-speed envelope
  RAMP_UP_PER_S = 3.0
  RAMP_DOWN_PER_S = 4.0

  def __init__(self, confirm_frames: int = 3):
    self.confirm_frames = confirm_frames
    self.reset()

  def reset(self):
    self.blend = 0.0
    self.active = False
    self.last_model_frame_id = None
    self.confirm_count = 0
    self.path_curvature = 0.0

  def _speed_weight(self, v_ego: float) -> float:
    if v_ego <= self.MIN_SPEED_MPS or v_ego >= self.MAX_SPEED_MPS:
      return 0.0
    if v_ego < self.FULL_SPEED_MPS:
      return (v_ego - self.MIN_SPEED_MPS) / (self.FULL_SPEED_MPS - self.MIN_SPEED_MPS)
    if v_ego > self.FADE_START_MPS:
      return (self.MAX_SPEED_MPS - v_ego) / (self.MAX_SPEED_MPS - self.FADE_START_MPS)
    return 1.0

  def update(self, base_curvature: float, v_ego: float, model, left_blinker: bool,
             right_blinker: bool, lat_active: bool, steering_pressed: bool,
             dt: float = 0.01, enabled: bool = True) -> float:
    one_blinker = bool(left_blinker) != bool(right_blinker)
    if (not enabled or not lat_active or steering_pressed or not one_blinker
        or not math.isfinite(base_curvature) or not math.isfinite(v_ego)
        or v_ego > self.MAX_SPEED_MPS + 0.6):
      self.reset()
      return base_curvature

    # modelV2.orientationRate.z > 0 and desiredCurvature > 0 are RIGHT turns on this car.
    turn_sign = -1.0 if left_blinker else 1.0
    k_inst = instant_curvature_from_model(model, v_ego)

    raw_probs = getattr(model, "laneLineProbs", None)
    probs = list(raw_probs) if raw_probs is not None else None
    in_marked_lane = (
      probs is not None and len(probs) >= 3
      and all(math.isfinite(float(x)) for x in probs[1:3])
      and min(float(probs[1]), float(probs[2])) >= 0.40
    )
    speed_w = self._speed_weight(v_ego)
    triggered = False
    if (k_inst is not None and math.isfinite(k_inst) and speed_w > 0.0
        and not (in_marked_lane and abs(base_curvature) < 0.025)):
      k_inst = _clip(k_inst, -0.35, 0.35)
      self.path_curvature = k_inst
      if (k_inst * turn_sign >= self.MIN_INST_CURV
          and (k_inst * turn_sign) > (base_curvature * turn_sign + self.LAG_MARGIN)):
        triggered = True

    frame_id = getattr(model, "frameId", None)
    if triggered:
      if frame_id is None or frame_id != self.last_model_frame_id:
        self.last_model_frame_id = frame_id
        self.confirm_count = min(self.confirm_frames, self.confirm_count + 1)
    else:
      self.confirm_count = max(0, self.confirm_count - 1)
      if self.confirm_count == 0:
        self.last_model_frame_id = None

    confirmed = triggered and self.confirm_count >= self.confirm_frames
    target_blend = speed_w if confirmed else 0.0
    if target_blend > self.blend:
      self.blend = min(target_blend, self.blend + self.RAMP_UP_PER_S * dt)
    else:
      self.blend = max(target_blend, self.blend - self.RAMP_DOWN_PER_S * dt)

    self.active = self.blend > 0.01
    if not self.active or k_inst is None:
      return base_curvature

    k_target = _clip(k_inst, -self.MAX_CURV, self.MAX_CURV)
    if k_target * turn_sign <= base_curvature * turn_sign:
      return base_curvature
    blended = base_curvature + self.blend * (k_target - base_curvature)
    return float(_clip(blended, -self.MAX_CURV, self.MAX_CURV))
