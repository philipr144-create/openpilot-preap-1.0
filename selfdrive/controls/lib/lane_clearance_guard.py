"""Bounded predictive lane clearance for Pre-AP cruising; positive Y is right.

Offline candidate addressing three gaps observed on 2026-12-25 logs:
  1. Single-line left-edge protection when laneLines[1] is confident (>=0.85)
     but laneLines[2] drops out (<0.85). One-sided only: may push RIGHT, never
     LEFT toward an unobserved boundary, bounded at SINGLE_LINE_MAX_ACCEL.
  2. Curve gate raised from |k|<=0.010 to |k|<=0.020 (lat accel <= 3.0 m/s^2
     unchanged) so 25 mph curves remain protected.
  3. Lower speed floor lowered from 20 mph (8.9408 m/s) to 15 mph (6.7056 m/s)
     for clearance protection while leaving LaneCenteringAssist at >=20 mph.

This is a soft trajectory constraint, not collision avoidance or a guarantee of
lane containment. Physical curvature and actuator limits remain downstream.
"""
import math
from bisect import bisect_right


def clip(value, low, high):
  return max(low, min(high, value))


def sample(curve, distance):
  xs, ys = list(curve.x), list(curve.y)
  if (len(xs) < 2 or len(xs) != len(ys)
      or not all(math.isfinite(x) for x in xs + ys)
      or any(b <= a for a, b in zip(xs, xs[1:]))
      or not xs[0] <= distance <= xs[-1]):
    return None
  i = min(bisect_right(xs, distance), len(xs) - 1)
  return ys[i-1] + (ys[i] - ys[i-1]) * (distance - xs[i-1]) / (xs[i] - xs[i-1])


class LaneClearanceGuard:
  # Conservative body envelope, excluding mirrors, for this Pre-AP-only guard.
  HALF_WIDTH = 1.0
  CLEARANCE = 0.25
  MIN_SPEED = 6.7056       # 15 mph (was 8.9408 / 20 mph)
  MAX_SPEED = 36.0
  MAX_CURVATURE = 0.020    # was 0.010; lat_accel <= 3.0 still applies
  MAX_LAT_ACCEL = 3.0
  MAX_ACCEL = 0.75         # extra lateral m/s^2, before existing total limits
  SINGLE_LINE_MAX_ACCEL = 0.50  # conservative one-sided cap when opposite line missing
  SINGLE_LINE_PROB = 0.85
  MAX_JERK = 1.20          # extra lateral m/s^3, including fade-out
  HORIZONS = (0.8, 1.1, 1.4)
  QUALIFY_TIME = 0.25

  def __init__(self):
    self.accel = self.target_accel = self.good_time = 0.0
    self.frame = None
    self.frame_age = 0.0
    self.reason = 'off'
    self.predicted_margin = None
    self.limited = False
    self.preferred_accel = 0.0
    self.preference_constrained = False
    self.preferred_fallback = False
    self.guard_owned = False
    self.single_line_active = False

  def reset(self, reason='off'):
    self.accel = self.target_accel = self.good_time = 0.0
    self.frame = None
    self.frame_age = 0.0
    self.reason = reason
    self.predicted_margin = None
    self.limited = False
    self.preferred_accel = 0.0
    self.preference_constrained = False
    self.preferred_fallback = False
    self.guard_owned = False
    self.single_line_active = False
    return 0.0

  def update(self, model, speed, curvature, *, enabled, active, healthy,
             overriding, maneuver=False, dt=0.01, preferred_accel=0.0, preferred_valid=False, centering_active=False):
    if not enabled:
      return self.reset('off')
    if (not active or not healthy or overriding or maneuver
        or not math.isfinite(speed) or not math.isfinite(curvature) or not math.isfinite(preferred_accel)
        or not math.isfinite(dt) or not 0 < dt <= 0.1):
      return self.reset('control/driver gate')
    if (not self.MIN_SPEED <= speed <= self.MAX_SPEED or abs(curvature) > self.MAX_CURVATURE
        or abs(curvature) * speed**2 > self.MAX_LAT_ACCEL):
      return self.reset('speed/curve gate')
    if str(model.meta.laneChangeState) != 'off':
      return self.reset('lane change')

    # Preferred acceleration is the bounded output of LaneCenteringAssist.
    preferred_accel = clip(preferred_accel, -0.15, 0.15)
    self.preferred_accel = preferred_accel
    frame = getattr(model, 'frameId', None)
    new_frame = frame is None or frame != self.frame
    if frame is not None and self.frame is not None and frame < self.frame:
      old_frame = self.frame
      self.reset('out-of-order model')
      self.frame = old_frame
      return 0.0
    self.frame_age = 0.0 if new_frame else self.frame_age + dt
    if new_frame:
      self.frame = frame
      self.preferred_fallback = False
      target = self._target(model, speed, preferred_accel)
      if target is None:
        self.good_time = 0.0
        self.target_accel = 0.0
        if preferred_valid and self.reason == 'confidence/intent':
          probs = list(model.laneLineProbs)
          desire = list(model.meta.desireState)
          if (len(probs) >= 3 and all(math.isfinite(v) and 0 <= v <= 1 for v in probs)
              and 0.85 <= min(probs[1:3]) < 0.90 and desire
              and all(math.isfinite(v) for v in desire) and desire[0] >= 0.95):
            if self._lead_veto(model, preferred_accel):
              self.reason = 'displaced lead'
            else:
              self.target_accel = preferred_accel
              self.preferred_fallback = True
              self.reason = 'centering'
      else:
        self.target_accel = target
        self.good_time += dt
    elif self.frame_age > 0.2:
      self.good_time = 0.0
      self.target_accel = 0.0
      self.predicted_margin = None
      self.limited = False
      self.preference_constrained = False
      self.preferred_fallback = False
      self.single_line_active = False
      self.reason = 'stale model'
    elif self.reason in ('clear', 'correcting', 'limited', 'left_edge', 'right_edge'):
      self.good_time += dt
    target = self.target_accel if (self.preferred_fallback or self.good_time >= self.QUALIFY_TIME) else 0.0
    if self.preference_constrained and self.good_time >= self.QUALIFY_TIME:
      self.guard_owned = True
    max_jerk = 0.10 if centering_active and not self.guard_owned and self.reason != 'stale model' else self.MAX_JERK
    self.accel += clip(target - self.accel, -max_jerk * dt, max_jerk * dt)
    if self.guard_owned and not self.preference_constrained and abs(self.accel - target) < 1e-6:
      self.guard_owned = False
    self.accel = clip(self.accel, -self.MAX_ACCEL, self.MAX_ACCEL)
    return self.accel / speed**2

  def _target_single_edge(self, model, speed, side):
    """One-sided push away from a single confident line when the opposite line is weak.

    side='left':  pushes RIGHT only (>= 0), never left.
    side='right': pushes LEFT only  (<= 0), never right.
    """
    idx = 1 if side == 'left' else 2
    constraints, margins = [], []
    for horizon in self.HORIZONS:
      distance = speed * horizon
      path = sample(model.position, distance)
      line = sample(model.laneLines[idx], distance)
      if path is None or line is None:
        self.reason = 'invalid geometry'
        return None
      if side == 'left':
        if path < line - 0.75 or path > line + 4.2:
          self.reason = 'lane geometry'
          return None
        margins.append((path - line) - self.HALF_WIDTH)
        req = line + self.HALF_WIDTH + self.CLEARANCE - path
      else:
        if path > line + 0.75 or path < line - 4.2:
          self.reason = 'lane geometry'
          return None
        margins.append((line - path) - self.HALF_WIDTH)
        req = line - self.HALF_WIDTH - self.CLEARANCE - path
      constraints.append((0.5 * horizon**2, req))
    self.predicted_margin = min(margins)
    if self.predicted_margin < -1.25:
      self.reason = 'large model departure'
      return None
    if side == 'left':
      req_accel = max(0.0, max(r / f for f, r in constraints))
    else:
      req_accel = min(0.0, min(r / f for f, r in constraints))
    if abs(req_accel) <= 1e-6:
      self.single_line_active = False
      self.reason = 'clear'
      return 0.0
    if self._lead_veto(model, req_accel):
      self.single_line_active = False
      self.reason = 'displaced lead'
      return None
    self.single_line_active = True
    self.preference_constrained = True
    self.limited = abs(req_accel) > self.SINGLE_LINE_MAX_ACCEL
    self.reason = 'left_edge' if side == 'left' else 'right_edge'
    return clip(req_accel, -self.SINGLE_LINE_MAX_ACCEL, self.SINGLE_LINE_MAX_ACCEL)

  def _target(self, model, speed, preferred_accel=0.0):
    self.predicted_margin = None
    self.limited = False
    self.preference_constrained = False
    self.single_line_active = False
    probs = list(model.laneLineProbs)
    desire = list(model.meta.desireState)
    if (len(probs) < 3 or len(model.laneLines) < 3
        or not all(math.isfinite(p) and 0 <= p <= 1 for p in probs)
        or not desire
        or not all(math.isfinite(p) for p in desire) or desire[0] < 0.95):
      self.reason = 'confidence/intent'
      return None
    two_line_ok = probs[1] >= 0.75 and probs[2] >= 0.85
    if not two_line_ok:
      if probs[1] >= self.SINGLE_LINE_PROB:
        return self._target_single_edge(model, speed, 'left')
      if probs[2] >= self.SINGLE_LINE_PROB:
        return self._target_single_edge(model, speed, 'right')
      self.reason = 'confidence/intent'
      return None
    constraints, widths, margins = [], [], []
    for horizon in self.HORIZONS:
      distance = speed * horizon
      path = sample(model.position, distance)
      left = sample(model.laneLines[1], distance)
      right = sample(model.laneLines[2], distance)
      if path is None or left is None or right is None:
        self.reason = 'invalid geometry'
        return None
      width = right - left
      if (not 2.3 <= width <= 4.2 or path < left - 0.75 or path > right + 0.75):
        self.reason = 'lane geometry'
        return None
      widths.append(width)
      margins.append(min(path - left, right - path) - self.HALF_WIDTH)
      lower = left + self.HALF_WIDTH + self.CLEARANCE - path
      upper = right - self.HALF_WIDTH - self.CLEARANCE - path
      constraints.append((0.5 * horizon**2, lower, upper))
    if max(widths) - min(widths) > 0.6:
      self.reason = 'changing lane width'
      return None
    self.predicted_margin = min(margins)
    if self.predicted_margin < -1.25:
      self.reason = 'large model departure'
      return None

    lo = max(low / factor for factor, low, high in constraints)
    hi = min(high / factor for factor, low, high in constraints)
    if lo <= hi:
      target = clip(preferred_accel, lo, hi)
    else:
      lo, hi = -self.MAX_ACCEL, self.MAX_ACCEL
      for _ in range(32):
        mid = (lo + hi) / 2
        gradient = sum(factor * (factor * mid - clip(factor * mid, low, high))
                       for factor, low, high in constraints)
        if gradient > 0:
          hi = mid
        else:
          lo = mid
      target = (lo + hi) / 2

    if self._lead_veto(model, target):
      self.reason = 'displaced lead'
      return None
    self.preference_constrained = abs(target - preferred_accel) > 1e-6
    self.limited = abs(target) > self.MAX_ACCEL
    self.reason = 'limited' if self.limited else ('correcting' if abs(target) > 1e-6 else 'clear')
    return clip(target, -self.MAX_ACCEL, self.MAX_ACCEL)

  @staticmethod
  def _lead_veto(model, target):
    for lead in getattr(model, 'leadsV3', ()):
      if lead.prob > 0.5 and len(lead.x) and len(lead.y):
        x, y = lead.x[0], lead.y[0]
        if (math.isfinite(x) and math.isfinite(y) and 0 < x < 40
            and 0.6 < abs(y) < 3.5 and target * y > 0):
          return True
    return False
