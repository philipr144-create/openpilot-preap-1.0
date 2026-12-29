"""Advisory only: detect aborted or straight-path stalled city turns.

Offline candidate addressing 2026-12-25 false 'CANNOT MAKE TURN' on 61c--27:
  - Previously unwinding_exit only ran when `not diag_valid`. When diagnostics
    were valid and the turn was unwinding smoothly (peak >= 0.035 and actual
    dropping toward straight while model decreases in the same direction), a
    driver-led unwind could trip collapsed_straight.
  - Now allows smooth same-direction unwinding exit regardless of diag_valid,
    while still catching mid-turn reversals (signed_model <= -0.008) and stalled
    straight-path failures.
"""
import json
import math

DECISION_PATH = "/dev/shm/nap_navigation_decision.json"
DECISION_READ_INTERVAL_S = 0.05
MAX_DECISION_AGE_S = 0.35

BENIGN_REASONS = frozenset((
  "DRIVER_OVERRIDE",
  "NEAR_PATH_STRAIGHT",
  "UNWOUND_ALIGNED_EXIT",
  "AUTHORIZATION_LOST",
  "CITY_TURN_DISABLED_OR_SPEED",
))


class TurnDecisionReader:
  def __init__(self, path=DECISION_PATH):
    self.path = path
    self.last_read = -1e9
    self.cached = None

  def read(self, now):
    if now - self.last_read < DECISION_READ_INTERVAL_S and now >= self.last_read:
      return self.cached
    self.last_read = now
    self.cached = None
    try:
      with open(self.path) as f:
        raw = f.read(4097)
      if len(raw) > 4096:
        return None
      d = json.loads(raw)
      received = d.get("received_mono")
      if type(received) not in (int, float) or not math.isfinite(received):
        return None
      if not 0.0 <= now - received <= MAX_DECISION_AGE_S:
        return None
      self.cached = d
    except (OSError, ValueError, TypeError, AttributeError):
      self.cached = None
    return self.cached


class TurnAssistanceMonitor:
  def __init__(self):
    self.reset()

  def reset(self):
    self.direction = 0
    self.acquired_since = None
    self.peak_actual_curv = 0.0
    self.bad_since = None
    self.collapse_since = None
    self.straight_since = None
    self.latch_until = None
    self.last_time = None

  def update(self, now, *, eligible, speed, direction, model_curvature,
             actual_curvature, driver_override, accel=0.0, decision=None):
    values = (now, speed, model_curvature, actual_curvature, accel)
    if (not all(math.isfinite(v) for v in values) or not eligible
        or not 0 <= speed < 25 * 0.44704 or direction not in (-1, 1)
        or driver_override):
      self.reset()
      return False
    if self.last_time is not None and not 0 <= now - self.last_time <= .2:
      self.reset()
    self.last_time = now
    if direction != self.direction:
      self.reset()
      self.direction = direction
      self.last_time = now

    diag = decision.get("city_turn_diagnostics") if isinstance(decision, dict) else None
    diag_valid = isinstance(diag, dict)
    phase = diag.get("phase") if diag_valid else None
    reason = diag.get("reason") if diag_valid else None
    blocked = bool(diag.get("blocked")) if diag_valid else False
    path_acquired = bool(diag.get("path_acquired")) if diag_valid else False
    queue_waiting = bool(diag.get("queue_waiting")) if diag_valid else False

    if diag_valid and (phase == "CANCELLED" or blocked) and reason not in BENIGN_REASONS:
      self.latch_until = now + 2.0

    signed_actual = direction * actual_curvature
    signed_model = direction * model_curvature
    matching = signed_model >= .008 and signed_actual >= .008
    if path_acquired and phase in ("TURN", "APPROACH"):
      if self.acquired_since is None:
        self.acquired_since = now - .3
    elif self.acquired_since is None:
      if matching:
        self.acquired_since = now
    elif now - self.acquired_since < .3 and not matching:
      self.acquired_since = None

    acquired = self.acquired_since is not None and now - self.acquired_since >= .3
    if acquired and signed_actual > self.peak_actual_curv:
      self.peak_actual_curv = signed_actual

    # Smooth unwinding after a committed turn (e.g. driver finishing/aligning exit)
    # should not raise CANNOT MAKE TURN just because model curvature leads back to 0.
    unwinding_exit = (
      self.peak_actual_curv >= .035
      and signed_actual < .85 * self.peak_actual_curv
      and signed_model >= -.004
    )
    if acquired and phase not in ("EXIT", "HANDOFF", "COMPLETE") and not unwinding_exit:
      lost = signed_model <= -.008
      if lost:
        if self.bad_since is None:
          self.bad_since = now
        if now - self.bad_since >= .15:
          self.latch_until = now + 2.0
      else:
        self.bad_since = None
        if abs(actual_curvature) < .004 and signed_model >= -.004:
          self.acquired_since = None
          self.peak_actual_curv = 0.0

      collapsed_straight = signed_model < .003 and signed_actual >= .015
      if collapsed_straight:
        if self.collapse_since is None:
          self.collapse_since = now
        if now - self.collapse_since >= .25:
          self.latch_until = now + 2.0
      else:
        self.collapse_since = None
    else:
      self.bad_since = None
      self.collapse_since = None

    rolling_straight = (
      not acquired
      and not path_acquired
      and not queue_waiting
      and speed >= 5.0 * 0.44704
      and signed_model < .006
      and (
        (diag_valid and phase in ("TURN", "ARMED", "ACQUIRE") and accel > -0.3)
        or (not diag_valid and speed < 15.0 * 0.44704 and accel > -0.2)
      )
    )
    straight_limit = 1.0 if diag_valid else 1.5
    if rolling_straight:
      if self.straight_since is None:
        self.straight_since = now
      if now - self.straight_since >= straight_limit:
        self.latch_until = now + 2.0
    else:
      self.straight_since = None

    if self.latch_until is not None:
      if now <= self.latch_until:
        return True
      self.latch_until = None
    return False
