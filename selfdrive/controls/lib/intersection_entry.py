"""Live intersection entry gating for Scarab + City Turns integration.

Distinguishes approaching/waiting at an intersection from actually entering a
turn. Turn signals, deceleration, low speed, or GPS maneuver distance alone
never establish entry.

Produces no CAN, Panda, engagement, or steering-limit changes. Callers retain
all existing safety, driver-override, blindspot, stop, and freshness checks.
"""
from dataclasses import dataclass
import math


class EntryState:
  APPROACH = 'APPROACH'
  SIGNALLED = 'SIGNALLED'
  DECELERATING = 'DECELERATING'
  WAITING = 'WAITING'
  ENTRY_VERIFIED = 'ENTRY_VERIFIED'
  MODEL_TURNING = 'MODEL_TURNING'
  ASSIST_REQUIRED = 'ASSIST_REQUIRED'
  APEX = 'APEX'
  EXIT = 'EXIT'
  COMPLETE = 'COMPLETE'


@dataclass(frozen=True)
class EntryObservation:
  """One live frame of intersection-entry evidence."""
  frame_id: int | None
  now: float
  direction: int  # 0=none, 1=left, 2=right
  speed_mps: float
  path_credible: bool
  entry_geometry_ok: bool
  signed_heading_deg: float
  signed_model_curvature: float
  actual_curvature: float | None
  measured_turn_heading_deg: float
  decelerating: bool
  stationary_or_creep: bool
  nav_distance_m: float | None = None
  max_lane_prob: float | None = None
  exit_evidence: bool = False
  driver_override: bool = False
  model_valid: bool = True


class IntersectionEntryMonitor:
  """Stateful live intersection-entry gate with no external annotation needed.

  A single directional cue is admitted only when corroborated by credible
  model trajectory geometry on the requested side for a short dwell window
  (preventing premature conditioning on straight approaches or red-light waits).
  Once the model supplies usable turning curvature, Scarab owns the trajectory
  and redundant curvature additions are suppressed.
  """

  WAIT_SPEED_MPS = 0.5
  CRAWL_SPEED_MPS = 5.0 * 0.44704
  BOX_SLOW_SPEED_MPS = 12.0 * 0.44704
  ROLLING_BEND_SPEED_MPS = 18.0 * 0.44704
  DECEL_SPEED_MPS = 25.0 * 0.44704
  ENTRY_DWELL_FRAMES = 2
  ENTRY_DWELL_SECONDS = 0.045
  LANE_OPEN_MAX_PROB = 0.25
  MODEL_OWNERSHIP_CURVATURE = 0.008
  APEX_HEADING_DEG = 35.0
  EXIT_HEADING_DEG = 20.0
  MIN_NAV_ENTRY_DISTANCE_M = -6.0
  MAX_NAV_ENTRY_DISTANCE_M = 28.0
  ASSIST_MAX_GAP_S = 0.45

  def __init__(self):
    self.reset()

  def reset(self):
    self.state = EntryState.APPROACH
    self.direction = 0
    self.reason = 'NO_SIGNAL'
    self.entry_frames = 0
    self.entry_since = None
    self.verified_at = None
    self.last_frame = None
    self.last_time = None
    self.peak_actual_curvature = 0.0
    self.model_took_over = False
    self.last_credible_at = None
    self.exit_since = None
    self.completed = False

  def _clear_dwell(self):
    self.entry_frames = 0
    self.entry_since = None

  def _has_geometry_corroboration(self, obs: EntryObservation) -> bool:
    if not obs.model_valid:
      return False
    if not math.isfinite(obs.signed_heading_deg) or not math.isfinite(obs.signed_model_curvature):
      return False
    # If navigation maneuver distance is available and valid, ensure we are
    # actually near the intersection rather than signalling early mid-block.
    if obs.nav_distance_m is not None:
      if not math.isfinite(obs.nav_distance_m):
        return False
      if not self.MIN_NAV_ENTRY_DISTANCE_M <= obs.nav_distance_m <= self.MAX_NAV_ENTRY_DISTANCE_M:
        return False
    if obs.path_credible and obs.entry_geometry_ok:
      return obs.signed_heading_deg >= 1.5 and obs.signed_model_curvature >= -0.002
    # Break chicken-and-egg deadlock on Scarab: when lane lines have disappeared
    # at/inside an intersection box, allow conditioning at stop/crawl or while
    # slowing into a matching bend so Scarab receives the turn desire on time.
    lanes_open = (obs.max_lane_prob is not None
                  and math.isfinite(obs.max_lane_prob)
                  and obs.max_lane_prob < self.LANE_OPEN_MAX_PROB)
    if lanes_open and obs.speed_mps <= self.CRAWL_SPEED_MPS:
      return obs.signed_heading_deg >= -1.0
    if (lanes_open and obs.decelerating and obs.speed_mps <= self.BOX_SLOW_SPEED_MPS
        and obs.signed_heading_deg >= 1.5):
      return True
    if (obs.decelerating and obs.speed_mps <= self.ROLLING_BEND_SPEED_MPS
        and obs.signed_heading_deg >= 6.0 and obs.signed_model_curvature >= -0.002):
      return True
    return False

  def update(self, obs: EntryObservation) -> str:
    """Advance the entry state machine and return the current EntryState."""
    if not math.isfinite(obs.now) or not math.isfinite(obs.speed_mps):
      self.reset()
      self.reason = 'INVALID_INPUT'
      return self.state

    if obs.direction not in (1, 2):
      self.reset()
      return self.state

    if obs.driver_override:
      self.reset()
      self.direction = obs.direction
      self.completed = True
      self.state = EntryState.COMPLETE
      self.reason = 'DRIVER_OVERRIDE'
      return self.state

    if self.completed and obs.direction == self.direction:
      self.state = EntryState.COMPLETE
      return self.state

    if self.direction != obs.direction:
      self.reset()
      self.direction = obs.direction

    if self.last_time is not None and not 0.0 <= obs.now - self.last_time <= 0.25:
      # Do not carry entry dwell across a loop/sensor gap.
      self._clear_dwell()
      if self.state in (EntryState.ENTRY_VERIFIED, EntryState.ASSIST_REQUIRED):
        self.state = EntryState.SIGNALLED
        self.reason = 'STALE_GAP'

    self.last_time = obs.now
    sign = -1.0 if obs.direction == 1 else 1.0
    actual_signed = (
      sign * obs.actual_curvature
      if obs.actual_curvature is not None and math.isfinite(obs.actual_curvature)
      else 0.0
    )
    if actual_signed > self.peak_actual_curvature:
      self.peak_actual_curvature = actual_signed

    new_frame = obs.frame_id is not None and obs.frame_id != self.last_frame
    if obs.frame_id is not None:
      self.last_frame = obs.frame_id

    # Exit detection once real heading change has occurred.
    if (self.state in (EntryState.ENTRY_VERIFIED, EntryState.MODEL_TURNING,
                       EntryState.ASSIST_REQUIRED, EntryState.APEX, EntryState.EXIT)
        and abs(obs.measured_turn_heading_deg) >= self.EXIT_HEADING_DEG
        and obs.exit_evidence):
      if self.exit_since is None:
        self.exit_since = obs.now
      self.state = EntryState.EXIT
      self.reason = 'UNWINDING'
      if obs.now - self.exit_since >= 0.25 - 1e-6:
        self.state = EntryState.COMPLETE
        self.completed = True
        self.reason = 'TURN_COMPLETE'
      return self.state
    else:
      self.exit_since = None

    corroborated = self._has_geometry_corroboration(obs)
    if corroborated:
      self.last_credible_at = obs.now

    # Post-verification active turn states.
    if self.verified_at is not None:
      if obs.stationary_or_creep and abs(obs.measured_turn_heading_deg) < 10.0 and not corroborated:
        self.state = EntryState.WAITING
        self.reason = 'STOPPED_AFTER_VERIFY'
        return self.state

      model_driving = (
        obs.model_valid
        and math.isfinite(obs.signed_model_curvature)
        and obs.signed_model_curvature >= self.MODEL_OWNERSHIP_CURVATURE
      )
      if model_driving:
        self.model_took_over = True

      if abs(obs.measured_turn_heading_deg) >= self.APEX_HEADING_DEG:
        self.state = EntryState.APEX
        self.reason = 'APEX_MODEL_OWNED'
      elif model_driving or (self.model_took_over and corroborated):
        self.state = EntryState.MODEL_TURNING
        self.reason = 'MODEL_OWNED'
      elif (self.last_credible_at is not None
            and obs.now - self.last_credible_at <= self.ASSIST_MAX_GAP_S
            and not self.model_took_over):
        self.state = EntryState.ASSIST_REQUIRED
        self.reason = 'BOUNDED_DIRECTIONAL_ASSIST'
      else:
        self.state = EntryState.MODEL_TURNING if self.model_took_over else EntryState.SIGNALLED
        self.reason = 'YIELD_TO_MODEL' if self.model_took_over else 'CORROBORATION_LOST'
        if not self.model_took_over:
          self.verified_at = None
          self._clear_dwell()
      return self.state

    # Pre-entry states: signal, deceleration, and waiting never admit turn-in.
    if corroborated:
      if new_frame or obs.frame_id is None:
        if self.entry_since is None:
          self.entry_since = obs.now
        self.entry_frames += 1
      if (self.entry_frames >= self.ENTRY_DWELL_FRAMES
          and obs.now - self.entry_since >= self.ENTRY_DWELL_SECONDS - 1e-6):
        self.verified_at = obs.now
        self.state = EntryState.ENTRY_VERIFIED
        self.reason = 'GEOMETRY_CORROBORATED'
        return self.state
    else:
      self._clear_dwell()

    if obs.speed_mps <= self.WAIT_SPEED_MPS or obs.stationary_or_creep:
      self.state = EntryState.WAITING
      self.reason = 'WAITING_FOR_ENTRY_GEOMETRY'
    elif obs.decelerating and obs.speed_mps <= self.DECEL_SPEED_MPS:
      self.state = EntryState.DECELERATING
      self.reason = 'DECELERATING_NO_ENTRY_YET'
    else:
      self.state = EntryState.SIGNALLED
      self.reason = 'SIGNALLED_NO_ENTRY_YET'
    return self.state

  @property
  def allow_desire_cue(self) -> bool:
    """True only after intersection entry geometry is corroborated."""
    return self.state in (
      EntryState.ENTRY_VERIFIED,
      EntryState.MODEL_TURNING,
      EntryState.ASSIST_REQUIRED,
      EntryState.APEX,
    )

  @property
  def allow_steering_assist(self) -> bool:
    """True only during brief pre-acquisition lag; never at apex or exit."""
    return self.state == EntryState.ASSIST_REQUIRED

  def diagnostics(self) -> dict:
    return {
      'entry_state': self.state,
      'entry_reason': self.reason,
      'entry_verified': self.verified_at is not None,
      'entry_frames': self.entry_frames,
      'model_took_over': self.model_took_over,
      'allow_desire_cue': self.allow_desire_cue,
      'allow_steering_assist': self.allow_steering_assist,
      'peak_actual_curvature': self.peak_actual_curvature,
    }
