"""Fresh physical-turn instruction renewal for rolling and stopped approaches.

This only renews a model desire before the 5.0 s desire buffer expires or on
low-speed rollout. It grants no curvature or actuator authority.
"""
import math

from openpilot.selfdrive.controls.lib.scarab_city_turn import ROLLING_ENTRY_SPEED_MPS


class TurnInstructionRefresh:
  QUEUE_SPEED = 5.0 * .44704
  MIN_MOVING_SPEED = .3
  SPEED_RISE = .25
  DWELL = .20
  PULSE_REFRESH_SECONDS = 4.2
  MAX_ACTIVE_REFRESH_CURVATURE = .005

  def __init__(self):
    self.reset()

  def reset(self):
    self.key = None
    self.minimum = None
    self.last_time = None
    self.last_pulse_time = None
    self.rollout_since = None
    self.spent = False
    self.turn_started = False

  def update(self, direction, controller, valid, waiting, speed, now, actively_turning=False, *, phase=None, physical_turn_started=None):
    if direction not in (1, 2) or not isinstance(controller, str) or not controller:
      self.reset()
      return False
    key = (direction, controller)
    if key != self.key:
      self.reset()
      self.key = key
    # Intent phase TURN includes model conditioning on a straight approach.
    # Only measured physical entry (or an exit/terminal phase) ends renewal.
    # Older callers without physical evidence retain conservative old behavior.
    if physical_turn_started is not None and type(physical_turn_started) is not bool:
      self.minimum = self.last_time = self.last_pulse_time = self.rollout_since = None
      return False
    entered = (actively_turning or phase == 'TURN') if physical_turn_started is None else physical_turn_started
    if entered or phase in ('EXIT', 'HANDOFF', 'COMPLETE', 'CANCELLED'):
      self.turn_started = True
    # Scarab can already be conditioning on a classified rolling request
    # while the shared plan still lacks geometry. Keep the original pulse
    # clock across acquisition. A candidate never authorizes steering.
    rolling = (phase == 'CANDIDATE' and physical_turn_started is False
               and valid is True and not waiting and not actively_turning
               and 0.3 < speed <= ROLLING_ENTRY_SPEED_MPS)
    if self.turn_started or (not rolling and phase not in ('ARMED', 'TURN')):
      self.minimum = self.last_time = self.last_pulse_time = self.rollout_since = None
      return False
    if not all(math.isfinite(x) for x in (speed, now)):
      self.minimum = self.last_time = self.last_pulse_time = self.rollout_since = None
      return False
    gap = self.last_time is not None and not 0 <= now-self.last_time <= .15
    self.last_time = now
    if not valid or gap:
      self.minimum = self.last_pulse_time = self.rollout_since = None
      return False
    if self.last_pulse_time is None:
      # ModelState issues the rising-edge desire pulse on the first valid active frame.
      self.last_pulse_time = now

    if waiting and speed <= self.QUEUE_SPEED:
      self.minimum = speed if self.minimum is None else min(self.minimum, speed)

    rollout_ready = False
    if not self.spent:
      if self.minimum is None or speed <= self.MIN_MOVING_SPEED or speed < self.minimum+self.SPEED_RISE:
        self.rollout_since = None
      else:
        if self.rollout_since is None:
          self.rollout_since = now
        if now-self.rollout_since >= self.DWELL:
          self.spent = True
          rollout_ready = True

    expiry_refresh = (
      (physical_turn_started is False or not actively_turning)
      and now - self.last_pulse_time >= self.PULSE_REFRESH_SECONDS
    )
    if rollout_ready or expiry_refresh:
      self.spent = True
      self.last_pulse_time = now
      self.rollout_since = None
      return True
    return False
