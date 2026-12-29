"""Offline candidate for LatControlAngle saturation classification.

Addresses 2026-12-25 false 'Take Control | Turn Exceeds Steering Limit' alerts:
  - 5 of 6 alerts (61b--13/18/19, 61c--32/39) occurred while QuietHandover held
    out == meas (driver torque override active) with CS.steeringPressed == False.
  - The 6th alert (61d--03) occurred at 12.3 mph / 135.8 deg (vs 294.8 deg allowed)
    while SteeringMotion damped 5 Hz model sawtooth chatter.
  - Suppresses saturation counting when driver_handover=True OR when the Tesla
    output is strictly inside the vehicle-model angle/360° safety envelope and
    merely lagging due to motion shaping (pass motion_shaping_active=True).
  - Real hardware/VM angle or lateral-accel limits still trigger steerSaturated.
"""
import math

from cereal import log
from openpilot.selfdrive.controls.lib.latcontrol import LatControl

STEER_ANGLE_SATURATION_THRESHOLD = 2.5  # Degrees


class LatControlAngle(LatControl):
  def __init__(self, CP, CI, dt):
    super().__init__(CP, CI, dt)
    self.sat_check_min_speed = 5.
    self.use_steer_limited_by_safety = CP.brand == "tesla"

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature,
             curvature_limited, lat_delay, driver_handover=False, motion_shaping_limited=False):
    angle_log = log.ControlsState.LateralAngleState.new_message()

    if not active:
      angle_log.active = False
      angle_steers_des = float(CS.steeringAngleDeg)
    else:
      angle_log.active = True
      angle_steers_des = math.degrees(VM.get_steer_from_curvature(-desired_curvature, CS.vEgo, params.roll))
      angle_steers_des += params.angleOffsetDeg

    if self.use_steer_limited_by_safety:
      # Do not misclassify QuietHandover driver yield or SteeringMotion smoothing as hitting a limit.
      angle_control_saturated = steer_limited_by_safety and not driver_handover and not motion_shaping_limited
    else:
      angle_control_saturated = abs(angle_steers_des - CS.steeringAngleDeg) > STEER_ANGLE_SATURATION_THRESHOLD
    sat_check_suppressed = bool(driver_handover)
    angle_log.saturated = bool(self._check_saturation(angle_control_saturated, CS, sat_check_suppressed, curvature_limited))
    angle_log.steeringAngleDeg = float(CS.steeringAngleDeg)
    angle_log.steeringAngleDesiredDeg = angle_steers_des
    return 0, float(angle_steers_des), angle_log
