#!/usr/bin/env python3
import math
import json
import time
from numbers import Number

from cereal import car, log
import cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.controls.lib.lane_position_coordinator import LanePositionCoordinator, turn_maneuver_active
from openpilot.selfdrive.controls.lib.navigation_turn_commit import ManualTurnCommit, NavigationTurnCommit
from openpilot.selfdrive.controls.lib.turn_context import manual_turn_intent, navigation_turn_intent
from openpilot.selfdrive.controls.lib.turn_geometry_shaping import LowSpeedTurnGeometry
from openpilot.selfdrive.controls.lib.low_speed_path_fallback import LowSpeedPathFallback
from openpilot.selfdrive.controls.lib.rolling_entry_shadow import RollingEntryShadow
from openpilot.selfdrive.controls.lib.dynamic_turn_tracking import DynamicTurnTracking
from openpilot.selfdrive.controls.lib.city_turn_plan import paired_turn_plan
from openpilot.selfdrive.controls.lib.unified_city_turn import soften_city_entry
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())

# Pre-AP low-speed corner-cut compensation. The driving model can request a
# tighter radius than the legacy Model S EPAS can track during walking-speed
# 90-degree turns. Keep stock behavior at 15 mph and above, and only widen
# strong turns when exactly one blinker establishes turn intent.
# PREAP_BLINKER_WIDE_TURN_TO_25_V1
# Full entrance widening remains confined to walking speed, then fades
# progressively to stock curvature at 25 mph.
LOW_SPEED_TURN_FULL_EFFECT_MPH = 5.0
LOW_SPEED_TURN_END_MPH = 25.0
LOW_SPEED_TURN_CURVATURE_START = 0.025  # Ignore ordinary lane centering
LOW_SPEED_TURN_CURVATURE_FULL = 0.080   # Full correction on sharp turns
# PREAP_WIDER_LOW_SPEED_TURN_ENTRY_V1
LOW_SPEED_TURN_MAX_REDUCTION = 0.21     # Retain at least 79% during entry
LOW_SPEED_TURN_SMOOTH_END_MPH = 25.0
LOW_SPEED_TURN_EARLY_CURVATURE = 0.008
LOW_SPEED_TURN_RATE_START = 0.020    # Smooth initial steering buildup
LOW_SPEED_TURN_RATE_MAX = 0.060      # Entry steering rate
LOW_SPEED_TURN_RATE_CATCHUP = 0.130  # Restore model curvature after entry
LOW_SPEED_TURN_RATE_OUT = 0.060

LOW_SPEED_TURN_RAMP_SECONDS = 0.35

# Widen only the entrance. Restore full model curvature at the apex so the
# vehicle can complete its rotation into the destination lane.
LOW_SPEED_TURN_ENTRY_MIN_SECONDS = 0.25
LOW_SPEED_TURN_ENTRY_MAX_SECONDS = 0.55
LOW_SPEED_TURN_ENTRY_RELEASE_CURVATURE = 0.060


# NAP_LOW_SPEED_TURN_RATE_ASSIST
#
# Stock clip_curvature() is intentionally conservative, but a 90-degree
# intersection can require curvature to arrive and disappear much faster.
#
# These rates apply only to a latched low-speed turn. Normal/highway
# curvature limiting is untouched.
NAP_TURN_RATE_ENABLE_MPH = 20.0
NAP_TURN_RATE_RELEASE_MPH = 22.0
NAP_TURN_RATE_TRIGGER_CURVATURE = 0.020
NAP_TURN_RATE_RELEASE_CURVATURE = 0.008

# curvature / second (phase-dependent entry buildup -> mid-turn -> fast unwind)
NAP_TURN_RATE_IN = 0.32
NAP_TURN_RATE_OUT = 0.45


def low_speed_turn_scale(v_ego: float, desired_curvature: float,
                         one_blinker: bool) -> float:
  if not one_blinker:
    return 1.0

  speed_mph = max(v_ego, 0.0) * CV.MS_TO_MPH
  if speed_mph >= LOW_SPEED_TURN_END_MPH:
    return 1.0

  speed_weight = max(0.0, min(
    1.0,
    (LOW_SPEED_TURN_END_MPH - speed_mph) /
    (LOW_SPEED_TURN_END_MPH - LOW_SPEED_TURN_FULL_EFFECT_MPH),
  ))

  curvature_weight = max(0.0, min(
    1.0,
    (abs(desired_curvature) - LOW_SPEED_TURN_CURVATURE_START) /
    (LOW_SPEED_TURN_CURVATURE_FULL - LOW_SPEED_TURN_CURVATURE_START),
  ))

  return 1.0 - (
    LOW_SPEED_TURN_MAX_REDUCTION *
    speed_weight *
    curvature_weight
  )


class Controls:
  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    self.CI = interfaces[self.CP.carFingerprint](self.CP)

    self.sm = messaging.SubMaster(['liveDelay', 'liveParameters', 'liveTorqueParameters', 'modelV2', 'selfdriveState',
                                   'liveCalibration', 'livePose', 'longitudinalPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance'], poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'])

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.desired_curvature = 0.0
    self.lane_position = LanePositionCoordinator()
    self.lane_centering = self.lane_position.centering
    self.lane_clearance_guard = self.lane_position.guard
    self.lane_clearance_guard_enabled = False
    # NAP_NAVIGATION_TURN_COMMIT_V1
    self.navigation_turn_commit = NavigationTurnCommit()
    self.low_speed_turn_geometry = LowSpeedTurnGeometry(wheelbase=getattr(self.CP, "wheelbase", 2.96))
    self.rolling_entry_shadow = RollingEntryShadow()
    self.dynamic_turn_tracking = DynamicTurnTracking()
    self.dynamic_turn_tracking_enabled = False
    self.nap_city_turns_enabled = False
    self.nap_turn_rate_assist_active = False
    self._midturn_dip_ticks = 0
    self.lane_centering_enabled = False
    self.lane_centering_strength = 1
    self.lane_centering_offset = 0
    self.nap_follow_distance = None
    self.low_speed_turn_curvature = 0.0
    self.low_speed_turn_smoothing_active = False
    self.low_speed_turn_entry_active = False
    self.low_speed_turn_ramp_time = 0.0

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    self.low_speed_path_fallback = LowSpeedPathFallback()
    self.LoC = LongControl(self.CP)
    self.VM = VehicleModel(self.CP)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CI, DT_CTRL)

  def update(self):
    self.sm.update(15)
    if self.sm.updated["liveCalibration"]:
      self.pose_calibrator.feed_live_calib(self.sm['liveCalibration'])
    if self.sm.updated["livePose"]:
      device_pose = Pose.from_live_pose(self.sm['livePose'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_pose)

  def state_control(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['liveParameters']
    x = max(lp.stiffnessFactor, 0.1)
    sr = max(lp.steerRatio, 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if self.CP.lateralTuning.which() == 'torque':
      torque_params = self.sm['liveTorqueParameters']
      if self.sm.all_checks(['liveTorqueParameters']) and torque_params.useParams:
        self.LaC.update_live_torque_params(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    # Check which actuators can be enabled
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill
    CC.latActive = self.sm['selfdriveState'].active and not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                   (not standstill or self.CP.steerAtStandstill)
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and self.CP.openpilotLongitudinalControl
    # Preserve ordinary lateral road following.
    # Custom intersection-turn authorization remains in the
    # turn-intent and navigation-commit logic.


    if (self.CP.carFingerprint == "TESLA_MODEL_S_PREAP"
        and self.CP.openpilotLongitudinalControl and not self.CP.pcmCruise):
      CC.longActive = CC.longActive and bool(CS.pedalLongActive)

    actuators = CC.actuators
    actuators.longControlState = self.LoC.long_control_state

    # Enable blinkers while lane changing
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left
      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right

    if not CC.latActive:
      self.LaC.reset()
    if not CC.longActive:
      self.LoC.reset()

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    if not hasattr(self, 'normal_cruise_smoothing_enabled') or self.sm.frame % 100 == 0:
      self.normal_cruise_smoothing_enabled = self.params.get_bool("NAPAdaptiveAccel")
      self.nap_hill_feedback_enabled = self.params.get_bool("NAPPredictiveGrade")
    is_preap = self.CP.carFingerprint == "TESLA_MODEL_S_PREAP"
    cs_brake = bool(CS.brakePressed or (is_preap and getattr(CS, 'brake', 0.0) > 0.0))
    scarab = (is_preap and self.CP.openpilotLongitudinalControl
              and not self.CP.pcmCruise and self.sm['selfdriveState'].experimentalMode)
    if scarab and self.LoC.grade_ff > 0.0 and (long_plan.shouldStop or model_v2.action.shouldStop or long_plan.aTarget <= -0.50):
      self.LoC.grade_ff = 0.0
    cruise_capture_speed = None
    if (self.CP.carFingerprint == "TESLA_MODEL_S_PREAP"
        and self.normal_cruise_smoothing_enabled
        and CC.longActive and not CS.gasPressed and not cs_brake
        and long_plan.allowThrottle and not long_plan.hasLead and not long_plan.shouldStop
        and not model_v2.action.shouldStop
        and not scarab
        and long_plan.longitudinalPlanSource == log.LongitudinalPlan.LongitudinalPlanSource.cruise
        and self.sm.all_checks(['carState', 'longitudinalPlan', 'modelV2', 'selfdriveState'])):
      cruise_capture_speed = CS.vCruise * CV.KPH_TO_MS
      plan_speeds = getattr(long_plan, 'speeds', None)
      if plan_speeds is not None and len(plan_speeds) > 0 and math.isfinite(plan_speeds[-1]) and plan_speeds[-1] > 1.0:
        cruise_capture_speed = min(cruise_capture_speed, float(plan_speeds[-1]))
    hill_was_active = getattr(self, 'nap_hill_feedback_was_active', False)
    if not CC.longActive or not self.nap_hill_feedback_enabled:
      self.nap_hill_feedback_armed = False
    elif not hill_was_active:
      self.nap_hill_feedback_armed = True
    self.nap_hill_feedback_was_active = bool(CC.longActive)
    hill_load_accel = None
    grade_accel = None
    if (self.nap_hill_feedback_enabled and self.nap_hill_feedback_armed
        and CC.longActive and not CS.gasPressed and not cs_brake
        and CS.vEgo >= 8.0
        and self.calibrated_pose is not None
        and self.sm.all_checks(["livePose", "liveCalibration"])
        and self.sm["liveCalibration"].calStatus == log.LiveCalibrationData.Status.calibrated
        and not CS.leftBlinker and not CS.rightBlinker
        and abs(self.curvature) <= .008 and abs(CS.steeringAngleDeg) <= 25.):
      pitch = float(self.calibrated_pose.orientation.xyz[1])
      if math.isfinite(pitch) and abs(pitch) <= .14:
        grade_accel = 9.81 * math.sin(pitch)
        if cruise_capture_speed is not None:
          hill_load_accel = max(0., grade_accel)
    scarab_capture_speed = None
    if (scarab and CC.longActive and not CS.gasPressed and not cs_brake
        and long_plan.allowThrottle and not long_plan.hasLead and not long_plan.shouldStop
        and not model_v2.action.shouldStop and not CS.leftBlinker and not CS.rightBlinker
        and CS.vEgo >= 5.0 and abs(self.curvature) <= 0.005
        and abs(model_v2.action.desiredCurvature) <= 0.005
        and self.sm.all_checks(['carState', 'longitudinalPlan', 'modelV2', 'selfdriveState'])):
      scarab_capture_speed = CS.vCruise * CV.KPH_TO_MS
      plan_speeds = getattr(long_plan, 'speeds', None)
      if plan_speeds is not None and len(plan_speeds) > 0 and math.isfinite(plan_speeds[-1]) and plan_speeds[-1] > 1.0:
        scarab_capture_speed = min(scarab_capture_speed, float(plan_speeds[-1]))
    actuators.accel = float(self.LoC.update(
      CC.longActive, CS, long_plan.aTarget, long_plan.shouldStop, pid_accel_limits,
      cruise_capture_speed=cruise_capture_speed, hill_load_accel=hill_load_accel,
      grade_accel=grade_accel, scarab_capture_speed=None,
      personality=self.sm['selfdriveState'].personality))

    # Steering PID loop and lateral MPC
    # Reset desired curvature to current to avoid violating the limits on engage
    new_desired_curvature = model_v2.action.desiredCurvature if CC.latActive else self.curvature

    # Refresh cached params before turn commitment so both agree on the same tick.
    if self.sm.frame % 10 == 0:
      self.lane_clearance_guard_enabled = self.params.get_bool("NAPLaneClearanceGuard")
      self.nap_city_turns_enabled = self.params.get_bool("NAPCityTurns")
      self.dynamic_turn_tracking_enabled = False

    if self.sm.frame % 100 == 0:
      self.wide_low_speed_turns_enabled = False
      self.lane_centering_enabled = self.params.get_bool("NAPLaneCentering")
      self.lane_centering_strength = self.params.get("NAPLaneCenteringStrength", return_default=True)
      self.lane_centering_offset = self.params.get("NAPLaneCenterOffset", return_default=True)
      self.nap_follow_distance = self.params.get("NAPFollowDistance", return_default=True)

    # Resolve manual/navigation turn commitment before entrance shaping.
    # Authorized city-turn paths bypass optional wide-entry shaping below.
    new_desired_curvature = self.navigation_turn_commit.update(
      new_desired_curvature,
      CS,
      CC.latActive,
      model=model_v2,
      healthy=(self.CP.carFingerprint == "TESLA_MODEL_S_PREAP"
               and self.sm.all_checks(['modelV2', 'carState', 'liveCalibration'])
               and self.sm['liveCalibration'].calStatus == log.LiveCalibrationData.Status.calibrated),
      actual_curvature=self.curvature,
    )


    one_blinker = CS.leftBlinker != CS.rightBlinker

    # Low-speed visual path fallback when model action lags behind modelV2.position
    # on sharp signaled/unmarked turns (2.2-12 mph). All downstream limits apply.
    new_desired_curvature = self.low_speed_path_fallback.update(
      new_desired_curvature,
      CS.vEgo,
      model_v2,
      CS.leftBlinker,
      CS.rightBlinker,
      CC.latActive,
      CS.steeringPressed or getattr(CS, "steeringDisengage", False),
      dt=DT_CTRL,
      enabled=False,  # Disabled pending exit-safe Phase 2 verification
    )

    # Passive low-speed blinker smoothing (0-6.7 mph, pre-turn only):
    # Softens small limit-line turn-in/snap-straight twitches that trip Tesla's
    # stalk cancel cam, without zeroing slight alignment maneuvers or adding lag
    # to real launches/exits.
    raw_bl_k = float(new_desired_curvature)
    if (self.CP.carFingerprint == "TESLA_MODEL_S_PREAP"
        and CC.latActive
        and one_blinker
        and not CS.steeringPressed
        and not getattr(CS, "steeringDisengage", False)
        and abs(CS.steeringTorque) < 1.5
        and 0.0 <= CS.vEgo < 3.0
        and abs(self.desired_curvature) < 0.026
        and abs(CS.steeringAngleDeg) < 35.0
        and math.isfinite(raw_bl_k)):
      prev_bl_k = getattr(self, "_blinker_lowspd_curv", raw_bl_k)
      w_v = max(0.0, min(1.0, (3.0 - CS.vEgo) / 1.2))
      tau = 0.05 + 0.35 * w_v  # 0.40 s <= 4 mph, tapering to 0.05 s at 6.7 mph
      filt_k = prev_bl_k + (DT_CTRL / (tau + DT_CTRL)) * (raw_bl_k - prev_bl_k)
      self._blinker_lowspd_curv = filt_k
      # Smoothly release smoothing across |k| = 0.018 -> 0.026 (no step edge at launch)
      ak = abs(raw_bl_k)
      if ak <= 0.018:
        blend = 1.0
      elif ak >= 0.026:
        blend = 0.0
      else:
        t_r = (ak - 0.018) / 0.008
        blend = 1.0 - (t_r * t_r * (3.0 - 2.0 * t_r))
      new_desired_curvature = raw_bl_k + blend * (filt_k - raw_bl_k)
    else:
      self._blinker_lowspd_curv = raw_bl_k

    decision = getattr(self.navigation_turn_commit, 'decision', None)
    ctrl_now = time.monotonic()
    manual_city_intent = manual_turn_intent(CS, decision, model_v2, ctrl_now)
    nav_city_intent = navigation_turn_intent(CS, decision, model_v2, ctrl_now)
    # Keep the existing validated executor and rolling-entry geometry limits.
    # Both physical-stalk turns and verified synthetic navigation turns share
    # the same city-turn path conditioning; a lamp alone is never enough.
    manual_city_conditioning = (self.nap_city_turns_enabled and CC.latActive
                                and (manual_turn_intent(CS, decision, model_v2, ctrl_now, approach=True)
                                     or navigation_turn_intent(CS, decision, model_v2, ctrl_now, approach=True)))
    city_turn_path = manual_city_conditioning or manual_city_intent or nav_city_intent or getattr(self.navigation_turn_commit, 'active', False)
    # City turns must follow their model/commit path through the normal safety
    # limits, without an extra entrance-radius expansion or steering delay.
    wide_turns_enabled = getattr(self, 'wide_low_speed_turns_enabled', False) and not city_turn_path and not getattr(self, 'nap_turn_rate_assist_active', False)
    if wide_turns_enabled:
      turn_scale = low_speed_turn_scale(
        CS.vEgo,
        new_desired_curvature,
        one_blinker,
      )
    else:
      turn_scale = 1.0

    speed_mph = max(CS.vEgo, 0.0) * CV.MS_TO_MPH

    # Never carry low-speed turn smoothing into highway control.
    # Wide-turn behavior below 20 mph remains unchanged.
    if speed_mph >= LOW_SPEED_TURN_SMOOTH_END_MPH:
      self.low_speed_turn_curvature = new_desired_curvature
      self.low_speed_turn_smoothing_active = False
      self.low_speed_turn_ramp_time = 0.0

    early_turn_request = (
      wide_turns_enabled
      and CC.latActive
      and one_blinker
      and speed_mph < LOW_SPEED_TURN_END_MPH
      and abs(new_desired_curvature)
          >= LOW_SPEED_TURN_EARLY_CURVATURE
    )

    if (
        early_turn_request
        and not self.low_speed_turn_smoothing_active
    ):
      self.low_speed_turn_smoothing_active = True
      self.low_speed_turn_entry_active = True
      self.low_speed_turn_ramp_time = 0.0

    if wide_turns_enabled and CC.latActive and self.low_speed_turn_smoothing_active:
      # Smooth and widen only the entrance. At the apex, restore the
      # complete model target and permit a controlled catch-up rate.
      if self.low_speed_turn_entry_active:
        self.low_speed_turn_ramp_time += DT_CTRL

        entry_shape_complete = (
          self.low_speed_turn_ramp_time
          >= LOW_SPEED_TURN_ENTRY_MIN_SECONDS
          and abs(new_desired_curvature)
              >= LOW_SPEED_TURN_ENTRY_RELEASE_CURVATURE
        )

        entry_time_complete = (
          self.low_speed_turn_ramp_time
          >= LOW_SPEED_TURN_ENTRY_MAX_SECONDS
        )

        if (
            not one_blinker
            or entry_shape_complete
            or entry_time_complete
        ):
          self.low_speed_turn_entry_active = False

      entry_scale = (
        turn_scale
        if self.low_speed_turn_entry_active
        else 1.0
      )

      turn_target = new_desired_curvature * entry_scale

      winding_up = (
        self.low_speed_turn_curvature * turn_target >= 0.0
        and abs(turn_target)
            > abs(self.low_speed_turn_curvature)
      )

      if winding_up:
        if self.low_speed_turn_entry_active:
          ramp = min(
            self.low_speed_turn_ramp_time
            / LOW_SPEED_TURN_RAMP_SECONDS,
            1.0,
          )

          curvature_rate = (
            LOW_SPEED_TURN_RATE_START
            + ramp
            * (
              LOW_SPEED_TURN_RATE_MAX
              - LOW_SPEED_TURN_RATE_START
            )
          )
        else:
          curvature_rate = LOW_SPEED_TURN_RATE_CATCHUP
      else:
        curvature_rate = LOW_SPEED_TURN_RATE_OUT

      max_turn_delta = curvature_rate * DT_CTRL

      self.low_speed_turn_curvature = max(
        self.low_speed_turn_curvature - max_turn_delta,
        min(
          self.low_speed_turn_curvature + max_turn_delta,
          turn_target,
        ),
      )

      new_desired_curvature = (
        self.low_speed_turn_curvature
      )

      # Remain active through signal cancellation and the complete unwind.
      turn_finished = (
        abs(turn_target)
        < LOW_SPEED_TURN_EARLY_CURVATURE
        and abs(
          self.low_speed_turn_curvature - turn_target
        ) < 1e-4
      )

      if turn_finished:
        self.low_speed_turn_smoothing_active = False
        self.low_speed_turn_entry_active = False
        self.low_speed_turn_ramp_time = 0.0
    else:
      self.low_speed_turn_curvature = (
        new_desired_curvature
      )
      self.low_speed_turn_smoothing_active = False
      self.low_speed_turn_entry_active = False
      self.low_speed_turn_ramp_time = 0.0

    # One lane-position correction: centering preference constrained by clearance.
    # Both lane helpers yield to signaled/authorized turns and driver handover.
    lane_turn_plan = paired_turn_plan(decision, model_v2, time.monotonic())
    lane_maneuver = turn_maneuver_active(
      lane_turn_plan, city_turn_path=city_turn_path, smoothing=self.low_speed_turn_smoothing_active)
    new_desired_curvature += self.lane_position.update(
      model_v2, CS.vEgo, new_desired_curvature,
      centering_enabled=(self.lane_centering_enabled and self.CP.carFingerprint == "TESLA_MODEL_S_PREAP"),
      guard_enabled=(self.lane_clearance_guard_enabled and self.CP.carFingerprint == "TESLA_MODEL_S_PREAP"),
      active=CC.latActive,
      healthy=(self.sm.all_checks(['modelV2', 'liveCalibration', 'carState'])
               and self.sm['liveCalibration'].calStatus == log.LiveCalibrationData.Status.calibrated
               and CS.canValid and not CS.steerFaultTemporary and not CS.steerFaultPermanent),
      overriding=(CS.steeringPressed or getattr(CS, "steeringDisengage", False)
                  or CS.leftBlinker or CS.rightBlinker or CC.leftBlinker or CC.rightBlinker),
      maneuver=lane_maneuver,
      strength=self.lane_centering_strength,
      offset_setting=self.lane_centering_offset,
      dt=DT_CTRL,
    )
    if (self.lane_centering_enabled or self.lane_clearance_guard_enabled) and self.sm.frame % 200 == 0:
      cloudlog.info("NAP_LANE_POSITION reason=%s preferred_accel=%.4f combined_accel=%.4f constrained=%s margin=%s",
                    self.lane_position.reason, self.lane_centering.accel,
                    self.lane_position.applied_accel, self.lane_clearance_guard.preference_constrained,
                    self.lane_clearance_guard.predicted_margin)

    # Rear-axle swept-path and stop-bar L-entry shaping for low-speed turns.
    # Protects entry rear-track/curb clearance, then releases to full turn curvature.
    new_desired_curvature = self.low_speed_turn_geometry.update(
      new_desired_curvature,
      v_ego=CS.vEgo,
      actual_curvature=self.curvature,
      steering_angle_deg=CS.steeringAngleDeg,
      left_blinker=CS.leftBlinker,
      right_blinker=CS.rightBlinker,
      lat_active=CC.latActive,
      steering_pressed=CS.steeringPressed or getattr(CS, "steeringDisengage", False),
      city_turn_path=city_turn_path,
      model=model_v2,
      dt=DT_CTRL,
      enabled=(self.CP.carFingerprint == "TESLA_MODEL_S_PREAP" and not scarab),
    )

    # Optional tracking correction, before all ordinary curvature/actuator limits.
    tracking_now = time.monotonic()
    tracking_plan = paired_turn_plan(decision, model_v2, tracking_now)
    tracking_base = new_desired_curvature
    new_desired_curvature = self.dynamic_turn_tracking.update(
      tracking_base, self.curvature, CS.vEgo, model_v2, tracking_plan,
      enabled=(self.dynamic_turn_tracking_enabled and self.CP.carFingerprint == "TESLA_MODEL_S_PREAP"
               and not scarab and not manual_city_conditioning and not manual_city_intent and not (nav_city_intent and self.navigation_turn_commit.active)
               and not self.navigation_turn_commit.unified_manual.active),
      active=CC.latActive,
      healthy=(self.sm.all_checks(['modelV2', 'liveCalibration', 'carState', 'liveParameters'])
               and self.sm['liveCalibration'].calStatus == log.LiveCalibrationData.Status.calibrated
               and lp.valid and CS.canValid and not CS.steerFaultTemporary and not CS.steerFaultPermanent),
      overriding=(CS.steeringPressed or getattr(CS, "steeringDisengage", False)
                  or CS.brakePressed or CS.leftBlindspot or CS.rightBlindspot),
      now=tracking_now, dt=DT_CTRL,
    )
    if (self.dynamic_turn_tracking_enabled and self.sm.frame % 50 == 0
        and all(math.isfinite(v) for v in (tracking_base, new_desired_curvature, self.curvature, CS.vEgo))):
      cloudlog.info("NAP_DYNAMIC_TURN_TRACKING %s", json.dumps(dict(
        version=2, frame=model_v2.frameId, reason=self.dynamic_turn_tracking.reason,
        phase=tracking_plan.get('phase') if tracking_plan else None,
        base=tracking_base, requested=new_desired_curvature, actual=self.curvature,
        extra_accel=self.dynamic_turn_tracking.extra_accel,
        lane_confidence=self.dynamic_turn_tracking.confidence,
        speed=CS.vEgo), allow_nan=False))

    # ----------------------------------------------------------
    # NAP LOW-SPEED TURN RATE ASSIST
    #
    # The stock ISO jerk-derived curvature-rate limit is too slow for
    # some ~90-degree low-speed intersections. It can cause:
    #
    #   1. delayed steering on entry -> excessively wide turn
    #   2. delayed straightening on exit -> nose continues toward curb
    #
    # Start only on a signaled/authorized low-speed sharp turn.
    # Once started, latch through the unwind even if the blinker or
    # navigation ownership disappears at the apex.
    # ----------------------------------------------------------
    nap_turn_rate_override = None
    nap_allow_below_stock_rate = False

    nap_turn_speed_mph = max(float(CS.vEgo), 0.0) * CV.MS_TO_MPH
    nap_target_curvature = float(new_desired_curvature)
    nap_prev_curvature = float(self.desired_curvature)

    nap_turn_start_allowed = (
      CC.latActive
      and nap_turn_speed_mph <= NAP_TURN_RATE_ENABLE_MPH
      and (one_blinker or city_turn_path)
      and abs(nap_target_curvature) >= NAP_TURN_RATE_TRIGGER_CURVATURE
    )

    if nap_turn_start_allowed:
      self.nap_turn_rate_assist_active = True

    # Keep the faster rate alive through the entire steering unwind.
    # Release only after both requested and delivered curvature are
    # essentially straight again.
    if self.nap_turn_rate_assist_active:
      if (
        not CC.latActive
        or nap_turn_speed_mph >= NAP_TURN_RATE_RELEASE_MPH
      ):
        self.nap_turn_rate_assist_active = False

      elif (
        abs(nap_target_curvature) < NAP_TURN_RATE_RELEASE_CURVATURE
        and abs(nap_prev_curvature) < NAP_TURN_RATE_RELEASE_CURVATURE
        and abs(CS.steeringAngleDeg) < 8.0
      ):
        self.nap_turn_rate_assist_active = False

    nap_rolling_phase_rate = (
      self.low_speed_turn_geometry.rolling_entry_rate(CS.vEgo, NAP_TURN_RATE_IN)
      if (
        CC.latActive
        and (one_blinker or city_turn_path)
        and nap_turn_speed_mph <= NAP_TURN_RATE_ENABLE_MPH
        and abs(nap_target_curvature) >= NAP_TURN_RATE_RELEASE_CURVATURE
        and nap_target_curvature * self.low_speed_turn_geometry.turn_sign > 0.0
      )
      else None
    )

    if self.nap_turn_rate_assist_active or nap_rolling_phase_rate is not None:
      same_direction = (
        nap_prev_curvature == 0.0
        or nap_target_curvature == 0.0
        or nap_prev_curvature * nap_target_curvature > 0.0
      )

      winding_in = (
        same_direction
        and abs(nap_target_curvature) > abs(nap_prev_curvature)
      )

      if winding_in:
        if nap_rolling_phase_rate is not None:
          nap_turn_rate_override = nap_rolling_phase_rate
          nap_allow_below_stock_rate = True
        else:
          nap_turn_rate_override = NAP_TURN_RATE_IN
      elif self.nap_turn_rate_assist_active:
        nap_turn_rate_override = NAP_TURN_RATE_OUT

    # ----------------------------------------------------------
    # NAP CITY TURN FINAL DIRECTION GUARD
    #
    # The unified manual owner publishes direction intent; its executor
    # verifies fresh, matching geometry before enabling this sole final veto.
    # No earlier manual directional veto or independent turn lifecycle runs.
    # An opposite request is changed to zero only while the verified guard
    # is active. All ordinary curvature/rate and actuator limits still apply.
    # ----------------------------------------------------------
    _nav_req = ((decision or {}).get('navigation_turn') or {}).get('request') if isinstance(decision, dict) else None
    _nav_dir = _nav_req.get('direction') if isinstance(_nav_req, dict) else 0
    _manual_guard = (
      one_blinker
      and manual_city_intent
      and self.navigation_turn_commit.unified_manual.direction_guard
      and self.navigation_turn_commit.side == ('left' if CS.leftBlinker else 'right')
    )
    _nav_phase = (((decision or {}).get('navigation_turn') or {}).get('lifecycle') or {}).get('phase') if isinstance(decision, dict) else None
    _nav_guard = (
      nav_city_intent
      and _nav_dir in (1, 2)
      and _nav_phase in ('TURN', 'EXIT')
      and self.navigation_turn_commit.active
      and not (CS.leftBlindspot if _nav_dir == 1 else CS.rightBlindspot)
    )
    city_direction_guard = (
      CC.latActive
      and nap_turn_speed_mph <= 25.0
      and (_manual_guard or _nav_guard)
      and not CS.steeringPressed
      and not getattr(CS, "steeringDisengage", False)
      and CS.canValid
    )

    if city_direction_guard:
      _guard_dir = _nav_dir if _nav_guard else (1 if CS.leftBlinker else 2)
      # Ignore tiny straight-road micro-jitter (< 0.002) to avoid twitchy zero-clamping.
      if _guard_dir == 1 and new_desired_curvature > (0.002 if _nav_guard else 0.0):
        new_desired_curvature = 0.0
      elif _guard_dir == 2 and new_desired_curvature < (-0.002 if _nav_guard else 0.0):
        new_desired_curvature = 0.0

      # Only a current, paired, model-owned turn may soften new wind-in.
      # Leave the model path and longitudinal curvature preview untouched.
      if (self.nap_city_turns_enabled and not cs_brake
          and not CS.leftBlindspot and not CS.rightBlindspot):
        new_desired_curvature = soften_city_entry(
          new_desired_curvature, self.desired_curvature, CS.vEgo, tracking_plan,
          self.navigation_turn_commit.unified_manual.preview_heading_deg)

    # Tesla city-curve envelope experiment.
    # Disabled in vehicle operation pending replay/safety validation.
    city_curve_experiment_enabled = False
    city_curve_bonus = 0.0

    if city_curve_experiment_enabled and self.CP.carFingerprint == "TESLA_MODEL_S_PREAP":
      mph = max(float(CS.vEgo), 0.0) * CV.MS_TO_MPH

      if 10.0 < mph < 15.0:
        city_curve_bonus = 0.20 * (mph - 10.0) / 5.0
      elif 15.0 <= mph <= 20.0:
        city_curve_bonus = 0.20
      elif 20.0 < mph < 40.0:
        city_curve_bonus = 0.20 * (40.0 - mph) / 20.0

    preap_low_speed_hw_envelope = (
      self.CP.carFingerprint == "TESLA_MODEL_S_PREAP"
      and CC.latActive
      and nap_turn_speed_mph < 25.0
    )
    if preap_low_speed_hw_envelope and all(math.isfinite(x) for x in (CS.vEgo, lp.roll, lp.angleOffsetDeg, new_desired_curvature)):
      # Allow full sub-25 mph Pre-AP hardware/VM capability (360 deg, ~3.59 m/s^2)
      # while bounding desired_curvature just past hardware limits to avoid windup.
      v_safe = max(float(CS.vEgo), 0.0)
      k_neg = -self.VM.calc_curvature(math.radians(365.0 - lp.angleOffsetDeg), v_safe, lp.roll)
      k_pos = -self.VM.calc_curvature(math.radians(-365.0 - lp.angleOffsetDeg), v_safe, lp.roll)
      k_accel = 4.2 / (max(v_safe, 1.0) ** 2)
      k_min = max(k_neg, -k_accel)
      k_max = min(k_pos, k_accel)
      if math.isfinite(k_min) and math.isfinite(k_max) and k_min < k_max:
        new_desired_curvature = max(k_min, min(k_max, new_desired_curvature))

    # Bounded 0.10 s mid-turn dip hysteresis prevents brief model chatter from
    # unwinding steering mid-corner and tripping the blinker stalk cancel cam.
    if (not scarab and not city_turn_path
        and CC.latActive
        and not CS.steeringPressed
        and not getattr(CS, "steeringDisengage", False)
        and abs(CS.steeringTorque) < 1.5
        and nap_turn_speed_mph < 25.0
        and (one_blinker or self.nap_turn_rate_assist_active)
        and abs(self.desired_curvature) >= 0.012
        and new_desired_curvature * self.desired_curvature > 0.0
        and abs(new_desired_curvature) < abs(self.desired_curvature) - 0.003
        and not ManualTurnCommit.turn_exit_evidence(model_v2, new_desired_curvature)):
      self._midturn_dip_ticks += 1
      if self._midturn_dip_ticks <= 10:
        new_desired_curvature = self.desired_curvature
    else:
      self._midturn_dip_ticks = 0

    # Respect an active rolling-entry cap even when tracking or the dip hold
    # requests tighter steering. All ordinary downstream limits still apply.
    new_desired_curvature = self.low_speed_turn_geometry.constrain_rolling_entry(new_desired_curvature)
    self.desired_curvature, curvature_limited = clip_curvature(
      CS.vEgo,
      self.desired_curvature,
      new_desired_curvature,
      lp.roll,
      max_curvature_rate_override=nap_turn_rate_override,
      max_lateral_accel_bonus=city_curve_bonus,
      actuator_angle_envelope=preap_low_speed_hw_envelope,
      allow_below_stock_rate=nap_allow_below_stock_rate,
      calm_low_speed_cap=(0.12 if (not scarab and nap_turn_rate_override is None) else None),
    )
    lat_delay = self.sm["liveDelay"].lateralDelay + LAT_SMOOTH_SECONDS

    actuators.curvature = self.desired_curvature
    driver_handover = False
    motion_shaping_limited = False
    if self.CP.carFingerprint == "TESLA_MODEL_S_PREAP" and self.sm["selfdriveState"].active:
      try:
        from opendbc.car.lateral import get_max_angle_vm
        from opendbc.car.tesla.values import CarControllerParams
        co_ang = self.sm["carOutput"].actuatorsOutput.steeringAngleDeg
        v_raw = max(float(getattr(CS, "vEgoRaw", CS.vEgo)), 1.0)
        max_lim = min(359.0, get_max_angle_vm(v_raw, self.VM, CarControllerParams) - 1.5)
        inside_hw = math.isfinite(co_ang) and abs(co_ang) < max_lim
        driver_handover = (inside_hw and abs(co_ang - CS.steeringAngleDeg) < 0.5
                           and abs(CS.steeringTorque) >= 1.0)
        est_des = math.degrees(self.VM.get_steer_from_curvature(-self.desired_curvature, CS.vEgo, lp.roll)) + lp.angleOffsetDeg
        motion_shaping_limited = (inside_hw and speed_mph < 25.0
                                  and self.steer_limited_by_safety
                                  and abs(est_des - co_ang) <= 14.0)
      except Exception:
        pass
    steer, steeringAngleDeg, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                       self.steer_limited_by_safety, self.desired_curvature,
                                                       curvature_limited, lat_delay,
                                                       driver_handover=driver_handover,
                                                       motion_shaping_limited=motion_shaping_limited)
    actuators.torque = float(steer)
    actuators.steeringAngleDeg = float(steeringAngleDeg)

    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

    # Strictly read-only shadow telemetry for experimental rolling-entry analysis.
    try:
      shadow = self.rolling_entry_shadow.update(
        model_v2,
        v_ego=CS.vEgo,
        actual_curvature=self.curvature,
        requested_curvature=new_desired_curvature,
        clipped_curvature=self.desired_curvature,
        rolling_entry_limit=self.low_speed_turn_geometry.rolling_entry_limit,
        started_stopped=self.low_speed_turn_geometry.started_stopped,
        city_turn_path=city_turn_path,
        one_blinker=one_blinker,
        steering_pressed=CS.steeringPressed or getattr(CS, "steeringDisengage", False),
        lat_active=CC.latActive,
        enabled=self.CP.carFingerprint == "TESLA_MODEL_S_PREAP",
      )
      if shadow is not None and (shadow['rolling_limit_clamped'] or self.sm.frame % 50 == 0):
        cloudlog.info("NAP_ROLLING_ENTRY_SHADOW %s", json.dumps(shadow, allow_nan=False))
    except Exception:
      pass

    return CC, lac_log

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    if self.calibrated_pose is not None:
      CC.orientationNED = self.calibrated_pose.orientation.xyz.tolist()
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()

    CC.cruiseControl.override = CC.enabled and not CC.longActive and self.CP.openpilotLongitudinalControl
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)
    CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and not self.sm['longitudinalPlan'].shouldStop

    hudControl = CC.hudControl
    hudControl.setSpeed = float(CS.vCruiseCluster * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = CC.enabled
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    hudControl.leadDistanceBars = self.sm['selfdriveState'].personality.raw + 1
    if self.CP.carFingerprint == "TESLA_MODEL_S_PREAP":
      # The NAP selector, rather than personality, owns the actual time gap.
      gap = self.nap_follow_distance
      if type(gap) is int and 1 <= gap <= 7:
        hudControl.leadDistanceBars = gap
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture

    if self.sm['selfdriveState'].active:
      CO = self.sm['carOutput']
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        self.steer_limited_by_safety = abs(CC.actuators.steeringAngleDeg - CO.actuatorsOutput.steeringAngleDeg) > \
                                              STEER_ANGLE_SATURATION_THRESHOLD
      else:
        self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.desired_curvature
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool((self.sm['driverMonitoringState'].awarenessStatus < 0.) or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    self.pm.send('controlsState', dat)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
