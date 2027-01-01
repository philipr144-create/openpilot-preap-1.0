#!/usr/bin/env python3
import json
import math
from openpilot.selfdrive.controls.lib.curve_comfort import comfort_for_personality, read_curve_comfort, road_curve_speed
import time
import numpy as np
from openpilot.selfdrive.controls.lib.predictive_grade_assist import PredictiveGradeAssist
from openpilot.selfdrive.controls.lib.grade_forecast import assess_grade_forecast

import cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from opendbc.car.tesla.preap.accel_policy import accel_ceiling, limit_positive_accel
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.corner_assist import CornerAssist
from openpilot.selfdrive.controls.lib.turn_propulsion import TurnPropulsionPlan
from openpilot.selfdrive.controls.lib.scarab_city_turn import ScarabCityTurnLongitudinal, scarab_target, scarab_capture_rise
from openpilot.selfdrive.controls.lib.exp_autospeed import ExpAutospeed, lead_blocks_autospeed
from openpilot.selfdrive.controls.lib.turn_context import city_turn_intent, navigation_request_valid, manual_turn_intent
from openpilot.selfdrive.controls.lib.turn_context import route_reference_speed, maneuver_context
from openpilot.selfdrive.controls.lib.cruise_refinement import CruiseRefinement, model_support_weight
from openpilot.selfdrive.controls.lib.map_stop import MapStop, read_snapshot
from openpilot.selfdrive.controls.lib.normal_model_stop import NormalModelStop
from openpilot.selfdrive.controls.lib.normal_propulsion import NormalPropulsion
from openpilot.selfdrive.controls.lib.normal_coast_policy import model_requests_drive
from openpilot.selfdrive.controls.lib.model_forecast import assess_model_forecast, assess_model_intent
from openpilot.selfdrive.controls.lib.acceleration_handoff import braking_priority, UnifiedCruiseSmoother, PersonalityAccelerationLimit, MovingEngagement
from openpilot.selfdrive.controls.lib.road_longitudinal import RoadCurveGuard, LeadRecoveryGuard, curve_speed_profile

A_CRUISE_MAX_VALS = [1.2, 1.0, 1.0, 0.8]
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]

# Pre-AP follow-mode accel cap: imported lazily to avoid circular deps
_preap_follow_cache = None
def _get_preap_follow_limit(v_ego):
  global _preap_follow_cache
  if _preap_follow_cache is None:
    try:
      from opendbc.car.tesla.preap.constants import ACCEL_PREAP_BP, ACCEL_PREAP_FOLLOW
      _preap_follow_cache = (ACCEL_PREAP_BP, ACCEL_PREAP_FOLLOW)
    except ImportError:
      _preap_follow_cache = (None, None)
  bp, v = _preap_follow_cache
  if bp is None:
    return None
  return float(np.interp(v_ego, bp, v))
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
ALLOW_THROTTLE_THRESHOLD = 0.4
MIN_ALLOW_THROTTLE_SPEED = 2.5
PREAP_EXP_THROTTLE_OFF = 0.35
PREAP_EXP_THROTTLE_ON = 0.45

# Pre-AP Experimental longitudinal V2.
#
# gasPressProb is useful model context, but it is not the same thing as an
# acceleration limit. Keep the raw model permission separate from the actual
# geometry/profile MPC envelope.
PREAP_EXP_RECOVERY_MIN_ERROR = 0.50       # m/s below effective cruise
PREAP_EXP_MODEL_DRIVE_MIN = 0.05          # explicit positive E2E request
PREAP_EXP_MPC_DRIVE_MIN = 0.05            # cruise/MPC must also want propulsion
PREAP_EXP_DISAGREEMENT_CAP = 0.25         # bounded recovery when signals disagree
PREAP_EXP_COAST_ENTRY_RATE = 0.40         # m/s^3, gentle neutral -> coast entry
PREAP_EXP_NEUTRAL_TARGET = 0.05            # suppress tiny +/- accel chatter
PREAP_EXP_NEUTRAL_PREVIOUS = 0.12
# ACTIVE CANDIDATE (approved for controlled road test): apply gated
# op1.0-style Experimental autospeed; logs NAP_EXP_AUTOSPEED for diagnosis.
EXP_AUTOSPEED_APPLY = True
MAPPED_STOP_APPROACH_SPEED = 5.0 * CV.MPH_TO_MS
# Optional map preparation reaches crawl speed near the sign; full-stop
# authority remains with the existing model/MPC and route-stop state machine.
MAPPED_STOP_APPROACH_BUFFER_M = 5.0
NAV_SNAPSHOT = '/dev/shm/nap_navigation_desire.json'
STOP_SETTINGS = '/data/nap_turn_settings.json'
ROAD_STOP_SNAPSHOT = '/dev/shm/nap_road_stop.json'
MAP_CONTEXT_SNAPSHOT = '/dev/shm/nap_map_context.json'


def normal_model_stop_enabled(path=STOP_SETTINGS):
  try:
    with open(path) as stream:
      raw = stream.read(2049)
    return len(raw) <= 2048 and json.loads(raw).get("normal_model_stops") is True
  except (OSError, ValueError, TypeError, AttributeError):
    return False


def mapped_stop_setting_enabled(path=STOP_SETTINGS):
  try:
    with open(path) as stream:
      raw = stream.read(2049)
    return len(raw) <= 2048 and json.loads(raw).get('mapped_stop_slowdown') is True
  except (OSError, ValueError, TypeError, AttributeError):
    return False


def road_stop_speed_cap(path=ROAD_STOP_SNAPSHOT, settings=STOP_SETTINGS, now=None, v_ego=None):
  """Experimental road-only hint. Reject stale, ambiguous or inaccurate map matches."""
  now = time.monotonic() if now is None else now
  try:
    with open(settings) as stream:
      raw_setting = stream.read(2049)
    if len(raw_setting) > 2048 or json.loads(raw_setting).get('road_stop_slowdown') is not True:
      return None
    with open(path) as stream:
      raw = stream.read(2049)
    if len(raw) > 2048:
      return None
    state = json.loads(raw)
    received, expires = state['received_mono'], state['expires_mono']
    if (type(received) not in (int, float) or type(expires) not in (int, float)
        or not math.isfinite(received+expires) or not received <= now < expires
        or expires-received > 3):
      return None
    quality = state['position_quality']
    for name, limit in (('match_error_m', 8), ('gps_accuracy_m', 8),
                        ('gps_age_s', 1.5), ('heading_error_deg', 20)):
      value = quality[name]
      if (type(value) not in (int, float) or not math.isfinite(value)
          or not 0 <= value <= limit or name == 'gps_accuracy_m' and value == 0):
        return None
    stop = state['mapped_stop_sign']
    distance = stop['distance_m']
    if (not isinstance(stop.get('id'), str) or not stop['id']
        or type(distance) not in (int, float) or not math.isfinite(distance)
        or not -8 <= distance <= 200 or type(v_ego) not in (int, float)
        or not math.isfinite(v_ego) or not 0 <= v_ego <= 25):
      return None
    return math.sqrt(MAPPED_STOP_APPROACH_SPEED**2 + 2*.8*max(0.0, distance-MAPPED_STOP_APPROACH_BUFFER_M))
  except (OSError, ValueError, TypeError, KeyError, AttributeError, RecursionError):
    return None



def map_curve_speed_cap(path=MAP_CONTEXT_SNAPSHOT, now=None, v_ego=None, consumed_stops=(), include_stops=True, preview_distance=0.0, diagnostic=None, curve_sink=None, include_curves=True, comfort=None, anticipatory_speed_limit_enabled=False):
  """Fail-open map-context cruise ceiling.

  Uses the complete mapped curve corridor rather than one curve.
  Map information can only lower cruise. It never raises cruise,
  commands steering, or authorizes proceeding through an intersection.
  """
  def reject(reason):
    if diagnostic is not None:diagnostic['reason'] = reason
    return None
  if diagnostic is not None:diagnostic.clear()
  now = time.monotonic() if now is None else now
  if type(preview_distance) not in (int, float) or not math.isfinite(preview_distance) or not 0. <= preview_distance <= 200.:
    return reject('INVALID_PREVIEW')

  try:
    with open(path) as stream:
      raw = stream.read(65537)

    if len(raw) > 65536:
      return reject('SNAPSHOT_OVERSIZE')

    state = json.loads(raw)
    if diagnostic is not None and isinstance(state, dict):
      diagnostic['snapshot_status'] = state.get('status')
      diagnostic['source'] = state.get('source')

    if (
      state.get('version') not in (2, 3)
      or state.get('enabled') is not True
      or state.get('valid') is not True
      or state.get('control_valid') is not True
      or state.get('status') != 'ok'
    ):
      return reject('SNAPSHOT_DISABLED_OR_INVALID')

    received = state['mono_time']
    expires = state['expires_mono']

    if (
      type(received) not in (int, float)
      or type(expires) not in (int, float)
      or not math.isfinite(received + expires)
      or not received <= now < expires
      or expires - received > 3.0
    ):
      return reject('SNAPSHOT_STALE')

    if (
      type(v_ego) not in (int, float)
      or not math.isfinite(v_ego)
      or v_ego < 0.0
      or v_ego > 45.0
    ):
      return reject('INVALID_SPEED')

    match = state['match']

    match_error = match['distance_m']
    heading_error = match['heading_error_deg']
    confidence = match['confidence']

    for value in (
      match_error,
      heading_error,
      confidence,
    ):
      if (
        type(value) not in (int, float)
        or not math.isfinite(value)
      ):
        return reject('INVALID_MATCH')

    if (
      match_error < 0.0
      or match_error > 20.0
      or heading_error < 0.0
      or heading_error > 35.0
      or confidence < 0.55
      or confidence > 1.0
    ):
      return reject('MATCH_REJECTED')

    lookahead = state['lookahead_m']

    if (
      type(lookahead) not in (int, float)
      or not math.isfinite(lookahead)
      or lookahead < 80.0
      or lookahead > 550.0
    ):
      return reject('INVALID_LOOKAHEAD')

    # V3 publishes every relevant curve.
    # Fall back to the V2 single curve during transition.
    curves = state.get(
      'control_curves'
    )

    if not isinstance(curves, list):
      curve = state.get(
        'control_curve'
      )

      curves = (
        [curve]
        if isinstance(curve, dict)
        else []
      )

    caps = []
    # Map geometry is published at 2 Hz. Propagate its brief age at the
    # measured speed so approach/exit distances evolve at planner rate.
    # This does not extend the snapshot lifetime or lower its quality gates.
    traveled = v_ego * (now - received)

    # ------------------------------------------------------------
    # CURVE CORRIDOR
    #
    # Work backwards from every mapped curve target.
    # The minimum envelope naturally chains consecutive bends and
    # avoids accelerating between closely spaced curves.
    # ------------------------------------------------------------

    spatial = state.get('road_curvature')
    use_spatial = include_curves and state.get('road_curvature_version') == 1 and isinstance(spatial,list)
    if use_spatial and state.get('road_curvature_valid',False):
      spatial_comfort = read_curve_comfort() if comfort is None else comfort
      # Same freshness, route match, confidence and distance gates as events.
      # Malformed spatial geometry cannot fall back to a coarser event cap.
      previous = -math.inf
      spatial_pts = []
      for point in spatial[:96]:
        if not isinstance(point,dict):continue
        distance,k = point.get('distance'),point.get('curvature')
        if (type(distance) not in (int,float) or type(k) not in (int,float)
            or not math.isfinite(distance) or not math.isfinite(k)
            or distance <= previous or not 0. <= distance <= 450. or abs(k)>.12):
          continue
        previous = distance
        spatial_pts.append((distance, abs(k)))
      # 3-point median/min filter suppresses single-vertex OSM kinks on straight roads
      # while preserving real multi-point curves.
      n_pts = len(spatial_pts)
      for i, (distance, raw_k) in enumerate(spatial_pts):
        if n_pts >= 3:
          if i == 0:
            k_eff = min(raw_k, spatial_pts[1][1])
          elif i == n_pts - 1:
            k_eff = min(raw_k, spatial_pts[i - 1][1])
          else:
            k_eff = sorted((spatial_pts[i - 1][1], raw_k, spatial_pts[i + 1][1]))[1]
        else:
          k_eff = raw_k
        target = road_curve_speed(k_eff, spatial_comfort)
        if target is None or distance+5. <= traveled:continue
        if curve_sink is not None:
          curve_sink.append(dict(start=distance-traveled,end=distance+5.-traveled,
                                 curvature=k_eff,target=max(6.7,target),spatial=True))
    for curve in curves[:12] if include_curves and not use_spatial else []:
      if not isinstance(curve, dict):
        continue

      start = curve.get(
        'start_distance_m'
      )

      end = curve.get(
        'end_distance_m'
      )

      length = curve.get(
        'length_m'
      )

      target = curve.get(
        'target_speed_mps'
      )

      curvature = curve.get(
        'curvature'
      )

      values = (
        start,
        end,
        length,
        target,
        curvature,
      )

      if any(
        type(v) not in (int, float)
        or not math.isfinite(v)
        for v in values
      ):
        continue

      if (
        # Keep an active mapped curve authoritative through its exit.
        # start <= 0 < end means the vehicle is inside the curve, so its
        # independently calculated target remains the longitudinal ceiling.
        end - traveled <= 0.0
        or start > 450.0
        or end <= start
        or end > 500.0
        or length < 20.0
        or curvature < 0.0018
        or curvature > 0.12
        or target < 6.7
        or target > 31.0
      ):
        continue

      if curve_sink is not None:
        curve_sink.append(dict(start=start-traveled,end=end-traveled,
                               curvature=curvature,target=target))

      # Reserve measured travel during the existing control response.
      # The curve target remains geometry-owned and independent of speed.
      distance = max(
        0.0,
        start - traveled - preview_distance - max(6.0, 2.5*v_ego),
      )

      # Begin preparation earlier than the existing Relaxed cruise
      # deceleration envelope; this is not a new actuator/braking limit.
      comfort_decel = 0.6

      cap = math.sqrt(
        target * target
        + 2.0
        * comfort_decel
        * distance
      )

      caps.append(cap)

    # ------------------------------------------------------------
    # SUPERVISED CITY PREPARATION
    #
    # A mapped stop sign may prepare speed only when the user's
    # existing mapped-stop setting is enabled.
    #
    # It deliberately does NOT command a complete stop and does
    # NOT set shouldStop. Live perception / driver supervision
    # remains responsible for the actual intersection.
    # ------------------------------------------------------------

    if include_stops and mapped_stop_setting_enabled():
      events = state.get(
        'events',
        [],
      )

      if isinstance(events, list):
        for event in events[:16]:
          if not isinstance(event, dict):
            continue

          if event.get('type') != 'stop_sign' or str(event.get('node_id')) in consumed_stops:
            continue

          distance = event.get(
            'distance_m'
          )

          if (
            type(distance) not in (int, float)
            or not math.isfinite(distance)
            or distance < 0.0
            or distance > 220.0
          ):
            continue

          approach_target = MAPPED_STOP_APPROACH_SPEED

          cap = math.sqrt(
            approach_target ** 2
            + 2.0
            * 0.8
            * max(
              0.0,
              distance - traveled - MAPPED_STOP_APPROACH_BUFFER_M,
            )
          )

          caps.append(cap)

    # ------------------------------------------------------------
    # ANTICIPATORY SPEED LIMIT TRANSITIONS
    #
    # Smoothly prepare and roll down for upcoming lower speed limit
    # zones using forward offline map geometry.
    # ------------------------------------------------------------
    if anticipatory_speed_limit_enabled:
      usl = state.get('upcoming_speed_limit')
      if isinstance(usl, dict):
        target = usl.get('target_mps')
        dist = usl.get('distance_m')
        if (type(target) in (int, float) and type(dist) in (int, float)
            and math.isfinite(target) and math.isfinite(dist)
            and target > 0.0 and 0.0 <= dist - traveled <= 350.0):
          effective_dist = max(0.0, dist - traveled - 15.0)  # 15m buffer
          comfort_decel = 0.65  # gentle coasting regen
          cap = math.sqrt(target * target + 2.0 * comfort_decel * effective_dist)
          caps.append(cap)

    if not caps:
      if use_spatial and diagnostic is not None:
        diagnostic['reason'] = 'SPATIAL_PROFILE' if curve_sink else 'NO_APPLICABLE_CURVE'
        return None
      return reject('NO_APPLICABLE_CURVE')

    # IMPORTANT:
    # Do NOT compare this to current v_ego here.
    #
    # The map ceiling must constrain the future cruise target even
    # if the vehicle is presently slower and accelerating toward it.
    if diagnostic is not None:diagnostic['reason'] = 'AVAILABLE'
    return min(caps)

  except (
    OSError,
    ValueError,
    TypeError,
    KeyError,
    AttributeError,
    RecursionError,
  ):
    return reject('SNAPSHOT_READ_ERROR')

def navigation_speed_cap(path=NAV_SNAPSHOT, now=None, v_ego=None, consumed_stops=(), acquired_request=None, highway_exit_enabled=False):
  """Conservative cruise cap from fresh, well-matched route geometry."""
  now = time.monotonic() if now is None else now
  try:
    with open(path) as stream:
      raw = stream.read(2049)
    if len(raw) > 2048:
      return None
    state = json.loads(raw)
    if state.get('enabled') is not True or state.get('route_state') not in ('active', 'arrived'):
      return None
    received, expires = state['received_mono'], state['expires_mono']
    if (type(received) not in (int, float) or type(expires) not in (int, float)
        or not math.isfinite(received + expires) or not received <= now < expires
        or expires-received > 3):
      return None
    quality = state['position_quality']
    if state.get('version') == 4 and (quality.get('projection_valid') is not True
        or quality.get('path_ambiguous') is not False
        or type(quality.get('heading_error_deg')) not in (int, float)
        or not 0 <= quality['heading_error_deg'] <= 20
        or quality.get('gps_age_s', 99) + now-received > 2.2):
      return None
    for name, limit in (('match_error_m', 15), ('gps_accuracy_m', 28), ('gps_age_s', 1.5)):
      value = quality[name]
      if (type(value) not in (int, float) or not math.isfinite(value)
          or not 0 <= value <= limit or name == 'gps_accuracy_m' and value == 0):
        return None
    caps = []
    stop = state.get('mapped_stop_sign')
    if isinstance(stop, dict) and stop.get('id') not in consumed_stops and mapped_stop_setting_enabled():
      stop_distance = stop.get('distance_m')
      if (isinstance(stop.get('id'), str) and stop['id'] and
          type(stop_distance) in (int, float) and math.isfinite(stop_distance) and
          -8 <= stop_distance <= 250 and
          type(v_ego) in (int, float) and math.isfinite(v_ego) and 0 <= v_ego <= 25):
        # Advance hint only: roll toward the mapped point, never command a
        # stop or set shouldStop from map data alone.
        caps.append(math.sqrt(MAPPED_STOP_APPROACH_SPEED**2 + 2 * .8 * max(0.0, stop_distance-MAPPED_STOP_APPROACH_BUFFER_M)))
    maneuver = state['maneuver']
    kind, distance = maneuver['type'], maneuver['distance_m']
    if type(distance) not in (int, float) or not math.isfinite(distance) or distance < -8 or distance > 300:
      return min(caps) if caps else None
    # The caller supplies this lease only after CornerAssist accepted its
    # shared speed profile. Keep announcement/preparation until acquisition,
    # then let that profile own this turn's ceiling and release. A following
    # maneuver, arrival and mapped stops keep their independent constraints.
    if (kind in ('turn','end of road') and navigation_request_valid(acquired_request,now,allow_release=True)
        and state.get('route_id')==acquired_request['route_id']
        and state.get('maneuver_id')==acquired_request['maneuver_id']):
      return min(caps) if caps else None
    # Map guidance does not identify stop signs. Only turn, end-of-road,
    # highway exits and destination geometry contribute; the model still handles actual stops.
    target = route_reference_speed(maneuver, highway_exit_enabled=highway_exit_enabled)
    if target is None:
      return min(caps) if caps else None
    is_exit = highway_exit_enabled and kind in ('off ramp', 'fork')
    if kind != 'arrive' and not is_exit and maneuver.get('modifier') not in ('left', 'right', 'slight left', 'slight right'):
      return min(caps) if caps else None
    buffer = 30.0 if is_exit else (20.0 if kind != 'arrive' else 10.0)
    caps.append(math.sqrt(target * target + 2 * 1.0 * max(0.0, distance - buffer)))
    return min(caps)
  except (OSError, ValueError, TypeError, KeyError, AttributeError, RecursionError):
    return None

# Lookup table for turns
_A_TOTAL_MAX_V = [2.0, 2.5]
_A_TOTAL_MAX_BP = [20., 30.]

def get_max_accel(v_ego):
  return np.interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)

def get_coast_accel(pitch):
  return np.sin(pitch) * -5.65 - 0.3  # fitted from data using xx/projects/allow_throttle/compute_coast_accel.py

def limit_accel_in_turns(v_ego, angle_steers, a_target, CP):
  """
  This function returns a limited long acceleration allowed, depending on the existing lateral acceleration
  this should avoid accelerating when losing the target in turns
  """
  # FIXME: This function to calculate lateral accel is incorrect and should use the VehicleModel
  # The lookup table for turns should also be updated if we do this
  a_total_max = np.interp(v_ego, _A_TOTAL_MAX_BP, _A_TOTAL_MAX_V)
  a_y = v_ego ** 2 * angle_steers * CV.DEG_TO_RAD / (CP.steerRatio * CP.wheelbase)
  a_x_allowed = math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.))

  return [a_target[0], min(a_target[1], a_x_allowed)]


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    # Raw model gas/throttle probability permission.
    self.allow_throttle = True

    # Effective Pre-AP propulsion decision. In Experimental V2 this may remain
    # True during a narrowly validated recovery even if raw gasPressProb is low.
    self.propulsion_allowed = True
    self._exp_allow_throttle = None
    # Independent Normal-mode hysteresis. Keep the existing personality
    # acceleration envelopes and all lead/stop braking constraints unchanged.
    self._normal_allow_throttle = None

    self.corner_assist = CornerAssist()
    self.map_stop = MapStop()
    self.normal_model_stop = NormalModelStop(dt)
    self.turn_propulsion = TurnPropulsionPlan()
    self.scarab_city_turn_long = ScarabCityTurnLongitudinal()
    from openpilot.selfdrive.controls.lib.easy_trip_speed_engine import EasyTripSpeedEngine
    self.easy_trip_speed_engine = EasyTripSpeedEngine()
    self._speed_engine_out = None
    self._se_cfg_checked = 0.0
    self._se_enabled = False
    self._unified_turn_cap = None
    self._turn_cap_owner = 'none'
    self._raw_nav_cap = None
    # Faster post-curve/post-pause boost rebuild (all safety gates unchanged: lat<1.0, projLat<1.0, mAccel>=0, no lead/stop/dip).
    self.exp_autospeed = ExpAutospeed(min_req=-0.15, max_drop=0.60, speed_ramp_lo=-1.2, speed_ramp_span=1.7, max_boost=0.50, mean_filter_div=5.0, offset_rise_div=10.0)
    self._scarab_turn_cap = None
    from openpilot.selfdrive.controls.lib.turn_coordination import CoordinatedTurnPropulsion
    self.coordinated_turn_propulsion = CoordinatedTurnPropulsion()
    self.normal_propulsion = NormalPropulsion(dt)
    self.normal_propulsion_recovery = False
    self.cruise_refinement = CruiseRefinement(dt)
    self.cruise_smoother = UnifiedCruiseSmoother()
    self.moving_engagement = MovingEngagement()
    self.road_curve_guard = RoadCurveGuard(dt)
    self.lead_recovery_guard = LeadRecoveryGuard(dt)
    self.personality_accel_limit = PersonalityAccelerationLimit()

    self._is_preap = (CP.brand == "tesla" and CP.carFingerprint == "TESLA_MODEL_S_PREAP"
                       and CP.openpilotLongitudinalControl and not CP.pcmCruise)
    self._params = Params()
    self.nap_follow_dist = self._params.get("NAPFollowDistance", return_default=True) if self._is_preap else None
    self.nap_adaptive_accel = self._params.get_bool("NAPAdaptiveAccel") if self._is_preap else False
    self.nap_moving_engagement = self._params.get_bool("NAPMovingEngagement") if self._is_preap else False
    self.nap_navigation_maneuvers = self._params.get_bool("NAPNavigationManeuvers") if self._is_preap else False
    self.nap_map_driving_assist = self._params.get_bool("NAPMapDrivingAssist") if self._is_preap else False
    self.nap_turn_propulsion_assist = False
    self.nap_highway_exit_assist = self._params.get_bool("NAPHighwayExitAssist") if self._is_preap else False
    self.nap_predictive_grade = self._params.get_bool("NAPPredictiveGrade") if self._is_preap else False
    if self._is_preap:
      from opendbc.car.tesla.preap.lead_closing_assist import read_auto_speed_limit
      self.nap_auto_speed_limit = read_auto_speed_limit()
      self.nap_anticipatory_speed_limits = self.nap_auto_speed_limit and self._params.get_bool("NAPAnticipatorySpeedLimits")
    else:
      self.nap_auto_speed_limit = True
      self.nap_anticipatory_speed_limits = False
    self.nap_city_turns = self._params.get_bool("NAPCityTurns") if self._is_preap else False
    if self._is_preap:
      from opendbc.car.tesla.preap.lead_closing_assist import LeadClosingAssist, read_lead_closing_assist
      self.lead_closing_assist = LeadClosingAssist()
      self.lead_closing_assist_enabled = read_lead_closing_assist()
    else:
      self.lead_closing_assist = None
      self.lead_closing_assist_enabled = False
    self._frame = 0

    self.a_desired = init_a
    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.prev_accel_clip = [ACCEL_MIN, ACCEL_MAX]
    self.prev_turn_accel_max = ACCEL_MAX
    self._held_curve_target = None
    self._prev_abs_steer_deg = 0.0
    self.output_a_target = 0.0
    # NAP_PREDICTIVE_GRADE: unified single hill-assist owner (NAPPredictiveGrade).
    self.nap_v9e_grade = PredictiveGradeAssist(dt=self.dt)
    self.nap_grade_applied_last = 0.0
    self.phantom_brake_counter = 0
    self.output_should_stop = False
    self.handoff_request = 0.0
    self.handoff_reason = 'OFF'

    # NAP Experimental longitudinal arbitration.
    #
    # The Tesla drivetrain responds very clearly to transitions across
    # zero acceleration: positive torque -> lift -> regen can feel like
    # three separate pedal inputs. Keep model-only hesitation from
    # repeatedly crossing that boundary while preserving immediate
    # authority for verified leads, stops, speed ceilings and hard braking.
    self.exp_model_brake_frames = 0
    self.exp_long_state = "OFF"

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def _experimental_longitudinal_arbiter(
      self,
      model_accel,
      mpc_accel,
      v_cruise,
      driver_cruise_speed,
      v_ego,
      has_lead,
      should_stop_e2e,
      should_stop_mpc,
      map_should_stop,
      force_slow_decel,
      allow_throttle,
      gas_pressed,
      reset_state,
      model_braking_required=False,
      coast_accel=-0.30,
      recovery_weight=1.0,
      follow_recovery_eligible=False,
  ):
    """Tesla-aware Experimental longitudinal arbitration.

    Keep three concepts separate:

      * MPC / geometry acceleration authority
      * desired vehicle acceleration
      * model propulsion permission

    Verified braking, leads, stops and real speed ceilings retain immediate
    authority. A low gasPressProb alone is treated as a coast preference, not
    as a fake negative MPC acceleration ceiling.

    If modeld explicitly requests positive acceleration, MPC agrees, the car is
    materially below the effective cruise target, and no braking constraint is
    active, permit only a small bounded recovery even when gasPressProb is low.
    """

    model_accel = float(model_accel)
    mpc_accel = float(mpc_accel)
    coast_accel = float(coast_accel)
    raw_target = min(model_accel, mpc_accel)

    # Retained for existing diagnostics/tests. V2 intentionally has no
    # persistence timer which can turn weak hesitation into braking.
    self.exp_model_brake_frames = 0
    self.propulsion_allowed = bool(allow_throttle)

    # Preserve the existing pass-through behavior when Adaptive Accel is not
    # the owner, at low speed, on driver gas, or outside active longitudinal
    # control. Legacy no-throttle clipping remains outside this arbiter for
    # those modes.
    if (
      reset_state
      or gas_pressed
      or not self.nap_adaptive_accel
      or v_ego < 5.0
    ):
      self.exp_long_state = "PASS"
      return raw_target

    speed_error = max(
      0.0,
      float(v_cruise) - float(v_ego),
    )

    # A lowered map/navigation/curve target becomes a braking reason only once
    # the car is actually approaching that effective target.
    approaching_ceiling = (
      v_cruise < driver_cruise_speed - 0.30
      and v_ego >= v_cruise - 0.30
    )

    verified_slowdown = (
      model_braking_required
      or has_lead
      or should_stop_e2e
      or should_stop_mpc
      or map_should_stop
      or force_slow_decel
      or approaching_ceiling
      or mpc_accel < -0.20
      or model_accel <= -1.0
    )

    # Raw low throttle probability must never manufacture positive propulsion
    # while a real longitudinal constraint exists. Negative verified requests
    # retain immediate authority.
    if verified_slowdown:
      self.exp_long_state = "VERIFIED"

      # A detected lead is not itself a demand to hold near-zero model
      # acceleration. Both sources must request propulsion; the lead MPC
      # remains the hard upper bound, and all braking/stop gates still win.
      if (follow_recovery_eligible and has_lead and allow_throttle and raw_target > 0.0
          and not model_braking_required and not should_stop_e2e
          and not should_stop_mpc and not map_should_stop
          and not force_slow_decel and not approaching_ceiling
          and speed_error > .30):
        recovery = float(np.interp(speed_error,
          [0., .25, .75, 1.5, 2.5], [0., .04, .14, .28, .45]))
        support = min(.25, float(np.clip(recovery_weight, 0., 1.))
                      * max(0., recovery-model_accel))
        self.exp_long_state = "FOLLOW_RECOVER"
        return float(min(mpc_accel, model_accel + support))

      if raw_target <= 0.0 or allow_throttle:
        self.propulsion_allowed = bool(allow_throttle)
        return raw_target

      # The unusual case where a constraint is active but both accel sources
      # are still positive: remove added acceleration instead of inventing a
      # stronger brake request.
      self.propulsion_allowed = False
      target = min(raw_target, coast_accel)

      return float(min(0.0, target))

    # Existing bounded cruise-recovery envelope.
    recovery = float(np.interp(
      speed_error,
      [0.0, 0.25, 0.75, 1.50, 2.50],
      [0.0, 0.04, 0.14, 0.28, 0.45],
    ))

    # Fade optional recovery with model confidence instead of jumping from
    # positive cruise support to braking at the weak-coast threshold.
    recovery_weight = float(np.clip(recovery_weight, 0.0, 1.0))

    # --------------------------------------------------------------
    # Model-signal disagreement recovery
    # --------------------------------------------------------------
    #
    # gasPressProb can be below threshold at the same instant that the model's
    # explicit desiredAcceleration is positive. Do not let that metadata bit
    # force natural coast when:
    #
    #   * model acceleration is explicitly positive,
    #   * MPC also permits acceleration,
    #   * the car is materially below the effective target, and
    #   * no lead/stop/curve/braking constraint above is active.
    #
    # This is deliberately capped well below the normal accel envelope.
    disagreement_recovery = (
      not allow_throttle
      and speed_error >= PREAP_EXP_RECOVERY_MIN_ERROR
      and model_accel > PREAP_EXP_MODEL_DRIVE_MIN
      and mpc_accel > PREAP_EXP_MPC_DRIVE_MIN
    )

    if disagreement_recovery:
      self.propulsion_allowed = True
      self.exp_long_state = "RECOVER_LIMITED"

      target = min(
        mpc_accel,
        max(model_accel, recovery),
        PREAP_EXP_DISAGREEMENT_CAP,
      )

      # The normal Pre-AP positive-accel limiter below still controls the
      # actual rise rate. This cap is only arbitration authority.
      return float(target)

    # --------------------------------------------------------------
    # Normal raw-permission path
    # --------------------------------------------------------------

    if allow_throttle:
      self.propulsion_allowed = True
      target = min(
        mpc_accel,
        model_accel + min(0.25, recovery_weight * max(0.0, recovery - model_accel)),
      )

      self.exp_long_state = (
        "RECOVER"
        if speed_error > 0.30
        else "HOLD"
      )

      # The P85 makes tiny drive/coast/regen sign changes unusually obvious.
      # Neutralize only small unverified chatter; never mask real braking.
      if (
        abs(target) < PREAP_EXP_NEUTRAL_TARGET
        and abs(self.output_a_target) < PREAP_EXP_NEUTRAL_PREVIOUS
      ):
        target = 0.0

      return float(target)

    # --------------------------------------------------------------
    # Genuine model coast request
    # --------------------------------------------------------------
    #
    # No verified brake exists and the positive-model disagreement exception
    # did not qualify. Move toward the calibrated natural-coast acceleration,
    # but do not jump directly from positive drive torque into regen.
    self.propulsion_allowed = False
    self.exp_long_state = "COAST"

    target = min(
      raw_target,
      coast_accel,
    )

    return float(min(0.0, target))


  @staticmethod
  def parse_model(model_msg):
    if (len(model_msg.position.x) == ModelConstants.IDX_N and
      len(model_msg.velocity.x) == ModelConstants.IDX_N and
      len(model_msg.acceleration.x) == ModelConstants.IDX_N):
      x = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.position.x)
      v = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.velocity.x)
      a = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.acceleration.x)
      j = np.zeros(len(T_IDXS_MPC))
    else:
      x = np.zeros(len(T_IDXS_MPC))
      v = np.zeros(len(T_IDXS_MPC))
      a = np.zeros(len(T_IDXS_MPC))
      j = np.zeros(len(T_IDXS_MPC))
    if len(model_msg.meta.disengagePredictions.gasPressProbs) > 1:
      throttle_prob = model_msg.meta.disengagePredictions.gasPressProbs[1]
    else:
      throttle_prob = 1.0
    return x, v, a, j, throttle_prob

  @staticmethod
  def _scarab_target(model, mpc, valid, throttle, stop, forced):
    return scarab_target(model, mpc, valid, throttle, stop, forced)

  def update(self, sm):
    scarab = self._is_preap and sm['selfdriveState'].experimentalMode
    if scarab != getattr(self, '_scarab_active', False):
      # Drop transient NAP history only. Keep MPC, lead tracking and stop state.
      self._scarab_active = scarab
      self.cruise_smoother.reset()
      self.nap_v9e_grade.reset()
      self.nap_grade_applied_last = 0.0
      self.turn_propulsion.reset('MODE_CHANGED')
      self.coordinated_turn_propulsion.reset('MODE_CHANGED')
      self.scarab_city_turn_long.reset()
      self.exp_autospeed.reset()
      self._scarab_turn_cap = None
      self._exp_allow_throttle = None
      self._normal_allow_throttle = None
      self._held_curve_target = None
      self._prev_abs_steer_deg = 0.0
      self.corner_assist = CornerAssist()
      self.cruise_refinement = CruiseRefinement(self.dt)
      self.road_curve_guard = RoadCurveGuard(self.dt)
      self.prev_accel_clip = [ACCEL_MIN, ACCEL_MAX]
      self.prev_turn_accel_max = ACCEL_MAX
    self._frame += 1
    self.corner_assist.refresh()
    if self._is_preap and self._frame % 20 == 0:
      self.nap_follow_dist = self._params.get("NAPFollowDistance", return_default=True)
      self.nap_adaptive_accel = self._params.get_bool("NAPAdaptiveAccel")
      self.nap_moving_engagement = self._params.get_bool("NAPMovingEngagement")
      self.nap_navigation_maneuvers = self._params.get_bool("NAPNavigationManeuvers")
      self.nap_map_driving_assist = self._params.get_bool("NAPMapDrivingAssist")
      self.nap_turn_propulsion_assist = False
      self.nap_highway_exit_assist = self._params.get_bool("NAPHighwayExitAssist")
      self.nap_predictive_grade = self._params.get_bool("NAPPredictiveGrade")
      self.nap_city_turns = self._params.get_bool("NAPCityTurns")
      if self._is_preap:
        from opendbc.car.tesla.preap.lead_closing_assist import read_lead_closing_assist, read_auto_speed_limit
        self.lead_closing_assist_enabled = read_lead_closing_assist()
        self.nap_auto_speed_limit = read_auto_speed_limit()
      self.nap_anticipatory_speed_limits = self.nap_auto_speed_limit and self._params.get_bool("NAPAnticipatorySpeedLimits")
      self._cached_mapped_stop = mapped_stop_setting_enabled()
      self._cached_normal_model_stop = normal_model_stop_enabled()

    if len(sm['carControl'].orientationNED) == 3:
      accel_coast = get_coast_accel(sm['carControl'].orientationNED[1])
      experimental_coast_accel = accel_coast
    else:
      # Preserve legacy behavior for Normal mode while giving Experimental V2
      # a sane no-pitch fallback instead of treating ACCEL_MAX as "coast".
      accel_coast = ACCEL_MAX
      experimental_coast_accel = get_coast_accel(0.0)

    v_ego = sm['carState'].vEgo
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    # Always rebuild ceilings from the driver setting, never prior slowed speed.
    driver_cruise_speed = v_cruise_kph * CV.KPH_TO_MS
    v_cruise = driver_cruise_speed
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off
    force_slow_decel = sm['controlsState'].forceDecel

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    reset_state = reset_state or not v_cruise_initialized

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    personality = sm["selfdriveState"].personality
    accel_max = accel_ceiling(v_ego, personality) if self._is_preap else get_max_accel(v_ego)
    if self._is_preap:
      accel_max = self.personality_accel_limit.update(
        accel_max, personality, self.dt, speed=v_ego,
        reset=reset_state or sm['carState'].gasPressed or sm['carState'].standstill
        or not self.nap_adaptive_accel)
    cs_brake = bool(getattr(sm['carState'], 'brakePressed', False) or (self._is_preap and getattr(sm['carState'], 'brake', 0.0) > 0.0))
    lead_constraints = None
    if self._is_preap:
      lead_constraints = self.lead_recovery_guard.update(
        (sm['radarState'].leadOne, sm['radarState'].leadTwo), sm['modelV2'].leadsV3, v_ego,
        enabled=self.nap_adaptive_accel and not reset_state
                and not sm['carState'].gasPressed and not cs_brake,
        valid=sm.all_checks(service_list=['modelV2', 'radarState', 'carState']),
        now=sm.logMonoTime['radarState']/1e9,
        time_gap=get_T_FOLLOW(personality, self.nap_follow_dist),
        actuator_delay=self.CP.longitudinalActuatorDelay)
    planning_has_lead = (bool(sm['radarState'].leadOne.status)
                         or bool(sm['radarState'].leadTwo.status)
                         or lead_constraints is not None)

    accel_clip = [ACCEL_MIN, accel_max]
    steer_angle_without_offset = sm['carState'].steeringAngleDeg - sm['liveParameters'].angleOffsetDeg
    scarab_turn_cap = None
    if scarab:
      # Keep the exact same mid-curve a_x_allowed limit, but apply it post-MPC
      # with +1.5 m/s^3 exit recovery so MPC does not emit artificial negative
      # spikes when a_y crosses a_total_max or lag 0.65-1.25 s on curve exit.
      _, raw_turn_upper = limit_accel_in_turns(v_ego, steer_angle_without_offset, [ACCEL_MIN, accel_max], self.CP)
      if reset_state or self._scarab_turn_cap is None or raw_turn_upper <= self._scarab_turn_cap:
        self._scarab_turn_cap = float(raw_turn_upper)
      else:
        self._scarab_turn_cap = min(float(raw_turn_upper), self._scarab_turn_cap + 0.25)
      scarab_turn_cap = self._scarab_turn_cap
    else:
      self._scarab_turn_cap = None
      accel_clip = limit_accel_in_turns(v_ego, steer_angle_without_offset, accel_clip, self.CP)

    _, _, _, _, throttle_prob = self.parse_model(sm['modelV2'])
    was_effective_permission = self.propulsion_allowed

    # Raw model permission remains available for diagnostics and legacy modes.
    # Experimental V2 computes a separate effective propulsion decision later.
    self.allow_throttle = throttle_prob > ALLOW_THROTTLE_THRESHOLD or v_ego <= MIN_ALLOW_THROTTLE_SPEED
    self.propulsion_allowed = self.allow_throttle

    experimental_preap = (
      self._is_preap
      and sm['selfdriveState'].experimentalMode
      and self.nap_adaptive_accel
    )

    # Keep the raw 0.4 permission for diagnostics and legacy behavior. Only
    # active Experimental V2 gets hysteresis; braking authority below remains
    # independent of this preference and bypasses the final comfort limiter.
    effective_allow_throttle = self.allow_throttle
    if experimental_preap and not reset_state and not sm['carState'].gasPressed and v_ego >= 5.0:
      if self._exp_allow_throttle is None:
        self._exp_allow_throttle = self.allow_throttle
      else:
        threshold = PREAP_EXP_THROTTLE_OFF if self._exp_allow_throttle else PREAP_EXP_THROTTLE_ON
        self._exp_allow_throttle = math.isfinite(throttle_prob) and throttle_prob > threshold
      effective_allow_throttle = self._exp_allow_throttle
    else:
      self._exp_allow_throttle = None

    # The legacy single-threshold Normal permission can repeatedly switch
    # between propulsion and a negative coast ceiling on winding roads.
    # Match Experimental's narrow hysteresis; do not change allowed accel.
    if (self._is_preap and self.nap_adaptive_accel
        and not sm['selfdriveState'].experimentalMode
        and not reset_state and not sm['carState'].gasPressed
        and v_ego >= 5.0):
      if self._normal_allow_throttle is None:
        self._normal_allow_throttle = self.allow_throttle
      else:
        threshold = PREAP_EXP_THROTTLE_OFF if self._normal_allow_throttle else PREAP_EXP_THROTTLE_ON
        self._normal_allow_throttle = math.isfinite(throttle_prob) and throttle_prob > threshold
      effective_allow_throttle = self._normal_allow_throttle
    else:
      self._normal_allow_throttle = None

    # One recovery-permission history across Chill/Experimental. This does
    # not replace either mode's model/MPC/stop selection or final handoff.
    was_normal_recovery = self.normal_propulsion_recovery
    self.normal_propulsion_recovery = self.normal_propulsion.update(
      sm['modelV2'], v_ego, driver_cruise_speed,
      enabled=self._is_preap and self.nap_adaptive_accel and not scarab,
      valid=sm.all_checks(service_list=['modelV2', 'carState', 'radarState']),
      blocked=reset_state or sm['carState'].gasPressed or getattr(sm['carState'], 'brakePressed', False)
      or getattr(sm['carState'], 'brake', 0.0) > 0.0
      or force_slow_decel or self.normal_model_stop.active
      or planning_has_lead
      or sm['modelV2'].action.shouldStop
      # The preceding map release remains a real speed restriction until
      # it unwinds; don't resurrect model-only propulsion across that handoff.
      or (self.cruise_refinement.map_cap is not None
          and self.cruise_refinement.map_cap < driver_cruise_speed - 0.30))
    effective_allow_throttle = effective_allow_throttle or self.normal_propulsion_recovery
    self.propulsion_allowed = effective_allow_throttle

    if self._is_preap:
      if self.normal_propulsion_recovery and not was_normal_recovery and not self.allow_throttle:
        self.prev_accel_clip[1] = self.prev_turn_accel_max
      elif experimental_preap and self.prev_accel_clip[1] < 0.0:
        # Entering V2 must not inherit a legacy temporary coast ceiling.
        self.prev_accel_clip[1] = self.prev_turn_accel_max
      elif not experimental_preap and effective_allow_throttle and not was_effective_permission:
        # A new effective Normal permission, not a raw 0.4 threshold crossing,
        # ends a temporary coast ceiling. The downstream positive-accel ramp
        # still controls propulsion recovery.
        self.prev_accel_clip[1] = self.prev_turn_accel_max

    self.prev_turn_accel_max = accel_clip[1]

    # Smooth curve exit: restrict how fast the acceleration cap can increase.
    # 0.025 per frame (at 20Hz) = 0.5 m/s^2 per second.
    if not reset_state and accel_clip[1] > self.prev_accel_clip[1]:
      accel_clip[1] = min(accel_clip[1], self.prev_accel_clip[1] + 0.025)

    if reset_state:
      self.v_desired_filter.x = v_ego
      # Clip aEgo to cruise limits to prevent large accelerations when becoming active
      self.a_desired = np.clip(sm['carState'].aEgo, accel_clip[0], accel_clip[1])

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    if not scarab and not effective_allow_throttle and not (self._is_preap and self.nap_adaptive_accel):
      # Legacy behavior with adaptive control disabled. Adaptive coast requests
      # are shaped after selection, independently of physical MPC limits.
      clipped_accel_coast = max(accel_coast, accel_clip[0])
      clipped_accel_coast_interp = np.interp(v_ego, [MIN_ALLOW_THROTTLE_SPEED, MIN_ALLOW_THROTTLE_SPEED*2], [accel_clip[1], clipped_accel_coast])
      accel_clip[1] = min(accel_clip[1], clipped_accel_coast_interp)

    if force_slow_decel:
      v_cruise = 0.0

    map_cap, map_should_stop = None, False
    if self._is_preap:
      map_cap, map_should_stop = self.map_stop.update(
        read_snapshot(NAV_SNAPSHOT), read_snapshot("/dev/shm/nap_brake_resume.json"),
        enabled=self.nap_map_driving_assist and getattr(self, '_cached_mapped_stop', mapped_stop_setting_enabled()), active=not reset_state,
        inputs_valid=sm.all_checks(service_list=["carState", "controlsState", "selfdriveState"]),
        v_ego=v_ego, gas=sm["carState"].gasPressed, now=time.monotonic())
      if map_cap is not None:
        v_cruise = min(v_cruise, map_cap)

    scarab_limit_cap = None
    if scarab:
      curve_binding = False
      road_speed_profile = None
      map_diagnostic = {'reason': 'SCARAB'}
      if not reset_state and self.nap_anticipatory_speed_limits:
        # Keep Scarab stock for curves/stops, but honor MPP anticipatory speed limits.
        limit_cap = map_curve_speed_cap(
          v_ego=v_ego, include_curves=False, include_stops=False,
          consumed_stops=self.map_stop.consumed,
          anticipatory_speed_limit_enabled=True)
        if limit_cap is not None:
          scarab_limit_cap = limit_cap
          curve_target = self.cruise_refinement.curve_target(
            limit_cap, driver_cruise_speed, v_ego,
            not sm['carState'].gasPressed)
          v_cruise = min(v_cruise, curve_target)
          map_diagnostic = {'reason': 'SCARAB_MPP_SPEED_LIMIT'}
      turn_decision = read_snapshot("/dev/shm/nap_navigation_decision.json")
    else:
      # Read one turn decision for both route/profile arbitration and the MPC.
      city_turn_cap = None
      turn_decision = None
      acquired_navigation_request = None
      if self._is_preap:
        turn_decision = read_snapshot("/dev/shm/nap_navigation_decision.json")
        self.maneuver_context = maneuver_context(turn_decision, time.monotonic(), sm['modelV2'].frameId)
        city_turn_cap = self.corner_assist.prepare(sm, self.CP, reset_state, driver_cruise_speed, turn_decision)
        if type(city_turn_cap) in (int, float) and math.isfinite(city_turn_cap) and 0. < city_turn_cap <= driver_cruise_speed:
          v_cruise = min(v_cruise, city_turn_cap)
          if isinstance(turn_decision,dict) and turn_decision.get('signal_owner')=='navigation':
            nav_turn=turn_decision.get('navigation_turn')
            acquired_navigation_request=nav_turn.get('request') if isinstance(nav_turn,dict) else None
        else:
          city_turn_cap = None

      map_diagnostic = {'reason': 'DISABLED_OR_INACTIVE'}
      curve_cap = None
      curve_recovery_limit = None  # Old log field retained; no second curve gate.
      eff_comfort = comfort_for_personality(self.corner_assist.comfort, personality) if self._is_preap else self.corner_assist.comfort
      model_curve = self.road_curve_guard.update(
        sm['modelV2'], v_ego, eff_comfort,
        enabled=self._is_preap and self.nap_map_driving_assist and not reset_state
                and not sm['carState'].gasPressed and not cs_brake,
        valid=sm.all_checks(service_list=['modelV2', 'carState']),
        model_time=sm.logMonoTime['modelV2']/1e9, now=time.monotonic())
      road_speed_profile = None
      curve_binding = False
      self._raw_nav_cap = None
      if self._is_preap and not reset_state:
        _now_se_pre = time.monotonic()
        if _now_se_pre - self._se_cfg_checked >= 0.5:
          self._se_cfg_checked = _now_se_pre
          try:
            _et_c = read_snapshot('/data/nap_easy_trip_config.json')
            self._se_enabled = bool(isinstance(_et_c, dict) and _et_c.get('enabled') is True and _et_c.get('speed_assist_enabled') is True)
          except Exception:
            self._se_enabled = False
        if self.nap_navigation_maneuvers and not self._se_enabled:
          self._raw_nav_cap = navigation_speed_cap(v_ego=v_ego, consumed_stops=self.map_stop.consumed,
                                                   acquired_request=acquired_navigation_request,
                                                   highway_exit_enabled=self.nap_highway_exit_assist)
        if self.nap_map_driving_assist or self.nap_anticipatory_speed_limits:
          mapped_curves = []
          if self.nap_map_driving_assist:
            # Keep all existing freshness/match/geometry gates. Collect map
            # geometry for qualification, not an unconditional scalar speed cap.
            map_curve_speed_cap(v_ego=v_ego, include_stops=False,
                                diagnostic=map_diagnostic, curve_sink=mapped_curves, comfort=eff_comfort)
          # Stop preparation and anticipatory speed limits remain separate from
          # road-curve MPC profile.
          curve_cap = map_curve_speed_cap(v_ego=v_ego, include_curves=False,
                                          consumed_stops=self.map_stop.consumed,
                                          anticipatory_speed_limit_enabled=self.nap_anticipatory_speed_limits)
          if self.nap_map_driving_assist:
            # Forecast distance from the existing MPC trajectory when usable;
            # otherwise initialize from measured speed.
            positions = self.mpc.x_sol[:,0] - self.mpc.x_sol[0,0]
            if (not np.all(np.isfinite(positions)) or np.any(np.diff(positions)<0.)
                or positions[-1] < max(10.,v_ego*2.)):
              positions = np.maximum(0.,v_ego*T_IDXS_MPC)
            road_speed_profile = curve_speed_profile(
              model_curve, mapped_curves, positions.tolist(), v_ego, driver_cruise_speed,
              eff_comfort, self.CP.longitudinalActuatorDelay, map_diagnostic)
            abs_steer = abs(float(getattr(sm['carState'], 'steeringAngleDeg', 0.0)))
            if sm['carState'].gasPressed or cs_brake:
              self._held_curve_target = None
            elif road_speed_profile is not None:
              raw_min = min(road_speed_profile)
              if raw_min < driver_cruise_speed - 0.3:
                if self._held_curve_target is None:
                  self._held_curve_target = max(raw_min, min(v_ego, driver_cruise_speed))
                elif raw_min <= self._held_curve_target:
                  self._held_curve_target = max(raw_min, self._held_curve_target - 4.0 * self.dt)
                else:
                  p_idx = int(getattr(personality, 'raw', personality)) if personality is not None else 1
                  release_rate = {0: 3.0, 1: 2.0, 2: 1.3}.get(p_idx, 2.0)
                  in_active_apex = abs_steer >= 12.0 and abs_steer >= self._prev_abs_steer_deg - 1.5
                  if not in_active_apex:
                    self._held_curve_target = min(raw_min, self._held_curve_target + release_rate * self.dt)
                near_n = min(len(road_speed_profile), 6)
                stabilized = list(road_speed_profile)
                for _ci in range(near_n):
                  stabilized[_ci] = min(stabilized[_ci], self._held_curve_target)
                road_speed_profile = tuple(stabilized)
              else:
                if self._held_curve_target is not None:
                  p_idx = int(getattr(personality, 'raw', personality)) if personality is not None else 1
                  release_rate = {0: 3.2, 1: 2.2, 2: 1.4}.get(p_idx, 2.2)
                  in_active_apex = abs_steer >= 12.0 and abs_steer >= self._prev_abs_steer_deg - 1.5
                  if not in_active_apex:
                    self._held_curve_target = min(driver_cruise_speed, self._held_curve_target + release_rate * self.dt)
                  if self._held_curve_target >= driver_cruise_speed - 0.25:
                    self._held_curve_target = None
                  else:
                    stabilized = list(road_speed_profile)
                    for _ci in range(min(len(stabilized), 6)):
                      stabilized[_ci] = min(stabilized[_ci], self._held_curve_target)
                    road_speed_profile = tuple(stabilized)
            else:
              self._held_curve_target = None
            self._prev_abs_steer_deg = abs_steer
            curve_binding = (road_speed_profile is not None
                             and min(road_speed_profile)<driver_cruise_speed-.3)
      if self._is_preap:
        # This old release history now belongs only to mapped stop preparation and anticipatory speed caps.
        curve_target = self.cruise_refinement.curve_target(
          curve_cap, driver_cruise_speed, v_ego,
          (self.nap_map_driving_assist or self.nap_anticipatory_speed_limits) and not reset_state and not sm['carState'].gasPressed)
        v_cruise = min(v_cruise, curve_target)

    # The standard-mode corner governor is a restrictive envelope only. It
    # cannot create turn intent or supersede a tighter existing map/MPC cap.
    scarab_turn_accel_upper = None
    if self._is_preap:
      cs, model = sm['carState'], sm['modelV2']
      turn_now = time.monotonic()
      _nt_req = ((turn_decision or {}).get('navigation_turn') or {}).get('request') if isinstance(turn_decision, dict) else None
      _nt_dir = _nt_req.get('direction') if isinstance(_nt_req, dict) and _nt_req.get('direction') in (1, 2) else None
      _exp_dir = _nt_dir if _nt_dir in (1, 2) else (1 if cs.leftBlinker else 2 if cs.rightBlinker else None)
      turn_valid = (sm.all_checks(service_list=['carState', 'carControl', 'modelV2', 'controlsState'])
                    and city_turn_intent(cs, turn_decision, model, turn_now)
                    and _exp_dir in (1, 2)
                    and turn_decision.get('final_desire') ==
                      ('turnLeft' if _exp_dir == 1 else 'turnRight')
                    and bool(sm['carControl'].latActive))
      # Restrictive corner speed & combined-accel ceiling applies in both Normal
      # and Experimental Mode (auto-switch enters Experimental below 35 mph).
      turn_speed_cap, scarab_turn_accel_upper = self.scarab_city_turn_long.update(
        enabled=self.nap_city_turns,
        experimental_mode=False,
        active_long=bool(sm['carControl'].longActive) and not reset_state,
        model=model, v_ego=float(v_ego), driver_cruise=float(driver_cruise_speed),
        left_blinker=bool(cs.leftBlinker), right_blinker=bool(cs.rightBlinker),
        actual_curvature=float(sm['controlsState'].curvature),
        gas_pressed=bool(cs.gasPressed), brake_pressed=bool(cs.brakePressed or getattr(cs, 'brake', 0.0) > 0.0),
        now=turn_now, turn_authorized=turn_valid, signal_direction=_nt_dir,
        steer_ratio=float(self.CP.steerRatio), wheelbase=float(self.CP.wheelbase),
        actual_steer_deg=float(getattr(cs, 'steeringAngleDeg', 0.0)))
      if scarab_turn_accel_upper is not None:
        accel_clip[1] = min(accel_clip[1], scarab_turn_accel_upper)
        accel_clip[0] = min(accel_clip[0], accel_clip[1])

    self._speed_engine_out = None
    if self._is_preap:
      _cs_se = sm['carState']
      _nav_se = read_snapshot(NAV_SNAPSHOT)
      # Single turn-speed owner: yield EasyTripSpeedEngine whenever scarab_city_turn_long
      # owns an acquired turn ceiling (nav OR manual), eliminating stacked min() caps.
      _ct_acq = bool(turn_speed_cap is not None)
      self._speed_engine_out = self.easy_trip_speed_engine.update(
        nav=_nav_se,
        now=time.monotonic(),
        v_ego=float(v_ego),
        driver_cruise_mps=float(driver_cruise_speed),
        personality=personality,
        active=bool(not reset_state and sm['carControl'].longActive and self._se_enabled),
        gas_pressed=bool(_cs_se.gasPressed),
        brake_pressed=bool(_cs_se.brakePressed or getattr(_cs_se, 'brake', 0.0) > 0.0),
        has_lead=bool(planning_has_lead),
        highway_exit_enabled=bool(getattr(self, 'nap_highway_exit_assist', False)),
        mapped_stop_enabled=bool(self.nap_map_driving_assist and getattr(self, '_cached_mapped_stop', mapped_stop_setting_enabled())),
        consumed_stops=self.map_stop.consumed,
        city_turn_acquired=_ct_acq,
        cancelled_maneuvers=turn_decision.get('cancelled_maneuvers') if isinstance(turn_decision, dict) else None,
      )
      # Smooth single-owner handoff across nav_cap / easy_trip / scarab_city_turn.
      _cand_cap = None
      _cand_owner = 'none'
      if turn_speed_cap is not None:
        _cand_cap = float(turn_speed_cap)
        _cand_owner = ('feasibility' if str(self.scarab_city_turn_long.reason).startswith('FEAS_') else 'scarab_city_turn')
      elif self._speed_engine_out is not None and self._speed_engine_out.cap_mps is not None:
        _cand_cap = float(self._speed_engine_out.cap_mps)
        _cand_owner = 'easy_trip'
      elif self._raw_nav_cap is not None and not reset_state:
        _cand_cap = float(self._raw_nav_cap)
        _cand_owner = 'nav_cap'
      self._turn_cap_owner = _cand_owner
      if reset_state or _cs_se.gasPressed or _cs_se.brakePressed or getattr(_cs_se, 'brake', 0.0) > 0.0:
        self._unified_turn_cap = None
      elif _cand_cap is not None:
        if self._unified_turn_cap is None:
          self._unified_turn_cap = min(float(driver_cruise_speed), max(float(v_ego), _cand_cap))
        elif _cand_cap <= self._unified_turn_cap:
          self._unified_turn_cap = max(_cand_cap, self._unified_turn_cap - 2.4 * self.dt)
        else:
          _p_idx = int(getattr(personality, 'raw', personality)) if personality is not None else 1
          _rel = {0: 2.8, 1: 2.1, 2: 1.6}.get(_p_idx, 2.1)
          self._unified_turn_cap = min(_cand_cap, self._unified_turn_cap + _rel * self.dt)
        v_cruise = min(v_cruise, self._unified_turn_cap)
      elif self._unified_turn_cap is not None:
        _p_idx = int(getattr(personality, 'raw', personality)) if personality is not None else 1
        _rel = {0: 2.8, 1: 2.1, 2: 1.6}.get(_p_idx, 2.1)
        self._unified_turn_cap = min(float(driver_cruise_speed), self._unified_turn_cap + _rel * self.dt)
        if self._unified_turn_cap >= float(driver_cruise_speed) - 0.25 or planning_has_lead:
          self._unified_turn_cap = None
        else:
          v_cruise = min(v_cruise, self._unified_turn_cap)
      if (self._speed_engine_out.state == 'ON_RAMP_BOOST'
          and self._speed_engine_out.accel_upper is not None
          and not planning_has_lead
          and scarab_turn_accel_upper is None):
        accel_clip[1] = max(accel_clip[1], min(2.2, float(self._speed_engine_out.accel_upper)))

    self.road_curve_profile = road_speed_profile
    self.road_curve_diagnostic = map_diagnostic

    # Optional Pre-AP follow cap. The NAPAdaptiveAccel toggle is the master
    # gate; when disabled, personality and the normal MPC limits apply.
    if (self._is_preap and self.nap_adaptive_accel
        and planning_has_lead):
      follow_limit = _get_preap_follow_limit(v_ego)
      if follow_limit is not None:
        accel_clip[1] = min(accel_clip[1], follow_limit)

    self.mpc.set_weights(prev_accel_constraint, personality=sm['selfdriveState'].personality)
    self.mpc.set_cur_state(self.v_desired_filter.x, self.a_desired)
    self.mpc.update(sm['radarState'], v_cruise, personality=sm['selfdriveState'].personality, nap_follow_dist=self.nap_follow_dist, max_accel=accel_clip[1],
                    preap_accel_profile=self._is_preap, cruise_speed_profile=road_speed_profile,
                    lead_constraints=lead_constraints)
    if road_speed_profile is not None:
      # Local target informs capture/diagnostics, while the MPC receives the
      # full trajectory and can release after the curve's physical exit.
      v_cruise = min(v_cruise, road_speed_profile[0])

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Interpolate 0.05 seconds and save as starting point for next iteration
    a_prev = self.a_desired
    self.a_desired = float(np.interp(self.dt, CONTROL_N_T_IDX, self.a_desired_trajectory))
    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.a_desired + a_prev) / 2.0

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc, output_should_stop_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                                                        action_t=action_t, vEgoStopping=self.CP.vEgoStopping)

    if not self._is_preap:
      # Phantom braking buffer
      if output_a_target_mpc < self.output_a_target - 0.5:
        self.phantom_brake_counter += 1
        if self.phantom_brake_counter < 5:
          output_a_target_mpc = max(output_a_target_mpc, self.output_a_target - 0.5)
      else:
        self.phantom_brake_counter = 0

    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    output_should_stop_e2e = sm['modelV2'].action.shouldStop
    normal_stop_active = self.normal_model_stop.update(
      sm['modelV2'], v_ego, enabled=self._is_preap
      and not sm['selfdriveState'].experimentalMode and getattr(self, '_cached_normal_model_stop', normal_model_stop_enabled()),
      valid=sm.all_checks(service_list=['modelV2', 'carState']),
      reset=reset_state or sm['carState'].gasPressed)

    # Normal retains its existing support floor. Experimental requests are
    # selected directly from the bounded model and MPC actions.
    # Weak model coasting may receive bounded support; braking predictions
    # and either lead's constraints retain authority.
    # Normal cruise uses a floor, not another additive acceleration loop.
    if self._is_preap:
      lead_two = getattr(sm['radarState'], 'leadTwo', None)
      forecast = assess_model_forecast(sm['modelV2'], v_ego)
      model_intent = assess_model_intent(sm['modelV2'], v_ego, output_a_target_e2e, forecast)
      model_weight = model_intent.support_weight
      support = self.cruise_refinement.speed_support(
        v_cruise, v_ego, sm['carState'].aEgo,
        self.nap_adaptive_accel and not sm['selfdriveState'].experimentalMode
        and not reset_state and not sm['carState'].gasPressed
        and effective_allow_throttle and not force_slow_decel and v_ego >= 5.0
        and not planning_has_lead and not curve_binding
        and not output_should_stop_mpc and not output_should_stop_e2e and not normal_stop_active and not map_should_stop
        and output_a_target_mpc >= 0.0 and model_weight > 0.0)
      if not sm['selfdriveState'].experimentalMode and support > 0.0:
        output_a_target_mpc = max(output_a_target_mpc, support)

    if sm['selfdriveState'].experimentalMode:
      self.output_should_stop = output_should_stop_e2e or output_should_stop_mpc

      if scarab:
        valid_action = sm.all_checks(service_list=['modelV2', 'carState', 'radarState', 'selfdriveState']) and math.isfinite(output_a_target_e2e)
        self.propulsion_allowed = bool(valid_action and effective_allow_throttle and not force_slow_decel
                                       and not self.output_should_stop and not map_should_stop)
        output_a_target = self._scarab_target(output_a_target_e2e, output_a_target_mpc, valid_action,
                                              self.propulsion_allowed, self.output_should_stop, force_slow_decel)
        model_v2 = sm['modelV2']
        cs_exp = sm['carState']
        pos_x, pos_t = model_v2.position.x, model_v2.position.t
        vel_x, vel_t = model_v2.velocity.x, model_v2.velocity.t
        yaw_z = model_v2.orientationRate.z
        proj_vals = [abs(float(y)) * float(vv) for y, vv, tt in zip(yaw_z, vel_x, vel_t) if tt <= 3.0]
        proj_lat = float('nan') if any(not math.isfinite(x) for x in proj_vals) else max(proj_vals, default=0.0)
        blocking_lead, vision_prob = lead_blocks_autospeed(
          bool(planning_has_lead),
          sm['radarState'].leadOne,
          sm['radarState'].leadTwo,
          model_v2.leadsV3,
          float(v_ego),
          has_continuity_constraint=(lead_constraints is not None),
        )
        exp_boost = self.exp_autospeed.update(
          model_accel=float(output_a_target_e2e),
          mpc_accel=float(output_a_target_mpc),
          v_ego=float(v_ego),
          v_cruise=float(v_cruise),
          personality=int(getattr(personality, 'raw', personality)),
          forecast_valid=forecast.valid,
          full_horizon=forecast.full_horizon,
          planned_stop=forecast.planned_stop,
          near_braking=forecast.near_braking,
          endx=float(pos_x[-1]) if len(pos_x) else float('nan'),
          pt=float(pos_t[-1]) if len(pos_t) else float('nan'),
          v_traj=tuple(float(x) for x in vel_x),
          has_lead=bool(blocking_lead),
          vision_lead_prob=vision_prob,
          should_stop=bool(self.output_should_stop or map_should_stop or force_slow_decel),
          hard_brake_predicted=bool(getattr(model_v2.meta, 'hardBrakePredicted', False)),
          signal_active=bool(cs_exp.leftBlinker or cs_exp.rightBlinker),
          gas_pressed=bool(cs_exp.gasPressed),
          brake_pressed=bool(cs_brake),
          inputs_fresh=bool(valid_action and self.propulsion_allowed and not reset_state),
          lat_accel_now=float(sm['controlsState'].curvature) * float(v_ego) * float(v_ego),
          peak_proj_lat_accel=proj_lat,
        )
        _se_sup = bool(self._speed_engine_out is not None and self._speed_engine_out.suppress_autospeed)
        if EXP_AUTOSPEED_APPLY and exp_boost.boost_applied > 0.0 and not _se_sup:
          output_a_target = min(output_a_target_mpc, exp_boost.accel_out)
        if self._frame % 20 == 0 and (exp_boost.boost_applied > 0.0 or exp_boost.reason == 'OP1_BOOST'):
          cloudlog.info('NAP_EXP_AUTOSPEED apply=%d reason=%s boost=%.3f scale=%.2f offset=%.3f model=%.3f mpc=%.3f',
                        EXP_AUTOSPEED_APPLY, exp_boost.reason, exp_boost.boost_applied,
                        exp_boost.scale, exp_boost.offset, output_a_target_e2e, output_a_target_mpc)
        if valid_action and output_a_target < output_a_target_mpc:
          self.mpc.source = LongitudinalPlanSource.e2e
      else:
        output_a_target = min(
          output_a_target_e2e,
          output_a_target_mpc,
        )

        if output_a_target < output_a_target_mpc:
          self.mpc.source = LongitudinalPlanSource.e2e

    else:
      output_a_target = output_a_target_mpc
      self.output_should_stop = output_should_stop_mpc
      if normal_stop_active:
        # Share Experimental's restrictive model/MPC selection only while
        # a model stop is acquired; Normal cruise remains MPC-owned.
        output_a_target = min(output_a_target_mpc, output_a_target_e2e, 0.0)
        self.output_should_stop = output_should_stop_mpc or output_should_stop_e2e
        if output_a_target < output_a_target_mpc:
          self.mpc.source = LongitudinalPlanSource.e2e

      if self._is_preap:
        self.exp_model_brake_frames = 0
        self.exp_long_state = "OFF"

    # Keep every existing selected MPC/stop request. Only reject additional
    # regen inferred from gas-pedal probability when the complete, valid
    # model explicitly requests drive with no predicted near-term speed loss.
    contradictory_coast = self._is_preap and model_requests_drive(
      output_a_target_e2e, forecast,
      valid=sm.all_checks(service_list=['modelV2', 'carState', 'radarState']),
      blocked=reset_state or force_slow_decel or planning_has_lead
              or normal_stop_active or map_should_stop
              or output_should_stop_mpc or output_should_stop_e2e
              or sm['carState'].gasPressed or sm['carState'].brakePressed
              or getattr(sm['carState'], 'brake', 0.0) > 0.0)
    if (self._is_preap and self.nap_adaptive_accel
        and not reset_state and not sm['carState'].gasPressed
        and not getattr(sm['carState'], 'brakePressed', False)
        and not sm['selfdriveState'].experimentalMode and not effective_allow_throttle
        and not contradictory_coast):
      # The extra coast preference remains unchanged for genuine braking,
      # hazards, uncertain forecasts and explicit model coast requests.
      coast_cap = np.interp(v_ego, [MIN_ALLOW_THROTTLE_SPEED, MIN_ALLOW_THROTTLE_SPEED * 2],
                            [accel_clip[1], max(experimental_coast_accel, accel_clip[0])])
      output_a_target = min(output_a_target, coast_cap)

    # Release removes only map authority; model/MPC stop requests remain intact.
    self.output_should_stop = self.output_should_stop or map_should_stop
    if map_should_stop and not sm['carState'].gasPressed:
      output_a_target = min(output_a_target, -0.5 if v_ego > 1.0 else -1.0)

    # Lead closing rate anticipatory regen assist (Feature 2; Normal mode only, Scarab owns lead closing)
    if self._is_preap and not scarab and getattr(self, 'lead_closing_assist', None) is not None:
      if not sm['carState'].gasPressed and not reset_state:
        now_s = sm.logMonoTime['radarState'] / 1e9 if sm.seen.get('radarState') else time.monotonic()
        closing_cap = self.lead_closing_assist.update(
          v_ego, sm['radarState'].leadOne, sm['radarState'].leadTwo, now_s,
          enabled=self.lead_closing_assist_enabled
        )
        if closing_cap is not None:
          output_a_target = min(output_a_target, closing_cap)

    if scarab:
      # Common lead and stop braking above still apply. Do not run NAP recovery,
      # grade feedforward, or turn propulsion after selecting the model action.
      self.moving_engagement.requested = bool(sm['carState'].pedalLongActive)
      self.moving_engagement.pending = False
      self.handoff_request = float(output_a_target)
      cs, model = sm['carState'], sm['modelV2']
      capture = (valid_action and self.propulsion_allowed and not reset_state
                 and not planning_has_lead and not self.output_should_stop
                 and not cs.gasPressed and not cs_brake
                 and not cs.leftBlinker and not cs.rightBlinker
                 and v_ego >= 5.0 and abs(v_cruise - v_ego) <= 1.0
                 and abs(model.action.desiredCurvature) <= 0.005
                 and abs(sm['controlsState'].curvature) <= 0.005
                 and forecast.valid and not forecast.planned_stop
                 and not model_intent.braking_required)
      # Restrict only rising positive propulsion near steady cruise. Every
      # decrease/braking request and all lead/stop decisions bypass this cap.
      # Scarab 1.0 pass-through experiment: do not choke rising acceleration near steady cruise.
      output_a_target = scarab_capture_rise(output_a_target, self.output_a_target, self.dt, False)
      self.handoff_reason = 'SCARAB_CAPTURE' if output_a_target < self.handoff_request else 'SCARAB_RESTRICTIVE'
      self.exp_long_state = 'SCARAB'
      if scarab_turn_accel_upper is not None:
        accel_clip[1] = min(accel_clip[1], scarab_turn_accel_upper)
        accel_clip[0] = min(accel_clip[0], accel_clip[1])
      eff_upper = min(accel_clip[1], accel_max)
      if scarab_turn_cap is not None:
        eff_upper = min(eff_upper, scarab_turn_cap)
      self.output_a_target = np.clip(output_a_target, min(accel_clip[0], eff_upper), eff_upper)
      # Do not feed highway scarab_turn_cap back into prev_accel_clip[1] (avoids
      # re-applying the +0.50 m/s^3 ratchet on the next frame).
      self.prev_accel_clip = list(accel_clip)
      if self._frame % 20 == 0:
        cloudlog.info('NAP Scarab long model=%.3f mpc=%.3f selected=%.3f output=%.3f capture=%d throttle=%d lead=%d stop=%d turn_cap=%s owner=%s turn_a=%s driver_vc=%.2f eff_vc=%.2f map_cap=%s limit_cap=%s',
                      output_a_target_e2e, output_a_target_mpc, self.handoff_request,
                      self.output_a_target, capture, self.propulsion_allowed, planning_has_lead, self.output_should_stop,
                      self.scarab_city_turn_long.speed_cap, self._turn_cap_owner, scarab_turn_accel_upper,
                      driver_cruise_speed, v_cruise, map_cap, scarab_limit_cap)
      return

    # CornerAssist is the sole gate for NAP turn-related longitudinal
    # behavior. Do not apply the old blinker-only -2.5 m/s^2 override: it
    # ignored path geometry and remained active when Corner Assist was off.
    corner_braking = False
    corner_accel_limit = None
    if self._is_preap:
      before_corner = output_a_target
      output_a_target = self.corner_assist.apply(output_a_target, sm, self.CP, reset_state, accel_coast, driver_cruise_speed,
                                                       turn_decision, True)

      corner_braking = output_a_target < min(0., before_corner)
      if output_a_target < before_corner:
        corner_accel_limit = float(output_a_target)

    # Unified turn intent is shared, but longitudinal ownership is independent.
    # This only supplements weak coasting during a measured, acquired turn.
    # Never bypass model braking, MPC/lead/stop constraints, pedals or stale data.
    turn_positive_upper = None
    if self._is_preap:
      cs, cc, model = sm['carState'], sm['carControl'], sm['modelV2']
      now = time.monotonic()
      intent_valid = city_turn_intent(cs, turn_decision, model, now)
      measured_turn = (isinstance(turn_decision, dict)
                       and turn_decision.get('city_turn_stage') == 'TURNING')
      target = min(v_cruise, city_turn_cap) if city_turn_cap is not None else None
      actual = (abs(math.tan(math.radians(cs.steeringAngleDeg-sm['liveParameters'].angleOffsetDeg)
                    /self.CP.steerRatio)/self.CP.wheelbase)
                if self.CP.steerRatio > 0 and self.CP.wheelbase > 0 else float('nan'))
      direction = ((turn_decision or {}).get('navigation_turn') or {}).get('request',{}).get('direction') if isinstance(((turn_decision or {}).get('navigation_turn') or {}).get('request'),dict) else (turn_decision or {}).get('manual_turn_direction')
      model_wrong_way = (((-1 if direction == 1 else 1)*model.action.desiredCurvature < -.001) if direction in (1, 2) else False)
      inputs_fresh = (sm.all_checks(service_list=['carState','carControl','modelV2','radarState','liveParameters'])
                      and all(0 <= now-sm.logMonoTime[k]/1e9 <= .35
                              for k in ('carState','carControl','modelV2','radarState','liveParameters')))
      angle_offset = sm['liveParameters'].angleOffsetDeg if sm.seen.get('liveParameters', False) else 0.0
      steer_angle_deg = cs.steeringAngleDeg - angle_offset
      launch_turn = bool(self.nap_turn_propulsion_assist and v_ego < 3.0
                         and (measured_turn or abs(steer_angle_deg) >= 20.0
                              or (intent_valid and (abs(cs.steeringAngleDeg) >= 12.0 or abs(model.action.desiredCurvature) >= 0.008))))
      turn_in_progress = bool(self.nap_turn_propulsion_assist and v_ego < 8.0
                              and (abs(steer_angle_deg) >= 20.0 or actual >= 0.005))
      turn_active = measured_turn or launch_turn or turn_in_progress
      use_coordination = False
      selected_propulsion = self.coordinated_turn_propulsion if use_coordination else self.turn_propulsion
      if use_coordination != getattr(self, '_previous_coordination', False):
        self.turn_propulsion.reset('MODE_CHANGED')
        self.coordinated_turn_propulsion.reset('MODE_CHANGED')
      self._previous_coordination = use_coordination
      shared_plan = (turn_decision or {}).get('city_turn_plan')
      extra = {'shared_plan':shared_plan,'model':model} if use_coordination else {}
      from openpilot.selfdrive.controls.lib.turn_coordination import preparation_cap
      approach_ready = (isinstance(shared_plan,dict)
                        and preparation_cap(shared_plan,v_ego) is not None)
      coordinated_ready = (isinstance(shared_plan,dict) and shared_plan.get('coordination_version') == 1
                           and intent_valid and (approach_ready or city_turn_cap is not None
                           and self.corner_assist.turn_plan.owner == 'PLANNER'))
      turn_blocked = bool(planning_has_lead or self.output_should_stop or output_should_stop_mpc
                          or output_should_stop_e2e or normal_stop_active or force_slow_decel
                          or model.action.shouldStop or corner_braking or model_wrong_way
                          or not forecast.valid or forecast.planned_stop or model_intent.braking_required
                          or cs.gasPressed or cs.brakePressed or getattr(cs,'brake',0.) > 0.)
      prop_target = float(target) if target is not None else float('nan')
      request = selected_propulsion.update(float(output_a_target), speed=float(v_ego),
        target=prop_target, actual_curvature=float(actual),
        mpc_accel=float(output_a_target_mpc), model_accel=float(output_a_target_e2e),
        upper_accel=float(accel_clip[1]), now=now,
        ready=bool(inputs_fresh and self.corner_assist.config['corner_assist']
                   and (coordinated_ready if use_coordination else turn_active) and cc.longActive and not reset_state
                   and (coordinated_ready if use_coordination else (intent_valid or launch_turn or turn_in_progress))),
        blocked=turn_blocked,
        profile_owned=isinstance((turn_decision or {}).get('city_turn_plan'),dict),
        turn_assist_enabled=self.nap_turn_propulsion_assist,
        steer_angle_deg=steer_angle_deg, **extra)
      if (use_coordination and self.nap_turn_propulsion_assist and not selected_propulsion.diagnostic.get('preparing')
          and selected_propulsion.diagnostic.get('reason') in ('NO_SHARED_SPEED_AUTHORITY', 'BRAKING_OR_NO_MPC_PERMISSION')
          and inputs_fresh and self.corner_assist.config['corner_assist'] and turn_active and cc.longActive and not reset_state
          and (intent_valid or launch_turn or turn_in_progress) and not turn_blocked):
        selected_propulsion = self.turn_propulsion
        request = selected_propulsion.update(float(output_a_target), speed=float(v_ego),
          target=prop_target, actual_curvature=float(actual),
          mpc_accel=float(output_a_target_mpc), model_accel=float(output_a_target_e2e),
          upper_accel=float(accel_clip[1]), now=now,
          ready=True, blocked=False,
          profile_owned=isinstance((turn_decision or {}).get('city_turn_plan'),dict),
          turn_assist_enabled=self.nap_turn_propulsion_assist,
          steer_angle_deg=steer_angle_deg)
      output_a_target = request
      if use_coordination and selected_propulsion.diagnostic.get('preparing'):
        # Carry preparation through the same grade/handoff bounds as geometry
        # braking; later recovery helpers cannot counteract this small ceiling.
        corner_braking = corner_braking or request < 0.
        corner_accel_limit = min(corner_accel_limit,request) if corner_accel_limit is not None else request
      turn_positive_upper = selected_propulsion.upper
      if selected_propulsion.diagnostic.get('supporting'):
        effective_allow_throttle = True
        self.propulsion_allowed = True
      selected_propulsion.diagnostic['gates'] = {
        'inputs_fresh': bool(inputs_fresh), 'long_active': bool(cc.longActive),
        'city_turns_enabled': bool(self.corner_assist.config['corner_assist']),
        'intent_valid': bool(intent_valid), 'measured_turn': bool(measured_turn),
        'lead_present': bool(planning_has_lead), 'stop_requested': bool(self.output_should_stop),
        'model_braking': bool(model_intent.braking_required), 'force_decel': bool(force_slow_decel),
        'driver_pedal': bool(cs.gasPressed or cs.brakePressed or getattr(cs,'brake',0.) > 0.),
        'model_wrong_way': bool(model_wrong_way)}
      shared_plan=(turn_decision or {}).get('city_turn_plan')
      shared_plan=shared_plan if isinstance(shared_plan,dict) else {}
      selected_propulsion.diagnostic['turn_plan'] = {
        'id': shared_plan.get('id'), 'phase': shared_plan.get('phase'),
        'geometry_status': shared_plan.get('geometry_status'),
        'speed_target_mps': target, 'owner': self.corner_assist.turn_plan.owner,
        'model_should_stop': bool(model.action.shouldStop),
        'mpc_should_stop': bool(output_should_stop_mpc),
        'e2e_should_stop': bool(output_should_stop_e2e),
        'normal_stop_active': bool(normal_stop_active),
        'forecast_stop': bool(forecast.planned_stop)}
      if use_coordination:
        envelope = getattr(self.corner_assist, 'speed_envelope', None)
        selected_propulsion.diagnostic['speed_envelope'] = dict(envelope.diagnostic) if envelope is not None else {}
      key = (shared_plan.get('id'), shared_plan.get('phase'),
             selected_propulsion.diagnostic['reason'], selected_propulsion.diagnostic['supporting'],
             tuple(selected_propulsion.diagnostic['gates'].items()),
             tuple((selected_propulsion.diagnostic.get('speed_envelope') or {}).get(k)
                   for k in ('reason','active','steering_owner')))
      if self._frame % 20 == 0 or key != getattr(self, '_turn_long_log_key', None):
        cloudlog.info('NAP_TURN_LONG %s', json.dumps(selected_propulsion.diagnostic, allow_nan=False))
        self._turn_long_log_key = key

    # Hill support is one bounded REQUEST before the common final handoff.
    # It cannot bypass the smoothing used by leads, curves and cruise.
    grade_base_accel = float(output_a_target)
    grade_enabled = self._is_preap and self.nap_predictive_grade
    grade_forecast = None
    if grade_enabled:
      grade_forecast = assess_grade_forecast(sm['modelV2'], v_ego)
      grade_intent = model_intent if (grade_forecast.forecast == forecast) else assess_model_intent(sm['modelV2'], v_ego, output_a_target_e2e, grade_forecast.forecast)
      radar = sm['radarState']
      grade_upper_accel = float(accel_clip[1])
      for limit in (corner_accel_limit,):
        if limit is not None:
          grade_upper_accel = min(grade_upper_accel, float(limit))
      if curve_binding or lead_constraints is not None:
        # Optional feedforward cannot overrule a constrained MPC trajectory.
        grade_upper_accel = min(grade_upper_accel, output_a_target_mpc)
      output_a_target += self.nap_v9e_grade.update(
        model=sm['modelV2'],
        enabled=True,
        engaged=(bool(getattr(sm['selfdriveState'], 'enabled', False)) and not reset_state
                 and bool(getattr(sm['carControl'], 'longActive', False))),
        v_ego=v_ego,
        a_ego=sm['carState'].aEgo,
        effective_speed=v_cruise,
        driver_speed=driver_cruise_speed,
        base_accel=output_a_target,
        mpc_accel=output_a_target_mpc,
        model_accel=output_a_target_e2e,
        brake_reason=('STOP' if self.output_should_stop or normal_stop_active else
                      'FORCE_DECEL' if force_slow_decel else
                      'CORNER_BRAKING' if corner_braking else
                      'LEAD_BRAKING' if planning_has_lead and output_a_target<0. else
                      'SPEED_CEILING' if curve_binding and output_a_target<0. else 'ORDINARY'),
        model_stop=bool(self.output_should_stop or forecast.planned_stop or grade_forecast.forecast.planned_stop),
        mpc_stop=bool(output_should_stop_mpc),
        corner_braking=bool(corner_braking),
        force_decel=bool(sm['controlsState'].forceDecel),
        gas_pressed=bool(sm['carState'].gasPressed),
        brake_pressed=bool(cs_brake),
        leads=(radar.leadOne, radar.leadTwo),
        inputs_valid=sm.all_checks(service_list=['carState', 'modelV2', 'radarState']),
        forecast_valid=grade_forecast.forecast.valid,
        model_braking_required=grade_intent.braking_required,
        max_accel=grade_upper_accel,
      )
    else:
      self.nap_v9e_grade.reset()
    grade_requested_add = float(output_a_target) - grade_base_accel

    for idx in range(2):
      accel_clip[idx] = np.clip(accel_clip[idx], self.prev_accel_clip[idx] - 0.05, self.prev_accel_clip[idx] + 0.05)
    if self._is_preap:
      previous = (0.0 if reset_state or sm["carState"].gasPressed else
                  self.output_a_target)
      # Physical/profile envelopes remain hard bounds. Request selection and
      # CornerAssist are complete before this single source-independent handoff.
      accel_clip[1] = min(accel_clip[1], accel_max)
      self.handoff_request = float(output_a_target)
      self.handoff_reason = 'OFF'
      has_lead = planning_has_lead
      handoff_active = (self.nap_adaptive_accel and not reset_state
                        and not sm['carState'].gasPressed
                        and not cs_brake)
      # Observe the requested pedal mode even while the driver's foot keeps
      # longActive false. A later gas override does not create a new stalk edge.
      self.moving_engagement.update(
        requested=bool(sm['carState'].pedalLongActive), active=False,
        request=0., speed=0., cruise=0., accel=0., lower=0., upper=0.,
        personality=personality, priority='OFF', capture=False)
      if handoff_active:
        valid = sm.all_checks(service_list=['carState', 'modelV2', 'radarState'])
        if sm['selfdriveState'].experimentalMode:
          self.handoff_reason = braking_priority(
            sm['modelV2'], v_ego, output_a_target, output_a_target_mpc,
            has_lead, self.output_should_stop, force_slow_decel,
            v_cruise, driver_cruise_speed, self.corner_assist.target_speed,
            valid=valid, forecast=forecast)
        elif self.output_should_stop or normal_stop_active:
          self.handoff_reason = 'STOP'
        elif force_slow_decel:
          self.handoff_reason = 'FORCE_DECEL'
        elif not valid:
          self.handoff_reason = 'INVALID_INPUT'
        elif has_lead and output_a_target < 0.:
          self.handoff_reason = 'LEAD_BRAKING'
        elif output_a_target_mpc <= -1.:
          self.handoff_reason = 'STRONG_BRAKING'
        elif output_a_target_mpc < 0. and (v_ego > driver_cruise_speed + .5 or (v_cruise < driver_cruise_speed - .3 and v_ego >= v_cruise - .3)):
          self.handoff_reason = 'SPEED_CEILING'
        else:
          self.handoff_reason = 'ORDINARY'
        if has_lead and self.handoff_reason == 'ORDINARY':
          self.handoff_reason = 'LEAD_CONSTRAINT'
        if corner_braking:
          self.handoff_reason = 'CORNER_BRAKING'
        if curve_binding and output_a_target < 0.:
          self.handoff_reason = 'SPEED_CEILING'
        moving_entry = self.moving_engagement.update(
          requested=bool(sm['carState'].pedalLongActive),
          active=bool(sm['carControl'].longActive),
          request=output_a_target, speed=v_ego, cruise=v_cruise,
          accel=sm['carState'].aEgo, lower=accel_clip[0], upper=accel_clip[1],
          personality=personality, priority=self.handoff_reason,
          capture=effective_allow_throttle and not has_lead and not self.output_should_stop
                  and not normal_stop_active and not force_slow_decel and not corner_braking)
        if self.nap_moving_engagement and moving_entry is not None:
          previous = moving_entry
        handoff_priority = self.handoff_reason
        if (has_lead and self.handoff_reason in ('LEAD_BRAKING', 'STRONG_BRAKING')
            and output_a_target_mpc > -2.2 and not self.output_should_stop and not normal_stop_active):
          lead1 = sm['radarState'].leadOne
          lead2 = getattr(sm['radarState'], 'leadTwo', None)
          urgent_lead = False
          for _ld in (lead1, lead2):
            if _ld is not None and getattr(_ld, 'status', False):
              _d = float(getattr(_ld, 'dRel', 0.0))
              _vr = float(getattr(_ld, 'vRel', 0.0))
              _ttc = _d / max(0.1, -_vr) if _vr < -0.1 else 99.0
              if _d <= 20.0 or _ttc <= 3.2:
                urgent_lead = True
                break
          if not urgent_lead:
            handoff_priority = 'LEAD_SOFT'
        elif (self.handoff_reason == 'SPEED_CEILING' and curve_binding
              and output_a_target_mpc > -0.9 and not self.output_should_stop
              and (curve_cap is None or curve_cap >= driver_cruise_speed - 0.3)
              and v_ego <= v_cruise + 0.8):
          handoff_priority = 'CURVE_SOFT'
        output_a_target = self.cruise_smoother.update(
          output_a_target, previous, self.dt, personality, v_ego, v_cruise,
          sm['carState'].aEgo, accel_clip[0], accel_clip[1], self.handoff_reason,
          capture=effective_allow_throttle and not has_lead and not self.output_should_stop
          and not normal_stop_active and not force_slow_decel and not corner_braking,
          grade_support=max(0., grade_requested_add),
          handoff_priority=handoff_priority)
        self.propulsion_allowed = self.propulsion_allowed or output_a_target > 0.
      else:
        self.cruise_smoother.reset()
        output_a_target = limit_positive_accel(output_a_target, previous, v_ego, personality, self.dt)
      if experimental_preap and self.handoff_request < output_a_target_mpc - .01:
        self.mpc.source = LongitudinalPlanSource.e2e
    # Apply the same comfort/target ceiling after grade and final handoff.
    # Negative braking requests always remain below a positive ceiling.
    if turn_positive_upper is not None:
      output_a_target = min(output_a_target, turn_positive_upper)
    # A fresh braking-only turn constraint also survives grade support and
    # common handoff. It never restores steering or positive turn propulsion.
    if self._is_preap and self.corner_assist.speed_braking_limit is not None:
      output_a_target = min(output_a_target, self.corner_assist.speed_braking_limit)
    if scarab_turn_accel_upper is not None:
      accel_clip[1] = min(accel_clip[1], scarab_turn_accel_upper)
      accel_clip[0] = min(accel_clip[0], accel_clip[1])
    self.output_a_target = np.clip(output_a_target, accel_clip[0], accel_clip[1])
    if self._is_preap:
      (self.coordinated_turn_propulsion if getattr(self, "_previous_coordination", False) else self.turn_propulsion).publish(time.monotonic(), self.output_a_target,
        sm['modelV2'].frameId, self.corner_assist.config['corner_assist'], sm['carControl'].longActive)
    # The final command includes all sources and owns the next handoff.
    # Diagnostic contribution is bounded by what survived the common shaping.
    self.nap_grade_applied_last = min(grade_requested_add,
      max(0.,self.output_a_target-grade_base_accel))
    if self.nap_grade_applied_last > 0.:
      self.propulsion_allowed = True
    self.prev_accel_clip = accel_clip
    if self._is_preap and not reset_state and self._frame % 20 == 0:
      cloudlog.info('NAP long speed=%.2f driver=%.2f effective=%.2f map=%s curve=%.2f model=%.3f mpc=%.3f support=%.3f output=%.3f source=%s state=%s frames=%d throttle=%.3f raw_allow=%d prop=%d cap=%.3f turncap=%.3f model_stop=%d mpc_stop=%d final_stop=%d long_off=%d corner=%s request=%.3f handoff=%s long_active=%d gas=%d brake=%d signal=%d steer=%.2f corner_target=%s weight=%.2f aego=%.3f experimental=%d personality=%d forecast_stop=%d preview=%s recovery=%d recovery_reason=%s map_reason=%s map_status=%s map_source=%s turn_phase=%s turn_owner=%s turn_ceiling=%s model_intent=%s road_curve=%s road_curve_cap=%s lead_guard=%s lead_continuity=%s lead_residual=%.2f map_rejected=%s map_retained=%s map_preview=%s maneuver_kind=%s maneuver_phase=%s unified=12',
                    v_ego, driver_cruise_speed, v_cruise, curve_cap, curve_target,
                    sm['modelV2'].action.desiredAcceleration, output_a_target_mpc,
                    support * model_weight, self.output_a_target, self.mpc.source,
                    self.exp_long_state, self.exp_model_brake_frames, throttle_prob,
                    self.allow_throttle, self.propulsion_allowed,
                    accel_clip[1], self.prev_turn_accel_max,
                    output_should_stop_e2e, output_should_stop_mpc, self.output_should_stop,
                    reset_state, self.corner_assist.reason, self.handoff_request, self.handoff_reason,
                    bool(getattr(sm['carControl'], 'longActive', False)), sm['carState'].gasPressed,
                    bool(getattr(sm['carState'], 'brakePressed', False)),
                    int(bool(getattr(sm['carState'], 'leftBlinker', False)))
                    + 2 * int(bool(getattr(sm['carState'], 'rightBlinker', False))),
                    sm['carState'].steeringAngleDeg, self.corner_assist.target_speed,
                    model_weight, sm['carState'].aEgo, sm['selfdriveState'].experimentalMode,
                    int(getattr(personality, 'raw', personality)), forecast.planned_stop, curve_recovery_limit, self.normal_propulsion_recovery, self.normal_propulsion.reason,
                    map_diagnostic.get("reason"), map_diagnostic.get("snapshot_status"), map_diagnostic.get("source"), self.corner_assist.turn_plan.phase, self.corner_assist.turn_plan.owner, city_turn_cap, model_intent.reason, model_curve.reason, model_curve.current, self.lead_recovery_guard.reason, lead_constraints is not None, self.lead_recovery_guard.max_residual, map_diagnostic.get("map_rejected"), map_diagnostic.get("map_retained"), map_diagnostic.get("map_preview"), self.maneuver_context.get("kind"), self.maneuver_context.get("phase"))

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks(service_list=['carState', 'controlsState', 'selfdriveState', 'radarState', 'modelV2'])

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = (sm['radarState'].leadOne.status
                                or bool(getattr(getattr(sm['radarState'], 'leadTwo', None), 'status', False)))
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True
    longitudinalPlan.allowThrottle = bool(self.propulsion_allowed)

    pm.send('longitudinalPlan', plan_send)
