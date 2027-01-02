"""Single physical-stalk city-turn lifecycle and bounded steering consumer.

Offline review candidate. A model path is not a verified intersection/clearance
map. Preserve intersection corroboration, driver authority, and existing
actuator limits. No CAN, engagement or longitudinal commands here.
"""
import math

from openpilot.selfdrive.controls.lib.turn_context import (
  manual_turn_intent, navigation_turn_intent, navigation_signal_matches,
)
from openpilot.selfdrive.controls.lib.city_turn_plan import paired_turn_plan

MPH = .44704
MAX_ENTRY_SPEED = 25 * MPH
MAX_CONTINUE_SPEED = 35 * MPH

def finite(x):
  return type(x) in (int, float) and math.isfinite(x)

class UnifiedCityTurnIntent:
  """The only maneuver owner for a classified physical full-stalk request.

  state is canonical; phase is a compatibility projection for existing
  DesireHelper, modeld and longitudinal publication. No secondary monitor
  owns an entry/exit timer. Steering consumers cannot advance this state.
  """
  ROLLING_INTENT_START_SPEED = MAX_ENTRY_SPEED
  LOW_INTENT_START_SPEED = 5 * MPH
  LOW_INTENT_MAX_DISTANCE = 100.
  ROLLING_PREVIEW_SECONDS = 2.
  ROLLING_PREVIEW_DISTANCE_M = 25.
  MAX_SECONDS = 8.
  # Use the existing CityTurnIntent sustained-geometry dwell for admission,
  # replacing the conflicting shorter monitor dwell with one qualification.
  ENTRY_DWELL = .20
  ENTRY_FRAMES = 5
  PATH_DWELL = .20
  PATH_FRAMES = 5
  LOST_PATH_GRACE = .45
  QUEUE_TURN_HEADING = math.radians(10.)
  EXIT_MIN_HEADING = math.radians(12.)
  spatial_preview_enabled = False
  intersection_entry_gating = True  # never disabled by the live owner

  def __init__(self):
    self.sequence = 0
    self.reset()

  def reset(self):
    self.state = 'IDLE'
    self.reason = 'NO_SIGNAL'
    self.direction = 0
    self.maneuver_id = None
    self.blocked = False
    self.frame = self.last_frame_time = self.motion_time = None
    self.started = self.turn_started = None
    self.stop_armed = self.queue_waiting = False
    self.heading = self.intent_distance = self.search_distance = 0.
    self.search_elapsed = self.active_elapsed = self.waiting_elapsed = 0.
    self.physical_turn_started = self.intent_path_acquired = self.turn_locked = False
    self.model_owned = self.cue_allowed = self.seed_allowed = False
    self.entry_since = self.entry_verified_at = self.last_corroborated = None
    self.entry_frames = self.path_frames = 0
    self.path_since = self.last_evidence = None
    self.exit_since = self.exit_mode = None
    self.peak_actual_curvature = 0.
    self.intent_origin = 'none'
    self.rolling_preview_entry_speed = None
    self.last_gates = {}
    self.authorization_trace = {}
    self.last_event = None
    self.peak_blinker_speed = self.last_slowing = self.last_slowing_speed = None
    self.approach_samples = []
    self.high_speed_approach = False

  @property
  def phase(self):
    return {'IDLE':'IDLE', 'WAIT':'WAIT', 'APPROACH':'CANDIDATE' if self.high_speed_approach else 'ARMED',
            'WAITING':'ARMED', 'ENTRY':'TURN', 'TURN':'TURN', 'EXIT':'EXIT',
            'COMPLETE':'COMPLETE', 'ABORT':'CANCELLED'}[self.state]

  def _event(self, reason):
    return dict(reason=reason, from_phase=self.phase, from_state=self.state,
                direction=self.direction, distance_m=self.intent_distance,
                measured_heading_deg=math.degrees(self.heading), gates=dict(self.last_gates),
                model_input_frame=self.frame, producer_mono=self.last_frame_time)

  def suspend(self, reason='FRESH_EVIDENCE_REQUIRED'):
    # Preserve previously revoked requests, not old evidence or authority.
    blocked = self.blocked or self.physical_turn_started
    event = self._event(reason)
    self.reset()
    self.blocked = blocked
    self.state = 'ABORT' if blocked else 'WAIT'
    self.reason, self.last_event = reason, event

  def cancel(self, reason='AUTHORIZATION_LOST'):
    event = self._event(reason)
    blocked = self.blocked or self.started is not None or self.stop_armed or reason == 'DRIVER_OVERRIDE'
    self.reset()
    self.blocked = blocked
    self.state = 'ABORT' if blocked else 'WAIT'
    self.reason, self.last_event = reason, event

  def complete(self, reason):
    # Retain identity for the existing speed-ceiling release projection;
    # completion never grants positive lateral authority.
    self.last_event = self._event(reason)
    self.state, self.reason, self.blocked = 'COMPLETE', reason, True
    self.cue_allowed = self.seed_allowed = self.queue_waiting = self.stop_armed = False
    self.started = None

  def _corroborated(self, model, speed, credible, entry_ok, heading_deg, raw, slowing):
    # Same initial evidence categories as IntersectionEntryMonitor. A signal,
    # slowdown, or map alone remains insufficient; wrong-way raw curvature
    # cannot start a request. Lane probability is a proxy, not a limit line.
    if raw < -.002 or speed > MAX_ENTRY_SPEED:
      return False
    if credible and entry_ok and heading_deg >= 1.5:
      return True
    try:
      probs = list(model.laneLineProbs)
      lanes_open = len(probs) >= 3 and all(finite(p) for p in probs[1:3]) and max(probs[1:3]) < .25
    except (AttributeError, TypeError, ValueError):
      lanes_open = False
    return ((lanes_open and speed <= 5*MPH and heading_deg >= -1.)
            or (lanes_open and slowing and speed <= 12*MPH and heading_deg >= 1.5)
            or (slowing and speed <= 18*MPH and heading_deg >= 6.))

  def _slowing(self, speed, now):
    self.approach_samples.append((now, speed))
    self.approach_samples = [(t,v) for t,v in self.approach_samples if 0<=now-t<=2.][-50:]
    older = [v for t,v in self.approach_samples if now-t>=.5]
    recent = [v for t,v in self.approach_samples if now-t<=.5]
    rebound = bool(recent) and speed > min(recent)+.6
    if rebound or self.peak_blinker_speed is None:
      self.peak_blinker_speed = speed
    else:
      self.peak_blinker_speed = max(speed,self.peak_blinker_speed)
    low = speed <= 18*MPH
    drop = max(older)-speed if older else 0.
    total = self.peak_blinker_speed-speed
    if not rebound and (drop>=(.30 if low else .50) or total>=(.45 if low else 1.)):
      self.last_slowing, self.last_slowing_speed = now, speed
    return (not rebound and self.last_slowing is not None
            and 0<=now-self.last_slowing<=2.5 and speed<=self.last_slowing_speed+.6)

  def update(self, model, direction, speed, authorized, now, driver_assisting=False,
             transient_unavailable=False, actual_curvature=None, stationary_wait=False):
    from openpilot.selfdrive.controls.lib.navigation_turn_commit import ManualTurnCommit, CityTurnIntent
    self.cue_allowed = self.seed_allowed = False
    if self.blocked:
      return False
    if driver_assisting:
      self.cancel('DRIVER_OVERRIDE'); return False
    if transient_unavailable or not finite(now) or not finite(speed):
      self.suspend('INPUTS_UNAVAILABLE'); return False
    if (type(direction) is not int or direction not in (1,2)
        or self.direction not in (0,direction)
        or not -.1<=speed<=(MAX_CONTINUE_SPEED if self.started is not None else 40*MPH)
        or not (authorized or stationary_wait and -.1<=speed<=.3 and not self.physical_turn_started)):
      self.cancel('AUTHORIZATION_LOST'); return False
    frame = getattr(model, 'frameId', None)
    if type(frame) is not int:
      self.suspend('MODEL_FRAME_INVALID'); return False
    if self.frame is not None:
      if frame<self.frame:
        self.cancel('MODEL_FRAME_REGRESSED'); return False
      if not 0<=now-self.last_frame_time<=.15:
        self.suspend('MODEL_FRAME_STALE'); return False
      if frame==self.frame:
        # A duplicate cannot extend dwell, movement, or a conditioning lease.
        self.reason='WAIT_FRESH_MODEL_FRAME'
        return False
    sign = -1 if direction==1 else 1
    e = ManualTurnCommit.path_evidence(model, sign, require_raw_direction=False,
                                      continuing=self.started is not None)
    if e is None:
      self.suspend('MODEL_GEOMETRY_UNAVAILABLE'); return False
    credible, heading, raw = e
    dt = 0. if self.motion_time is None else now-self.motion_time
    self.motion_time = self.last_frame_time = now
    self.frame = frame
    if self.direction==0:
      self.direction=direction
      self.sequence+=1
      self.maneuver_id=self.sequence
    speed=max(0.,speed)
    self.high_speed_approach=speed>MAX_ENTRY_SPEED and self.started is None
    slowing=self._slowing(speed,now)
    entry_ok=ManualTurnCommit.directional_entry_evidence(model,sign,speed)
    # A far corner can corroborate conditioning on a qualified approach, but
    # does not certify the near steering geometry or provide an entry seed.
    obvious=CityTurnIntent.obvious_future_corner(model,sign)
    cue_geometry=(self.started is not None or entry_ok or obvious)
    corroborated=self._corroborated(model,speed,credible,cue_geometry,math.degrees(heading),raw,slowing)
    measured=finite(actual_curvature)
    self.last_gates=dict(path_credible=bool(credible), path_entry=bool(entry_ok),
      signed_heading_deg=math.degrees(heading), signed_model_curvature=raw,
      rolling_approach=bool(slowing), corroborated=bool(corroborated),
      low_speed=speed<=5*MPH, turn_locked=self.turn_locked)
    if self.started is not None and 0<=dt<=.15:
      travel=speed*dt
      self.intent_distance+=travel
      if speed>.3:
        self.active_elapsed+=dt
        if self.turn_started is None:
          self.search_elapsed+=dt; self.search_distance+=travel
      if measured:
        signed_actual=sign*actual_curvature
        self.heading+=signed_actual*travel
        self.peak_actual_curvature=max(self.peak_actual_curvature,signed_actual)
      if self.heading>=self.QUEUE_TURN_HEADING:
        self.physical_turn_started=True
      if (self.heading < -math.radians(5.) or self.heading > math.radians(120.)
          or self.intent_distance>=60. or self.active_elapsed>=16.
          or self.search_elapsed>=8. or self.search_distance>=self.LOW_INTENT_MAX_DISTANCE
          or self.turn_started is not None and now-self.turn_started>=self.MAX_SECONDS):
        self.cancel('TURN_BUDGET_OR_WRONG_WAY'); return False
      if self.physical_turn_started and speed<=.3:
        self.cancel('STOPPED_AFTER_TURN_ENTRY'); return False
    if (credible and cue_geometry and raw>=-.002
        and (not self.high_speed_approach or obvious and raw>=0.)):
      if self.path_since is None:self.path_since=now
      self.path_frames+=1
      self.last_evidence=now
    else:
      self.path_since=None; self.path_frames=0
    path_dwell=(self.path_frames>=self.PATH_FRAMES and self.path_since is not None
                and now-self.path_since>=self.PATH_DWELL-1e-6)
    if corroborated:
      if self.entry_since is None:self.entry_since=now
      self.entry_frames+=1
      self.last_corroborated=now
      # Once the vehicle itself is already turning in the requested direction
      # and independent near geometry agrees, use the original monitor's
      # shorter admission dwell. A signal/slowdown alone never qualifies.
      # This is not a second state machine and never grants a steering seed
      # without the independent executor ceilings.
      measured_entry=(measured and speed>.3 and sign*actual_curvature>=.008
                      and credible and entry_ok and raw>=-.002)
      frames_needed=2 if measured_entry else self.ENTRY_FRAMES
      dwell_needed=.045 if measured_entry else self.ENTRY_DWELL
      if self.entry_frames>=frames_needed and now-self.entry_since>=dwell_needed-1e-6:
        if self.entry_verified_at is None:self.entry_verified_at=now
    else:
      self.entry_frames=0;self.entry_since=None
      if self.started is None or speed<=.3 and not self.physical_turn_started:
        # At a stop or before motion an old verification must not grant a cue
        # after current evidence is lost. Retain identity and moving budgets,
        # but require fresh admission on rollout; never retain steering.
        self.entry_verified_at=None;self.stop_armed=False
        if speed<=.3:
          self.started=None;self.model_owned=False;self.intent_path_acquired=False
    verified=self.entry_verified_at is not None
    # Preserve the pre-existing speed-only geometry lock above entry speed.
    self.turn_locked=bool(credible and raw>=0. and path_dwell
                          and (not self.high_speed_approach or obvious))
    self.last_gates.update(entry_verified=verified,turn_locked=self.turn_locked)
    if self.high_speed_approach:
      self.state,self.reason='APPROACH','ABOVE_ENTRY_SPEED'
      return False
    if stationary_wait or speed<=.3:
      self.state='WAITING';self.queue_waiting=True
      self.waiting_elapsed+=max(0.,dt)
      self.stop_armed=bool(authorized and verified and corroborated)
      self.cue_allowed=self.stop_armed
      self.reason='VERIFIED_WAITING' if self.stop_armed else 'WAITING_FOR_ENTRY_GEOMETRY'
      return self.cue_allowed
    self.queue_waiting=False
    if self.started is None:
      if not (verified and corroborated and authorized):
        self.state='APPROACH'
        self.reason='ENTRY_DWELL' if corroborated else 'WAITING_FOR_ENTRY_GEOMETRY'
        return False
      self.started=now
      self.intent_origin='intersection_entry_verified'
      self.stop_armed=False
      self.state='ENTRY'
    if speed>MAX_ENTRY_SPEED:
      self.seed_allowed=False
    if path_dwell and self.started is not None:
      self.intent_path_acquired=True
    if credible and raw>=ManualTurnCommit.MODEL_AUTHORITY_CURVATURE:
      self.model_owned=True
    if self.physical_turn_started and self.turn_started is None and self.heading>=self.EXIT_MIN_HEADING:
      self.turn_started=now
    straight_exit=(self.heading>=self.EXIT_MIN_HEADING
                   and ManualTurnCommit.turn_exit_evidence(model,model.action.desiredCurvature))
    curved_exit=CityTurnIntent.curved_exit_evidence(self,model,actual_curvature,sign)
    mode='NEAR_PATH_STRAIGHT' if straight_exit else 'UNWOUND_ALIGNED_EXIT' if curved_exit else None
    if mode:
      if self.exit_mode!=mode:self.exit_since=now
      self.exit_mode=mode
      self.state,self.reason='EXIT',mode
      if now-self.exit_since >= (.20 if straight_exit else .50)-1e-6:
        self.complete(mode);return False
      # Exit never authorizes new curvature. Existing model remains in control.
      self.cue_allowed=False
      return False
    self.exit_mode=self.exit_since=None
    if not corroborated:
      # Only an already observed moving turn may retain model conditioning
      # across a brief geometry flicker, and only if the current model path
      # remains direction-consistent. No retained seed or blind continuation.
      recent=self.last_corroborated is not None and 0<=now-self.last_corroborated<=self.LOST_PATH_GRACE
      matching=(credible and measured and sign*actual_curvature>0.
                and (raw>=-.002 or self.model_owned and entry_ok))
      if not (self.physical_turn_started and recent and matching):
        self.cancel('PATH_CORROBORATION_LOST'); return False
    self.state='TURN' if self.physical_turn_started else 'ENTRY'
    self.reason='MODEL_PATH' if self.model_owned else 'VERIFIED_ENTRY_OR_TURN'
    self.cue_allowed=bool(authorized and speed<=MAX_CONTINUE_SPEED)
    self.seed_allowed=bool(self.state=='ENTRY' and self.cue_allowed and not self.model_owned
                           and speed<=MAX_ENTRY_SPEED and corroborated and credible and entry_ok and raw>=0.)
    return self.cue_allowed

  def execution_contract(self):
    return dict(version=1, state=self.state, source_frame=self.frame,
                model_owned=bool(self.model_owned), cue=bool(self.cue_allowed),
                seed=bool(self.seed_allowed),
                direction_guard=bool(self.cue_allowed and self.state in ('ENTRY','TURN')))

  def diagnostics(self, now, authorization=None):
    return dict(version=5, implementation='unified-physical-city-turn-review',
      producer_mono=now, phase=self.phase, stage=self.state, reason=self.reason,
      direction=self.direction, blocked=self.blocked, origin=self.intent_origin,
      path_acquired=self.intent_path_acquired, turn_locked=self.turn_locked,
      conditioning_active=self.cue_allowed, model_input_frame=self.frame,
      model_input_age_s=None if self.last_frame_time is None else now-self.last_frame_time,
      request_age_s=None if self.started is None else now-self.started,
      distance_m=self.intent_distance, measured_heading_deg=math.degrees(self.heading),
      queue_waiting=self.queue_waiting, physical_turn_started=self.physical_turn_started,
      search_elapsed_s=self.search_elapsed, search_distance_m=self.search_distance,
      active_elapsed_s=self.active_elapsed, waiting_elapsed_s=self.waiting_elapsed,
      gates=dict(self.last_gates), last_event=self.last_event,
      eligibility=dict(authorization or {}), authorization_trace=dict(self.authorization_trace),
      execution=self.execution_contract(), maneuver_id=self.maneuver_id,
      limits=dict(search_time_s=self.MAX_SECONDS, rolling_admission_mph=25., continuation_mph=35.))


def _ramp(value, start, end):
  u = min(1., max(0., (value - start) / (end - start)))
  return u * u * (3. - 2. * u)


def soften_city_entry(request, previous, speed, plan, preview_heading_deg):
  """Only reduce new same-side wind-in under the executor's live direction guard."""
  if not isinstance(plan, dict) or not all(finite(v) for v in (request, previous, speed, preview_heading_deg)):
    return request
  x = plan.get('execution')
  direction = plan.get('direction')
  heading = plan.get('measured_heading_deg')
  if (plan.get('owner') != 'driver' or plan.get('phase') != 'TURN'
      or plan.get('acquired') is not True or plan.get('geometry_status') != 'CURRENT'
      or type(direction) is not int or direction not in (1, 2)
      or not 20. < preview_heading_deg <= 120.
      or not .3 < speed <= MAX_ENTRY_SPEED or not finite(heading) or not -2. <= heading < 10.
      or not isinstance(x, dict) or x.get('state') != 'TURN'
      or x.get('model_owned') is not True or x.get('seed') is not False
      or x.get('physical_turn_started') is not False or x.get('entry_mode') not in ('rolling', 'stopped')):
    return request
  distance = x.get('entry_distance_m')
  sign = -1 if direction == 1 else 1
  target, prior = sign * request, sign * previous
  if not finite(distance) or distance < 0. or not 0. <= prior < target or target <= .003:
    return request

  if direction == 1:
    # Avoid delaying an already slow or stopped left across traffic.
    if x['entry_mode'] != 'rolling':
      return request
    strength = _ramp(speed, 4.5, 6.)
    travel_release = _ramp(distance, 1., 8.)
    max_trim = .004
  else:
    # The right-hand rollout is a distance blend for both origins. Fade
    # it out continuously before ordinary rolling-right speed.
    strength = 1. - _ramp(speed, 2.5, 4.5)
    travel_release = _ramp(distance, 1.8, 7.)
    max_trim = .009
  release = max(travel_release, _ramp(heading, 2., 10.))
  # A weak or fading bend needs the model's full remaining request.
  # Preview is directional evidence only. It cannot establish clearance.
  strength *= _ramp(preview_heading_deg, 20., 32.)
  trim = strength * (1. - release) * min(max_trim, .25 * (target - .003))
  return sign * max(prior, target - trim)


class UnifiedTurnExecutor:
  """Feedback-side consumer: no heading, completion, or acquisition lifecycle.

  A fresh, source-paired owner contract is necessary but not sufficient.
  Independent health, driver, physical signal and current geometry checks
  can only withdraw the bounded seed. The final pipeline owns actuator limits.
  """
  def __init__(self):
    from openpilot.selfdrive.controls.lib.city_turn_lane_control import LaneGeometryCorrection
    self.lane_geometry = LaneGeometryCorrection()
    self.reset()

  def reset(self):
    self.lane_geometry.reset()
    self.identity = None
    self.last_time = None
    self.last_frame = None
    self.last_model_time = None
    self.seed = self.floor = 0.
    self.active = self.direction_guard = False
    self.preview_heading_deg = 0.
    self.side = 'none'
    self.state = 'UNIFIED OFF'
    self.revoked_identity = None

  def update(self, curvature, cs, lat_active, decision, model, healthy, now, *, allow_navigation=False):
    from openpilot.selfdrive.controls.lib.navigation_turn_commit import ManualTurnCommit
    self.active=self.direction_guard=False
    self.preview_heading_deg = 0.
    self.side='none'
    self.floor=0.
    p=paired_turn_plan(decision,model,now)
    x=p.get('execution') if p is not None else None
    owner=p.get('owner') if p is not None else None
    nav_mode=bool(allow_navigation and owner=='navigation')
    owner_ok=(owner=='driver') or nav_mode
    controller=x.get('controller') if isinstance(x,dict) else None
    ident=(p.get('id'),p.get('direction'),controller,owner) if (p and owner_ok
      and isinstance(controller,str) and 0<len(controller)<=128) else None
    if ident is not None and nav_mode:
      nav_turn=decision.get('navigation_turn') if isinstance(decision,dict) else None
      nav_req=nav_turn.get('request') if isinstance(nav_turn,dict) else None
      nav_life=nav_turn.get('lifecycle') if isinstance(nav_turn,dict) else None
      owner_pair_ok=(isinstance(nav_req,dict) and isinstance(nav_life,dict)
                     and p.get('owner_key')==nav_req.get('key')
                     and nav_req.get('direction')==ident[1]
                     and p.get('lateral_phase')==nav_life.get('phase'))
      intent_ok=navigation_turn_intent(cs,decision,model,now)
      signal_ok=bool(isinstance(nav_req,dict) and navigation_signal_matches(cs,nav_req,now))
    elif ident is not None:
      owner_pair_ok=(p.get('lateral_phase')==decision.get('manual_turn_phase')
                     and p['direction']==decision.get('manual_turn_direction'))
      intent_ok=manual_turn_intent(cs,decision,model,now)
      signal_ok=(bool(cs.leftBlinker)!=bool(cs.rightBlinker)
                 and (ident[1]==1)==bool(cs.leftBlinker))
    else:
      owner_pair_ok=intent_ok=signal_ok=False
    valid=(ident is not None and isinstance(x,dict) and type(x.get('version')) is int and x['version']==1
           and owner_pair_ok
           and x.get('source_frame')==p['frame_id']
           and (x.get('state'), p['phase']) in (('ENTRY','APPROACH'),('TURN','TURN'),('EXIT','EXIT'))
           and p.get('lateral_phase')==('EXIT' if x.get('state')=='EXIT' else 'TURN')
           and all(type(x.get(key)) is bool for key in ('model_owned','seed','direction_guard'))
           and not (x['seed'] and (x['model_owned'] or x.get('state')!='ENTRY'))
           and x.get('cue') is True
           and type(x.get('source_frame')) is int and abs(model.frameId-x['source_frame'])<=2
           and decision.get('final_desire')==('turnLeft' if ident[1]==1 else 'turnRight')
           and intent_ok
           and lat_active and healthy and finite(curvature) and finite(cs.vEgo)
           and .3<cs.vEgo<=MAX_ENTRY_SPEED
           and signal_ok
           and not cs.steeringPressed and not getattr(cs,'steeringDisengage',False)
           and not getattr(cs,'steerFaultTemporary',False) and not getattr(cs,'steerFaultPermanent',False))
    if cs.steeringPressed or getattr(cs,'steeringDisengage',False):
      self.revoked_identity=ident or self.identity
    elif ident is None:
      self.revoked_identity=None
    if not valid or ident==self.revoked_identity:
      # Invalid data drops the correction immediately. Do not infer turns
      # from a lamp or broaden frame pairing to accommodate a stale producer.
      self.lane_geometry.reset(); self.seed=0.; self.last_time=None; self.last_frame=None; self.last_model_time=None
      self.state='UNIFIED NO AUTHORITY'
      return curvature
    if ident!=self.identity:
      self.lane_geometry.reset(); self.identity=ident; self.seed=0.;self.last_time=None;self.last_frame=None;self.last_model_time=None
    dt=0. if self.last_time is None else now-self.last_time
    if not 0<=dt<=.10:
      self.lane_geometry.reset();self.seed=0.;self.last_time=now;self.state='UNIFIED TIME GAP';return curvature
    self.last_time=now
    if self.last_frame is not None and model.frameId<self.last_frame:
      self.lane_geometry.reset();self.seed=0.;self.state='UNIFIED FRAME REGRESSION';return curvature
    if model.frameId!=self.last_frame:
      self.last_frame=model.frameId;self.last_model_time=now
    if not 0<=now-self.last_model_time<=.15:
      self.lane_geometry.reset();self.seed=0.;self.state='UNIFIED STALE MODEL';return curvature
    sign=-1. if ident[1]==1 else 1.
    self.side='left' if sign<0 else 'right'
    evidence=ManualTurnCommit.path_evidence(model,sign,continuing=True,require_raw_direction=False)
    credible=bool(evidence and evidence[0])
    self.preview_heading_deg = math.degrees(evidence[1]) if credible else 0.
    self.active=True
    self.direction_guard=bool(x.get('direction_guard') is True and credible
                              and not ManualTurnCommit.alignment_correction(model,curvature))
    # Opposite or stale geometry cannot be a positive seed. A matching model
    # takes ownership immediately even before the next producer publication.
    if (not credible or x.get('seed') is not True or x.get('state')!='ENTRY'
        or abs(model.frameId-x['source_frame'])>1
        or x.get('model_owned') is True or evidence[2]<0. or sign*curvature<0.
        or sign*curvature>=ManualTurnCommit.MODEL_AUTHORITY_CURVATURE
        or not ManualTurnCommit.directional_entry_evidence(model,sign,cs.vEgo)):
      self.seed=0.;self.state='UNIFIED MODEL PATH' if credible else 'UNIFIED NO GEOMETRY'
      out=self.lane_geometry.update(model,p,
          cs.vEgo,curvature,now,dt,
          allowed=(credible and x.get('state')=='TURN' and x.get('model_owned') is True
                   and x.get('direction_guard') is True and evidence[2]>=0.
                   and not ManualTurnCommit.alignment_correction(model,curvature)
                   and not getattr(cs,'brakePressed',False)
                   and not getattr(cs,'leftBlindspot',False) and not getattr(cs,'rightBlindspot',False)))
      if out != curvature:self.state='UNIFIED GEOMETRY LANE'
      return out
    self.lane_geometry.reset()
    target=min(ManualTurnCommit.SEED_MAX_CURVATURE, ManualTurnCommit.MAX_ACCEL/cs.vEgo**2,
               ManualTurnCommit.geometry_floor(model,sign),ManualTurnCommit.entry_seed_ceiling(model,sign),
               ManualTurnCommit.footprint_ceiling(model,sign))
    self.seed=min(target,self.seed+ManualTurnCommit.SEED_MAX_CURVATURE*dt/ManualTurnCommit.RAMP_SECONDS)
    self.floor=self.seed;self.state='UNIFIED ENTRY SEED'
    return sign*max(sign*curvature,self.seed)
