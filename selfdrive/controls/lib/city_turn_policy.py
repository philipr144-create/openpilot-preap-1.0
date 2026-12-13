"""City-turn preview requests and factual driver feedback.

Preview requests have no steering or speed-control authority. The independent
preview runner is offline-only until timing, perception and closed-loop checks.
"""
from openpilot.selfdrive.controls.lib.city_turn_plan import finite, paired_turn_plan
from openpilot.selfdrive.controls.lib.turn_context import paired_decision, driver_braking


class CityTurnPreviewIntent:
  """Prepare above the steering-entry speed without changing the main desire."""
  def __init__(self):
    self.sequence = 0
    self.reset()

  def reset(self, reason='OFF'):
    self.direction = 0
    self.frame = self.last_time = self.first_evidence = self.accepted = None
    self.frames = 0
    self.travel = self.moving_time = 0.
    self.request = None
    self.reason = reason
    self.expired = False

  def update(self, cs, model, decision, now, *, city_enabled, valid):
    self.request = None
    try:
      one = bool(cs.leftBlinker) != bool(cs.rightBlinker)
      if not one:
        self.reset('NO_SIGNAL')
        return None
      direction = 1 if cs.leftBlinker else 2
      if self.direction not in (0,direction):
        self.reset('DIRECTION_CHANGED')
        return None
      if self.expired:
        return None
      eligible = (city_enabled is True and valid is True and paired_decision(decision,model,now)
        and decision.get('city_turns_enabled') is True and decision.get('signal_owner') == 'driver'
        and decision.get('source') in ('none','driver_desire_helper')
        and decision.get('tap_signal_active') is False and decision.get('synthetic_indicator_request') == 'none'
        and type(decision.get('manual_turn_direction')) is int
        and decision['manual_turn_direction'] == direction
        and decision.get('manual_turn_blocked') is False
        and cs.canValid and not getattr(cs,'steeringDisengage',False) and not cs.steeringPressed
        and str(cs.gearShifter) in ('drive','low','sport','eco')
        and not (cs.leftBlindspot if direction == 1 else cs.rightBlindspot)
        and finite(cs.vEgo) and -.1 <= cs.vEgo <= 40*.44704
        and type(model.frameId) is int)
      if not eligible:
        self.reset('REQUEST_UNAVAILABLE')
        return None
      if self.last_time is not None and not 0 < now-self.last_time <= .15:
        self.reset('TIMING_GAP')
        return None
      if self.frame is not None and model.frameId <= self.frame:
        self.reset('FRAME_NOT_ADVANCING')
        return None
      dt = 0. if self.last_time is None else now-self.last_time
      self.last_time,self.frame,self.direction = now,model.frameId,direction
      if self.first_evidence is None:
        self.first_evidence = now
      self.frames += 1
      if self.accepted is None:
        self.reason = 'INTENT_DWELL'
        if self.frames < 6 or now-self.first_evidence < .25:
          return None
        self.accepted = now
        self.sequence += 1
      if cs.vEgo > .3:
        self.travel += cs.vEgo*dt
        self.moving_time += dt
      if self.travel > 60. or self.moving_time > 8.:
        self.expired = True
        self.reason = 'PREVIEW_BUDGET_EXPIRED'
        return None
      self.reason = 'CITY_TURN_PREVIEW'
      self.request = dict(version=1,id=self.sequence,direction=direction,frame_id=model.frameId,
        producer_mono=now,expires_mono=now+.15,purpose='PREVIEW_ONLY',
        steering_authority=False,longitudinal_authority=False)
      return self.request
    except (AttributeError,KeyError,TypeError,ValueError,OverflowError):
      self.reset('INPUT_UNAVAILABLE')
      return None


def driver_feedback(cs, cc, model, decision, longitudinal, now, *, city_enabled, valid, should_stop=False):
  """Describe observed control ownership; never promise a turn will complete."""
  try:
    if city_enabled is not True or not isinstance(decision,dict):
      return None
    selected = (decision.get('city_turns_enabled') is True
      and decision.get('signal_owner') == 'driver'
      and decision.get('source') in ('none','driver_desire_helper')
      and decision.get('tap_signal_active') is False
      and decision.get('synthetic_indicator_request') == 'none'
      and type(decision.get('manual_turn_direction')) is int
      and decision['manual_turn_direction'] in (1,2)
      and (bool(cs.leftBlinker) != bool(cs.rightBlinker))
      and (decision['manual_turn_direction']==1) == bool(cs.leftBlinker))
    if not selected:
      return None
    def state(stage,detail,kind='turn',target=None):
      target = target if finite(target) and target > 0 else None
      return dict(title='CITY TURN: '+stage,source='CITY TURNS',detail=detail,kind=kind,target_mps=target)
    if valid is not True or not paired_decision(decision,model,now):
      return state('UNAVAILABLE','Turn data unavailable; driver control needed','takeover')
    if driver_braking(cs):
      return state('BRAKE HOLD','Brake has priority; speed control paused','driver')
    if cs.gasPressed:
      return state('DRIVER SPEED','You control speed','driver')
    if should_stop or model.action.shouldStop:
      return state('HOLDING STOP','Stop has priority','stop')
    if not cc.longActive:
      return state('SPEED PAUSED','Speed control is not active','driver')
    fresh = (isinstance(longitudinal,dict) and finite(longitudinal.get('producer_mono'))
      and 0 <= now-longitudinal['producer_mono'] <= .15
      and type(longitudinal.get('model_input_frame')) is int
      and abs(longitudinal['model_input_frame']-model.frameId) <= 2
      and longitudinal.get('city_turns_enabled') is True and longitudinal.get('long_active') is True)
    if not fresh:
      return state('UNAVAILABLE','Turn-speed status unavailable; driver control needed','takeover')
    speed = longitudinal.get('speed_envelope')
    if isinstance(speed,dict) and speed.get('requested') is True:
      paired = (speed.get('version') == 1 and finite(speed.get('producer_mono'))
        and 0 <= now-speed['producer_mono'] <= .15 and type(speed.get('frame_id')) is int
        and abs(speed['frame_id']-model.frameId) <= 2)
      if not paired:
        return state('UNAVAILABLE','Turn-speed data unavailable; driver control needed','takeover')
      if speed.get('driver_action_required') is True:
        return state('TAKE OVER','Turn slowdown insufficient; driver control needed','takeover',speed.get('target_mps'))
      if speed.get('active') is True:
        target=speed.get('target_mps')
        if not finite(target) or target <= 0:
          return state('UNAVAILABLE','Turn-speed target unavailable','takeover')
        if cs.steeringPressed or speed.get('steering_owner') == 'DRIVER' or not cc.latActive:
          return state('DRIVER STEERING','You steer; NAP limits turn speed','driver',target)
        plan=paired_turn_plan(decision,model,now)
        if plan is not None and plan.get('acquired') is True and plan['phase']=='TURN':
          return state('TURN ASSIST','Steering and turn-speed assistance active','turn',target)
        slowing = finite(longitudinal.get('final_accel')) and longitudinal['final_accel'] < -.05
        return state('SLOWING' if slowing else 'SPEED LIMIT','Turn-speed limit active; preparing turn','turn',target)
    legacy = longitudinal.get('turn_plan')
    legacy = legacy if isinstance(legacy,dict) else {}
    plan = paired_turn_plan(decision,model,now)
    target = legacy.get('speed_target_mps')
    if (legacy.get('owner') == 'PLANNER' and finite(target) and target > 0
        and plan is not None and plan.get('acquired') is True
        and plan.get('geometry_status') == 'CURRENT'
        and not cs.steeringPressed and decision.get('manual_turn_blocked') is False):
      return state('TURN ASSIST' if plan['phase']=='TURN' and cc.latActive else 'SLOWING',
                   'Turn-speed limit active','turn',target)
    reason = decision.get('manual_turn_reason')
    if decision.get('manual_turn_phase') == 'COMPLETE':
      return state('FINISHED','Turn assistance finished')
    if reason in ('ROLLING_PREVIEW_NO_PATH','PATH_CREDIBILITY_LOST','MODEL_GEOMETRY_UNAVAILABLE'):
      return state('TAKE OVER','Turn path unavailable; driver control needed','takeover')
    if reason == 'DRIVER_OVERRIDE':
      return state('TAKE OVER','Turn assist cancelled; manage steering and speed','takeover')
    if cs.steeringPressed:
      return state('DRIVER STEERING','You steer; manage turn speed','driver')
    if decision.get('manual_turn_blocked') is True:
      return state('TAKE OVER','Turn assistance cancelled; driver control needed','takeover')
    return state('PREPARING','Looking for turn path; steer as needed','turn')
  except (AttributeError,KeyError,TypeError,ValueError,OverflowError):
    return None
