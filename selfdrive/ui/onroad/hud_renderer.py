import pyray as rl
import json
import os
import time
from dataclasses import dataclass
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.engagement_stats import hud_text
from openpilot.selfdrive.ui.onroad.exp_button import ExpButton
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

try:
  from openpilot.common.params import Params
  _params = Params()
except Exception:
  _params = None

FOLLOW_KEY_STR = "NAPFollowDistance"
FOLLOW_TIME_GAPS = (0.70, 0.95, 1.20, 1.50, 1.80, 2.10, 2.40)
FOLLOW_STOP_DIST_M = 4.5


def format_follow_gap(follow_dist: int, v_ego_mps: float, is_metric: bool) -> tuple[str, str]:
  """Return (time_gap_text, speed_dependent_distance_text) matching long_mpc.py."""
  idx = max(0, min(len(FOLLOW_TIME_GAPS) - 1, int(follow_dist) - 1))
  t_gap = FOLLOW_TIME_GAPS[idx]
  dist_m = t_gap * max(0.0, float(v_ego_mps)) + FOLLOW_STOP_DIST_M
  dist_txt = f"{dist_m:.0f} m" if is_metric else f"{dist_m * 3.28084:.0f} ft"
  return f"{t_gap:.2f}s", dist_txt
PERSONALITY_KEY = "LongitudinalPersonality"
PERSONALITIES = ["Aggressive", "Standard", "Relaxed"]

SET_SPEED_NA = 255
KM_TO_MILE = 0.621371
CRUISE_DISABLED_CHAR = '–'


def classify_intent(*, enabled, gas, brake, steering, left_blinker,
                    right_blinker, decision, should_stop, stopping,
                    source, accel, lead_distance=None):
  """Return glance-readable intent text without changing control behavior."""
  source = str(source).split('.')[-1].lower()
  decision = decision if isinstance(decision, dict) else {}

  if not enabled:
    return ('ASSIST READY', 'SYSTEM', 'Engage when ready', 'idle')
  if brake:
    return ('DRIVER BRAKING', 'DRIVER', 'Longitudinal control paused', 'driver')
  if gas:
    return ('DRIVER ACCEL', 'DRIVER', 'Speed control overridden', 'driver')
  if steering:
    return ('DRIVER STEERING', 'DRIVER', 'Steering assistance yielding', 'driver')

  if should_stop or stopping:
    stop_source = 'MODEL STOP' if source == 'e2e' else 'STOP CONTROL'
    if accel <= -2.2:
      return ('MAX REGEN', stop_source, 'Firm regenerative stop request', 'stop')
    return ('STOPPING', stop_source, 'Regenerative braking active', 'stop')

  one_blinker = bool(left_blinker) != bool(right_blinker)
  direction = decision.get('manual_turn_direction')
  matching = one_blinker and (
    direction == 1 and left_blinker or direction == 2 and right_blinker
  )
  if matching and decision.get('city_turns_enabled') is True:
    side = 'LEFT' if direction == 1 else 'RIGHT'
    expected = 'turnLeft' if direction == 1 else 'turnRight'
    if decision.get('final_desire') == expected:
      return (f'TURNING {side}', 'CITY TURN',
              'Physical blinker owns direction', 'turn')
    return (f'CHECKING {side}', 'CITY TURN',
            'Waiting for genuine turn geometry', 'turn')

  desire = str(decision.get('desire') or decision.get('final_desire') or '')
  # A driver-owned City Turn may only be displayed when its direction still
  # matches the live physical blinker. Do not relabel stale manual intent as
  # an automatic navigation maneuver.
  manual_decision = decision.get('manual_turn_direction') in (1, 2)
  if not manual_decision and desire in ('turnLeft', 'turnRight'):
    side = 'LEFT' if desire == 'turnLeft' else 'RIGHT'
    return (f'NAV TURN {side}', 'NAVIGATION', 'Route maneuver confirmed', 'turn')

  if source in ('lead0', 'lead1', 'lead2'):
    detail = ('Lead vehicle controls speed' if lead_distance is None
              else f'Lead vehicle {lead_distance:.0f} ft ahead')
    return ('FOLLOWING', 'LEAD', detail, 'lead')
  if source == 'e2e':
    return ('END-TO-END', 'MODEL', 'Model controls speed', 'model')
  if accel < -0.15:
    return ('SLOWING', 'CRUISE PLAN', 'Speed target is decreasing', 'slow')
  if accel > 0.15:
    return ('ACCELERATING', 'CRUISE PLAN', 'Returning to target speed', 'cruise')
  return ('CRUISING', 'CRUISE PLAN', 'Holding target speed', 'cruise')


def _is_takeover_alert(alert_text1, alert_status):
  text = str(alert_text1 or '').strip().lower()
  status = str(alert_status or '').split('.')[-1].lower()
  if status == 'critical':
    return True
  return any(tok in text for tok in (
    'take control', 'cannot make turn', 'steer now',
    'steering limit', 'steer fault', 'steering unavailable',
    'take over', 'immediately', 'control limit',
  ))


def classify_turn_hud(*, enabled, gas, brake, steering, left_blinker,
                      right_blinker, decision, should_stop, stopping,
                      source, accel, lead_distance=None, lat_active=None,
                      long_active=None, steer_fault=False, city_status=None,
                      alert_text1='', alert_text2='', alert_status=''):
  """Return prioritized headline plus separate steering and speed status.

  Display-only: never alters control decisions or downstream safety checks.
  """
  src = str(source).split('.')[-1].lower()
  decision = decision if isinstance(decision, dict) else {}
  city = city_status if isinstance(city_status, dict) else None
  city_kind = city.get('kind') if city else None
  city_target = city.get('target_mps') if city else None
  city_title = str(city.get('title') or '') if city else ''
  city_stage = city_title.replace('CITY TURN: ', '').strip()
  # driver_feedback has already selected a matching physical turn and
  # checked frame freshness. A speed-only result can hide a lateral abort.
  direction = decision.get('manual_turn_direction')
  phase = decision.get('manual_turn_phase')
  manual = (enabled and city is not None and decision.get('city_turns_enabled') is True
            and type(direction) is int and direction in (1, 2)
            and bool(left_blinker) != bool(right_blinker)
            and bool(left_blinker) == (direction == 1))
  side = 'LEFT' if direction == 1 else 'RIGHT'
  cancelled = manual and (phase == 'CANCELLED' or
                          (decision.get('manual_turn_blocked') is True and phase != 'COMPLETE'))
  pending = manual and phase in ('WAIT', 'CANDIDATE', 'ARMED')
  path_active = (manual and phase == 'TURN' and lat_active is True
                 and decision.get('final_desire') == ('turnLeft' if direction == 1 else 'turnRight'))

  # --- Separate steering status ---
  base_title, base_source, base_detail, base_kind = classify_intent(
    enabled=enabled, gas=gas, brake=brake, steering=steering,
    left_blinker=left_blinker, right_blinker=right_blinker, decision=decision,
    should_stop=should_stop, stopping=stopping, source=src,
    accel=accel, lead_distance=lead_distance,
  )
  takeover_alert = _is_takeover_alert(alert_text1, alert_status)
  if steer_fault:
    steer_label, steer_kind = ('EPAS FAULT', 'takeover')
  elif takeover_alert:
    steer_label, steer_kind = ('TAKE CONTROL', 'takeover')
  elif not enabled:
    steer_label, steer_kind = ('OFF', 'idle')
  elif city is not None and city_kind == 'takeover':
    steer_label, steer_kind = (city_stage or 'TAKE OVER', 'takeover')
  elif cancelled:
    steer_label, steer_kind = ('TAKE CONTROL', 'takeover')
  elif steering:
    steer_label, steer_kind = ('DRIVER STEERING', 'driver')
  elif lat_active is False:
    steer_label, steer_kind = ('OFF', 'driver')
  elif pending:
    steer_label, steer_kind = (f'CHECKING {side}', 'turn')
  elif path_active:
    steer_label, steer_kind = (f'TURNING {side}', 'turn')
  elif city is not None and city_stage in ('TURN ASSIST', 'PREPARING', 'FINISHED', 'DRIVER STEERING'):
    side = ' LEFT' if decision.get('manual_turn_direction') == 1 else (' RIGHT' if decision.get('manual_turn_direction') == 2 else '')
    if city_stage == 'TURN ASSIST':
      steer_label, steer_kind = (f'TURNING{side}', 'turn')
    elif city_stage == 'PREPARING':
      steer_label, steer_kind = (f'CHECKING{side}', 'turn')
    elif city_stage == 'DRIVER STEERING':
      steer_label, steer_kind = ('DRIVER STEERING', 'driver')
    else:
      steer_label, steer_kind = ('TURN DONE', 'cruise')
  elif base_kind == 'turn':
    steer_label, steer_kind = (base_title, 'turn')
  else:
    steer_label, steer_kind = ('LANE KEEP', 'cruise')

  # --- Separate speed status ---
  if not enabled:
    speed_label, speed_kind = ('READY', 'idle')
  elif brake:
    speed_label, speed_kind = ('DRIVER BRAKING', 'driver')
  elif gas:
    speed_label, speed_kind = ('DRIVER ACCEL', 'driver')
  elif long_active is False:
    speed_label, speed_kind = ('DRIVER', 'driver')
  elif should_stop or stopping:
    speed_label, speed_kind = ('MAX REGEN' if accel <= -2.2 else 'STOPPING', 'stop')
  elif city is not None and city_target is not None:
    slowing = accel < -0.15 or city_stage == 'SLOWING'
    speed_label, speed_kind = ('TURN SLOWING' if slowing else 'TURN LIMIT', 'slow' if slowing else 'turn')
  elif src in ('lead0', 'lead1', 'lead2'):
    speed_label, speed_kind = ('FOLLOWING', 'lead')
  elif src == 'e2e':
    speed_label, speed_kind = ('END-TO-END', 'model')
  elif accel < -0.15:
    speed_label, speed_kind = ('SLOWING', 'slow')
  elif accel > 0.15:
    speed_label, speed_kind = ('ACCELERATING', 'cruise')
  else:
    speed_label, speed_kind = ('CRUISING', 'cruise')

  # --- Prioritized headline (takeover warnings always win) ---
  takeover_active = False
  if steer_fault:
    headline = ('TAKE CONTROL', 'EPAS FAULT', 'Steering fault detected; steer now', 'takeover')
    takeover_active = True
  elif takeover_alert:
    detail = str(alert_text2 or 'Take steering control now').strip()
    headline = (str(alert_text1 or '').strip().upper()[:24] or 'TAKE CONTROL', 'TAKEOVER', detail, 'takeover')
    takeover_active = True
  elif city is not None and city_kind == 'takeover':
    headline = (city_title, city.get('source') or 'CITY TURNS', city.get('detail') or 'Driver control needed', 'takeover')
    takeover_active = True
  elif cancelled:
    headline = ('TURN CANCELLED', 'CITY TURNS', 'Take control of steering and speed', 'takeover')
    takeover_active = True
  elif steering:
    headline = ('DRIVER STEERING', 'DRIVER', 'Steering assistance yielding', 'driver')
  elif brake:
    headline = ('DRIVER BRAKING', 'DRIVER', 'Longitudinal control paused', 'driver')
  elif gas:
    headline = ('DRIVER ACCEL', 'DRIVER', 'Speed control overridden', 'driver')
  elif enabled and long_active is False and (should_stop or stopping or city_stage == 'HOLDING STOP'):
    headline = ('STOP REQUESTED', 'DRIVER', 'You control braking', 'stop')
  elif enabled and (should_stop or stopping):
    headline = (base_title, base_source, base_detail, base_kind)
  elif manual and lat_active is False:
    headline = ('DRIVER STEERING', 'CITY TURNS', 'Steering assistance is off', 'driver')
  elif pending and city_stage in ('SPEED PAUSED', 'PREPARING'):
    headline = (f'CHECKING {side}', 'CITY TURNS', 'No turn path yet. Steer as needed', 'turn')
  elif path_active and city_stage == 'SPEED PAUSED':
    headline = (f'TURNING {side}', 'CITY TURNS', 'You control speed', 'turn')
  elif manual and phase == 'COMPLETE' and city_stage == 'SPEED PAUSED':
    headline = ('TURN FINISHED', 'CITY TURNS', 'You control speed', 'driver')
  elif city is not None and enabled:
    headline = (city_title, city.get('source') or 'CITY TURNS', city.get('detail') or '', city_kind or 'turn')
  elif enabled and long_active is False and base_kind != 'turn':
    headline = ('MANUAL SPEED', 'DRIVER', 'You control acceleration and braking', 'driver')
  else:
    headline = (base_title, base_source, base_detail, base_kind)

  return dict(
    title=headline[0],
    source=headline[1],
    detail=headline[2],
    kind=headline[3],
    steer_label=steer_label,
    steer_kind=steer_kind,
    speed_label=speed_label,
    speed_kind=speed_kind,
    takeover_active=takeover_active,
  )


@dataclass(frozen=True)
class UIConfig:
  header_height: int = 300
  border_size: int = 30
  button_size: int = 192
  set_speed_width_metric: int = 200
  set_speed_width_imperial: int = 172
  set_speed_height: int = 204
  wheel_icon_size: int = 144

@dataclass(frozen=True)
class FontSizes:
  current_speed: int = 176
  speed_unit: int = 66
  max_speed: int = 40
  set_speed: int = 90
  ctrl_btn: int = 64
  ctrl_lbl: int = 42

@dataclass(frozen=True)
class Colors:
  WHITE = rl.WHITE
  DISENGAGED = rl.Color(145, 155, 149, 255)
  OVERRIDE = rl.Color(145, 155, 149, 255)
  ENGAGED = rl.Color(128, 216, 166, 255)
  DISENGAGED_BG = rl.Color(0, 0, 0, 153)
  OVERRIDE_BG = rl.Color(145, 155, 149, 204)
  ENGAGED_BG = rl.Color(128, 216, 166, 204)
  GREY = rl.Color(166, 166, 166, 255)
  DARK_GREY = rl.Color(114, 114, 114, 255)
  BLACK_TRANSLUCENT = rl.Color(0, 0, 0, 166)
  WHITE_TRANSLUCENT = rl.Color(255, 255, 255, 200)
  BORDER_TRANSLUCENT = rl.Color(255, 255, 255, 75)
  HEADER_GRADIENT_START = rl.Color(0, 0, 0, 114)
  HEADER_GRADIENT_END = rl.BLANK
  BTN_ACTIVE = rl.Color(128, 216, 166, 255)

UI_CONFIG = UIConfig()
FONT_SIZES = FontSizes()
COLORS = Colors()

class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    self.is_cruise_set = False
    self.is_cruise_available = True
    self.set_speed = SET_SPEED_NA
    self.speed = 0.0
    self.v_ego_cluster_seen = False
    self._font_semi_bold = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_bold = gui_app.font(FontWeight.BOLD)
    self._font_medium = gui_app.font(FontWeight.MEDIUM)
    self._exp_button = ExpButton(UI_CONFIG.button_size, UI_CONFIG.wheel_icon_size)
    self.follow_dist = 4
    self.personality = 1
    self._last_param_check_frame = 0
    self._ignore_param_reads_until = 0
    self._btn_pressed = None
    self._dist_minus_rect = rl.Rectangle(0, 0, 0, 0)
    self._dist_plus_rect = rl.Rectangle(0, 0, 0, 0)
    self._pers_minus_rect = rl.Rectangle(0, 0, 0, 0)
    self._pers_plus_rect = rl.Rectangle(0, 0, 0, 0)
    self._v_ego_mps = 0.0
    self.pip_info_mode = False
    self.pip_camera_rect = rl.Rectangle(0, 0, 0, 0)
    self._info_card_rect = rl.Rectangle(0, 0, 0, 0)
    self._intent_card_rect = rl.Rectangle(0, 0, 0, 0)
    self._card_pressed = False
    self._pip_steer_deg = 0.0
    self._pip_steer_des_deg = 0.0
    self._pip_steer_sat = False
    self._pip_mod_k = 0.0
    self._pip_des_k = 0.0
    self._pip_lane_l = 0.0
    self._pip_lane_r = 0.0
    self._pip_lead_ok = False
    self._pip_lead_d_m = 0.0
    self._pip_lead_v_mps = 0.0
    self._pip_exp_mode = False
    self._pip_speed_owner = 'CRUISE'
    self._nav_checked = 0.0
    self._nav_view = None
    self._nav_map = ''
    self._nav_debug_written = 0.0
    self._intent_title = 'ASSIST READY'
    self._intent_source = 'SYSTEM'
    self._intent_detail = 'Waiting for live controls'
    self._intent_kind = 'idle'
    self._intent_steer_label = 'OFF'
    self._intent_steer_kind = 'idle'
    self._intent_speed_label = 'READY'
    self._intent_speed_kind = 'idle'
    self._intent_takeover = False
    self._intent_target = None
    self._intent_accel = 0.0
    self._intent_lead = None
    self._et_checked = 0.0
    self._et_cfg = {}
    self._et_ctx = {}
    self._et_mode_rect = rl.Rectangle(0, 0, 0, 0)
    self._et_voice_rect = rl.Rectangle(0, 0, 0, 0)

  def _read_nav_file(self, path, now, stamp, max_age=3.0):
    try:
      with open(path) as stream:
        raw = stream.read(2049)
      data = json.loads(raw) if len(raw) <= 2048 else None
      age = now - data[stamp]
      return data if 0 <= age <= max_age else None
    except (OSError, ValueError, TypeError, KeyError):
      return None

  def _update_nav_view(self):
    now = time.monotonic()
    if now - self._nav_checked < .1:
      return
    self._nav_checked = now
    nav = self._read_nav_file('/dev/shm/nap_navigation_desire.json', now, 'received_mono')
    if not nav or not nav.get('route_active'):
      self._nav_view = None
      self._nav_map = ''
      return
    if nav.get('route_state') != 'active' or now >= nav.get('expires_mono', 0):
      self._nav_view = ('NAV PAUSED', 'WAITING', '',
                        str(nav.get('pause_reason') or 'Waiting for comma GPS')[:65])
      self._nav_map = ''
      return
    maneuver = nav.get('maneuver') or {}
    distance = maneuver.get('distance_m')
    if type(distance) not in (int, float):
      self._nav_view = ('NAV PAUSED', 'WAITING', '',
                        'Invalid maneuver · waiting for route update')
      self._nav_map = ''
      return
    feet = max(0, distance * 3.28084)
    away = f'{round(feet / 50) * 50:.0f} ft' if feet < 1000 else f'{feet / 5280:.1f} mi'
    title = str(maneuver.get('primary_text') or 'Route guidance')[:42]

    modifier = str(maneuver.get('modifier') or '').lower()
    kind = str(maneuver.get('type') or '').lower()

    if 'left' in modifier:
      direction = 'LEFT'
    elif 'right' in modifier:
      direction = 'RIGHT'
    elif kind in ('arrive', 'destination'):
      direction = 'ARRIVE'
    elif kind in ('turn', 'end of road', 'fork', 'off ramp'):
      direction = 'AHEAD'
    else:
      direction = 'ROUTE'

    decision = self._read_nav_file('/dev/shm/nap_navigation_decision.json', now, 'received_mono', 2)
    signal = self._read_nav_file('/dev/shm/nap_navigation_signal_status.json', now, 'time', 1)
    if nav.get('enabled') is not True:
      detail = 'CACHED ROUTE  ·  NAV ONLY'
    elif signal and signal.get('active') and signal.get('sent_recent'):
      detail = 'CACHED ROUTE  ·  SIGNAL SENT'
    elif decision and decision.get('synthetic_indicator_request') in ('left', 'right'):
      reason = signal.get('block_reason', 'signal pending') if signal else 'signal status unavailable'
      detail = 'SIGNAL WAITING  ·  ' + reason[:37]
    else:
      detail = 'CACHED ROUTE  ·  ' + str((decision or {}).get('reason') or 'signal not requested')[:38]
    stop = nav.get('mapped_stop_sign')
    if isinstance(stop, dict) and type(stop.get('distance_m')) in (int, float):
      self._nav_map = f"Mapped stop {max(0, round(stop['distance_m'] * 3.28084 / 50) * 50):.0f} ft ahead"
    else:
      lookup = nav.get('map_lookup') or {}
      state = lookup.get('map_lookup_state')
      count = lookup.get('map_loaded_ahead', 0)
      self._nav_map = ('Mapped stops off' if state == 'off' else
                       'Map lookup unavailable' if state in ('unavailable', 'partial') else
                       f'{count} mapped stops ahead' if state == 'ready' else 'Mapped stops: waiting for lookup')
    ex_seq = decision.get('exit_sequence') if (isinstance(decision, dict) and isinstance(decision.get('exit_sequence'), dict)) else {}
    ex_phase = str(ex_seq.get('phase') or '')
    sig_on = bool((signal and signal.get('active') and signal.get('sent_recent'))
                  or (decision and decision.get('synthetic_indicator_request') in ('left', 'right')))
    self._nav_warn_amber = False
    _ex_blk = isinstance(decision, dict) and decision.get('exit_corridor_reason') == 'exit_blocked_not_in_exit_lane'
    if _ex_blk or (kind in ('off ramp', 'fork') and 250.0 <= distance <= 1000.0):
      direction = 'MOVE RIGHT'
      detail = 'ONE-TAP RIGHT · CHECK BLIND SPOT'
      self._nav_warn_amber = True
    elif sig_on and ex_phase == 'CLEARANCE_CHECK':
      crem = float(ex_seq.get('clearance_rem_s') or 0.0)
      direction = 'CLEAR?'
      away = f'EXIT IN {crem:.2f}s'
      detail = 'EXTRA 0.75s CHECK · OVERRIDE CANCEL'
      self._nav_warn_amber = True
    elif sig_on and ex_phase == 'ANNOUNCE':
      rem = max(0.0, 3.0 - float(ex_seq.get('signal_lead_s') or 0.0))
      direction = 'CHECK CLEAR'
      away = f'VERIFY {rem:.1f}s'
      detail = 'CHECK BLIND SPOT · +0.75s EXIT HOLD'
      self._nav_warn_amber = True
    self._nav_view = (direction, away, title[:42], detail[:52])

  @staticmethod
  def _fit_text(font, text, size, width):
    measured = measure_text_cached(font, text, size).x
    return min(size, size * width / max(1, measured))

  def _poll_easy_trip_hud(self) -> None:
    now = time.monotonic()
    if now - self._et_checked < 0.75:
      return
    self._et_checked = now
    try:
      from openpilot.selfdrive.nap.easy_trip_bridge import read_config
      self._et_cfg = read_config()
    except Exception:
      self._et_cfg = {}
    try:
      with open('/dev/shm/nap_map_context.json', encoding='utf-8') as f:
        raw = f.read(65537)
      self._et_ctx = json.loads(raw) if len(raw) <= 65536 else {}
    except (OSError, ValueError, TypeError):
      self._et_ctx = {}

  def _toggle_easy_trip_mode(self) -> None:
    try:
      from openpilot.selfdrive.nap.easy_trip_bridge import read_config, write_config
      cfg = read_config()
      if not cfg.get('enabled'):
        self._et_cfg = write_config({'enabled': True, 'mode': 'shadow'})
      elif cfg.get('mode') == 'shadow':
        self._et_cfg = write_config({'mode': 'intent'})
      else:
        self._et_cfg = write_config({'enabled': False, 'mode': 'shadow'})
      self._et_checked = 0.0
    except Exception:
      pass

  def _toggle_easy_trip_voice(self) -> None:
    try:
      from openpilot.selfdrive.nap.easy_trip_bridge import read_config, write_config
      cfg = read_config()
      self._et_cfg = write_config({'voice_intent_enabled': not bool(cfg.get('voice_intent_enabled'))})
      self._et_checked = 0.0
    except Exception:
      pass

  def _draw_easy_trip_pill(self, rect: rl.Rectangle) -> None:
    self._poll_easy_trip_hud()
    cfg = self._et_cfg or {}
    enabled = bool(cfg.get('enabled'))
    mode = 'INTENT' if cfg.get('mode') == 'intent' else 'SHADOW'
    voice_on = bool(cfg.get('voice_intent_enabled'))
    dest = str(cfg.get('destination_text') or '').strip()

    w, h = 440.0, 128.0
    x = rect.x + rect.width - UI_CONFIG.border_size - w
    y = rect.y + rect.height - UI_CONFIG.border_size - UI_CONFIG.button_size - 24.0 - h
    box = rl.Rectangle(x, y, w, h)
    # Left 70% toggles OFF -> SHADOW -> INTENT -> OFF; right 30% toggles VOICE ON/OFF
    self._et_mode_rect = rl.Rectangle(x, y, w * 0.68, h)
    self._et_voice_rect = rl.Rectangle(x + w * 0.68, y, w * 0.32, h)

    if not enabled:
      bg, border = rl.Color(15, 20, 28, 175), rl.Color(95, 110, 128, 190)
      title_txt, title_col = 'EASY TRIP: OFF', rl.Color(195, 208, 222, 255)
      sub_txt = 'Tap here -> SHADOW / INTENT'
    elif mode == 'INTENT':
      bg, border = rl.Color(16, 48, 38, 225), rl.Color(42, 232, 165, 255)
      title_txt, title_col = 'EASY TRIP · INTENT', rl.Color(115, 250, 195, 255)
      sub_txt = dest[:26] if dest else 'No dest · pick parked'
    else:
      bg, border = rl.Color(14, 34, 58, 220), rl.Color(65, 185, 245, 255)
      title_txt, title_col = 'EASY TRIP · SHADOW', rl.Color(135, 220, 255, 255)
      sub_txt = dest[:26] if dest else 'No dest · pick parked'

    et_live = self._et_ctx.get('easy_trip') if isinstance(self._et_ctx.get('easy_trip'), dict) else {}
    auth = et_live.get('assistant_authority') if isinstance(et_live.get('assistant_authority'), dict) else {}
    auth_st = str(auth.get('state') or '')
    if enabled and mode == 'INTENT' and auth_st:
      _auth_map = {
        'TURN_ACTIVE': ('TURN ACTIVE', rl.Color(65, 255, 165, 255)),
        'TURN_AUTHORIZED': ('TURN READY', rl.Color(115, 250, 195, 255)),
        'EXIT_CORRIDOR': ('EXIT CORRIDOR', rl.Color(95, 235, 255, 255)),
        'ON_RAMP_MERGE': ('RAMP SIGNAL', rl.Color(95, 235, 255, 255)),
        'BLINKING_WAIT_LAMP': ('BLINKING...', rl.Color(255, 215, 95, 255)),
        'DRIVER_OVERRIDE': ('OVERRIDE', rl.Color(255, 165, 85, 255)),
        'WAITING_PARAM': ('PARAM OFF', rl.Color(255, 120, 95, 255)),
        'BLOCKED': ('BLOCKED', rl.Color(255, 120, 95, 255)),
      }
      if auth_st in _auth_map:
        _lbl, title_col = _auth_map[auth_st]
        title_txt = f'EASY TRIP · {_lbl}'
    dist_m = (et_live.get('destination') or {}).get('distance_m') if isinstance(et_live.get('destination'), dict) else None
    if enabled and isinstance(dist_m, (int, float)) and dist_m > 0:
      sub_txt = f'{sub_txt[:18]} · {dist_m / 1609.34:.1f} mi'

    rl.draw_rectangle_rounded(box, 0.18, 8, bg)
    rl.draw_rectangle_rounded_lines_ex(box, 0.18, 8, 3, border)
    rl.draw_text_ex(self._font_bold, title_txt, rl.Vector2(x + 18, y + 18), 24, 0, title_col)
    rl.draw_text_ex(self._font_medium, sub_txt, rl.Vector2(x + 18, y + 54), 22, 0, rl.Color(225, 234, 244, 255))
    rl.draw_text_ex(self._font_medium, 'Tap: cycle mode', rl.Vector2(x + 18, y + 88), 18, 0, rl.Color(150, 175, 196, 255))

    # Divider + Voice chip
    vx = x + w * 0.68
    rl.draw_line_ex(rl.Vector2(vx, y + 14), rl.Vector2(vx, y + h - 14), 2, rl.Color(120, 145, 165, 140))
    v_col = rl.Color(75, 215, 255, 255) if voice_on else rl.Color(140, 152, 164, 255)
    rl.draw_text_ex(self._font_bold, 'VOICE', rl.Vector2(vx + 26, y + 24), 22, 0, v_col)
    rl.draw_text_ex(self._font_bold, 'ON' if voice_on else 'OFF', rl.Vector2(vx + (42 if voice_on else 36), y + 56), 28, 0, v_col)
    rl.draw_text_ex(self._font_medium, 'tap', rl.Vector2(vx + 48, y + 90), 18, 0, rl.Color(150, 175, 196, 255))

  def _draw_nav_view(self, rect):
    self._update_nav_view()
    if self._nav_view is None:
      return

    direction, away, title, detail = self._nav_view

    # Navigation and driving intent share one compact left-side column.
    width = min(700, rect.width - 120)
    height = 440
    box = rl.Rectangle(
      rect.x + 60,
      rect.y + 40,
      width,
      height,
    )

    _warn_amb = bool(getattr(self, '_nav_warn_amber', False))
    _accent = rl.Color(255, 196, 42, 255) if _warn_amb else COLORS.BTN_ACTIVE
    _bg = rl.Color(52, 32, 0, 235) if _warn_amb else rl.Color(0, 0, 0, 220)
    rl.draw_rectangle_rounded(box, .12, 8, _bg)
    rl.draw_rectangle_rounded_lines_ex(box, .12, 8, 6 if _warn_amb else 5, _accent)

    # Large direction and distance are the two glance-readable elements.
    rl.draw_text_ex(
      self._font_bold,
      ({'LEFT': '<  LEFT', 'RIGHT': 'RIGHT  >'}.get(direction, direction))[:12],
      rl.Vector2(box.x + 24, box.y + 14),
      44, 0, COLORS.WHITE,
    )

    rl.draw_text_ex(
      self._font_bold,
      away[:20],
      rl.Vector2(box.x + 24, box.y + 62),
      44, 0, _accent,
    )

    # Street/maneuver description.
    rl.draw_text_ex(
      self._font_semi_bold,
      title[:34],
      rl.Vector2(box.x + 24, box.y + 111),
      self._fit_text(self._font_semi_bold, title[:34], 28, width - 48), 0, COLORS.WHITE,
    )

    # Navigation/signal state.
    rl.draw_text_ex(
      self._font_medium,
      detail[:46],
      rl.Vector2(box.x + 24, box.y + 151),
      self._fit_text(self._font_medium, detail[:46], 22, width - 48), 0, COLORS.GREY,
    )

    # Map/stop information.
    rl.draw_text_ex(
      self._font_medium,
      self._nav_map[:48],
      rl.Vector2(box.x + 24, box.y + 184),
      22, 0, COLORS.GREY,
    )

    now = time.monotonic()
    if now - self._nav_debug_written >= 2:
      self._nav_debug_written = now
      try:
        path = '/dev/shm/nap_nav_ui_status.json'
        with open(path + '.tmp', 'w') as stream:
          json.dump({
            'time': now,
            'state': direction,
            'route_visible': direction not in ('NAVIGATION', 'NAV PAUSED'),
          }, stream)
        os.replace(path + '.tmp', path)
      except OSError:
        pass

  def _safe_write_param(self, key: str, val: int) -> None:
    if _params is None: return
    self._ignore_param_reads_until = self._last_param_check_frame + 60
    try:
      _params.put_nonblocking(key, int(val))
    except Exception:
      try: _params.put(key, int(val))
      except Exception: pass

  def _update_params(self) -> None:
    if _params is None: return
    if self._last_param_check_frame < self._ignore_param_reads_until: return
    try:
      d_raw = _params.get(FOLLOW_KEY_STR)
      if d_raw is not None:
        val = int(d_raw)
        if 1 <= val <= 7: self.follow_dist = val
      p_raw = _params.get(PERSONALITY_KEY)
      if p_raw is not None:
        val = int(p_raw)
        if 0 <= val <= 2: self.personality = val
    except Exception: pass

  def _set_dist(self, change: int) -> None:
    new_val = max(1, min(7, self.follow_dist + change))
    if new_val != self.follow_dist:
      self.follow_dist = new_val
      self._safe_write_param(FOLLOW_KEY_STR, self.follow_dist)

  def _set_pers(self, change: int) -> None:
    new_val = max(0, min(2, int(self.personality) + int(change)))

    if new_val != int(self.personality):
      try:
        # This is the same persistent parameter used by Settings/selfdrived.
        Params().put(PERSONALITY_KEY, int(new_val))
        self.personality = new_val
        print(f"[HUD] LongitudinalPersonality -> {new_val}")
      except Exception as e:
        print(f"[HUD] Failed to write LongitudinalPersonality: {e}")

  def _update_state(self) -> None:
    self._last_param_check_frame += 1
    if self._last_param_check_frame % 15 == 0: self._update_params()
    sm = ui_state.sm
    if sm.recv_frame["carState"] < ui_state.started_frame:
      self.is_cruise_set = False; self.set_speed = SET_SPEED_NA; self.speed = 0.0; return
    controls_state = sm['controlsState']; car_state = sm['carState']
    v_cruise_cluster = car_state.vCruiseCluster
    self.set_speed = controls_state.vCruiseDEPRECATED if v_cruise_cluster == 0.0 else v_cruise_cluster
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA
    self.is_cruise_available = self.set_speed != -1
    if self.is_cruise_set and not ui_state.is_metric: self.set_speed *= KM_TO_MILE
    v_ego_cluster = car_state.vEgoCluster
    self.v_ego_cluster_seen = self.v_ego_cluster_seen or v_ego_cluster != 0.0
    v_ego = v_ego_cluster if self.v_ego_cluster_seen else car_state.vEgo
    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    self._v_ego_mps = max(0.0, float(v_ego))
    self.speed = max(0.0, v_ego * speed_conversion)
    self._update_pip_telemetry(sm, car_state, controls_state)
    self._update_intent(sm, speed_conversion)

  def _update_intent(self, sm, speed_conversion) -> None:
    try:
      plan_fresh = (sm.valid['longitudinalPlan'] and sm.alive['longitudinalPlan']
                    and sm.recv_frame['longitudinalPlan'] >= ui_state.started_frame)
      control_fresh = (sm.valid['carControl'] and sm.alive['carControl']
                       and sm.recv_frame['carControl'] >= ui_state.started_frame)
      radar_fresh = (sm.valid['radarState'] and sm.alive['radarState']
                     and sm.recv_frame['radarState'] >= ui_state.started_frame)

      plan = sm['longitudinalPlan'] if plan_fresh else None
      control = sm['carControl'] if control_fresh else None
      car_state = sm['carState']
      ss_fresh = (sm.valid['selfdriveState'] and sm.alive['selfdriveState']
                  and sm.recv_frame['selfdriveState'] >= ui_state.started_frame)
      ss = sm['selfdriveState'] if ss_fresh else None
      now = time.monotonic()
      # Re-read a cached turn decision when the model advances past its
      # pairing window. Never extend the lifetime of an old decision.
      cached = getattr(self, '_hud_nav_cached', {})
      frame = cached.get('frame_id')
      updated_model = (cached.get('city_turns_enabled') is True and type(frame) is int
                       and cached.get('manual_turn_direction') in (1, 2)
                       and abs(sm['modelV2'].frameId - frame) > 2)
      if (updated_model and getattr(self, '_hud_retry_frame', None) != sm['modelV2'].frameId
          or now - getattr(self, '_hud_nav_read_t', -1e9) >= 0.05):
        self._hud_retry_frame = sm['modelV2'].frameId
        self._hud_nav_read_t = now
        self._hud_nav_cached = self._read_nav_file('/dev/shm/nap_navigation_decision.json', now, 'received_mono', .6) or {}
      decision = getattr(self, '_hud_nav_cached', {})

      source = str(plan.longitudinalPlanSource) if plan is not None else 'cruise'
      should_stop = bool(plan.shouldStop) if plan is not None else False
      accel = float(control.actuators.accel) if control is not None else (
        float(plan.aTarget) if plan is not None else 0.0
      )
      stopping = str(sm['controlsState'].longControlState) == 'stopping'
      lat_active = bool(control.latActive) if control is not None else False
      long_active = bool(control.longActive) if control is not None else False
      steer_fault = bool(getattr(car_state, 'steerFaultPermanent', False)
                         or getattr(car_state, 'steerFaultTemporary', False))

      self._intent_target = None
      if plan is not None:
        speeds = [float(v) for v in plan.speeds if float(v) >= 0.0]
        if speeds:
          # End of the published horizon communicates where the plan is
          # heading without replacing the existing cruise/set-speed display.
          self._intent_target = speeds[-1] * speed_conversion

      self._intent_lead = None
      if radar_fresh:
        radar = sm['radarState']
        lead = radar.leadOne
        if lead.status and float(lead.dRel) >= 0.0:
          self._intent_lead = float(lead.dRel) * 3.28084

      self._intent_target_label = 'PLAN'
      self._intent_accel = accel
      if now - getattr(self, '_hud_city_pref_t', -1e9) >= 1.0:
        self._hud_city_pref_t = now
        from openpilot.selfdrive.controls.lib.turn_context import city_turns_enabled
        self._hud_city_enabled = bool(_params is not None and city_turns_enabled(_params))
      city_status = None
      if getattr(self, '_hud_city_enabled', False):
        from openpilot.selfdrive.controls.lib.city_turn_policy import driver_feedback
        if now - getattr(self, '_hud_turn_long_t', -1e9) >= 0.05:
          self._hud_turn_long_t = now
          self._hud_turn_long = self._read_nav_file('/dev/shm/nap_turn_longitudinal.json', now, 'producer_mono', .15) or {}
        status = getattr(self, '_hud_turn_long', {})
        city_status = driver_feedback(car_state, control, sm['modelV2'], decision, status, now,
          city_enabled=True, valid=bool(control_fresh and plan_fresh), should_stop=should_stop)
        if city_status is not None and city_status.get('target_mps') is not None:
          self._intent_target = city_status['target_mps'] * speed_conversion
          self._intent_target_label = 'TURN MAX'

      view = classify_turn_hud(
        enabled=ui_state.engaged,
        gas=bool(car_state.gasPressed),
        brake=bool(car_state.brakePressed or getattr(car_state, 'brake', 0.) > 0.),
        steering=bool(car_state.steeringPressed),
        left_blinker=bool(car_state.leftBlinker),
        right_blinker=bool(car_state.rightBlinker),
        decision=decision,
        should_stop=should_stop,
        stopping=stopping,
        source=source,
        accel=accel,
        lead_distance=self._intent_lead,
        lat_active=lat_active,
        long_active=long_active,
        steer_fault=steer_fault,
        city_status=city_status,
        alert_text1=(ss.alertText1 if ss is not None else ''),
        alert_text2=(ss.alertText2 if ss is not None else ''),
        alert_status=(ss.alertStatus if ss is not None else ''),
      )
      self._intent_title = view['title']
      self._intent_source = view['source']
      self._intent_detail = view['detail']
      self._intent_kind = view['kind']
      self._intent_steer_label = view['steer_label']
      self._intent_steer_kind = view['steer_kind']
      self._intent_speed_label = view['speed_label']
      self._intent_speed_kind = view['speed_kind']
      self._intent_takeover = view['takeover_active']
      if not long_active:
        self._intent_target = None
        self._intent_accel = None
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      self._intent_title = 'INTENT UNAVAILABLE'
      self._intent_source = 'WAITING'
      self._intent_detail = 'Waiting for fresh planner data'
      self._intent_kind = 'idle'
      self._intent_steer_label = 'UNAVAILABLE'
      self._intent_steer_kind = 'idle'
      self._intent_speed_label = 'UNAVAILABLE'
      self._intent_speed_kind = 'idle'
      self._intent_takeover = False
      self._intent_target = None
      self._intent_accel = None
      self._intent_lead = None

  def _draw_intent_view(self, rect: rl.Rectangle) -> None:
    colors = {
      'idle': rl.Color(145, 155, 149, 255),
      'driver': rl.Color(255, 190, 80, 255),
      'stop': rl.Color(255, 105, 95, 255),
      'takeover': rl.Color(255, 105, 95, 255),
      'turn': rl.Color(190, 125, 255, 255),
      'lead': rl.Color(80, 205, 255, 255),
      'model': rl.Color(70, 220, 225, 255),
      'slow': rl.Color(255, 190, 80, 255),
      'cruise': COLORS.BTN_ACTIVE,
    }
    accent = colors.get(self._intent_kind, COLORS.WHITE)
    width = min(700, rect.width - 120)
    height = 200
    top = 280 if self._nav_view is not None else 40
    box = rl.Rectangle(rect.x + 60, rect.y + top, width, height)

    if self._nav_view is None:
      rl.draw_rectangle_rounded(box, .10, 10, rl.Color(0, 0, 0, 220))
      rl.draw_rectangle_rounded_lines_ex(box, .10, 10, 5, accent)
    elif getattr(self, '_intent_takeover', False) or self._intent_kind == 'takeover':
      rl.draw_rectangle_rounded_lines_ex(box, .10, 10, 6, accent)
    rl.draw_rectangle_rounded(
      rl.Rectangle(box.x + 16, box.y + 18, 10, box.height - 36),
      .8, 8, accent,
    )

    # Never mask takeover, driver override, or stop warnings with a nav label.
    title = ('TURN REQUESTED'
             if self._nav_view is not None and self._intent_source == 'NAVIGATION' and self._intent_kind == 'turn'
             else self._intent_title[:26])
    rl.draw_text_ex(self._font_bold, title,
                    rl.Vector2(box.x + 38, box.y + 12), self._fit_text(self._font_bold, title, 40, width - 76), 0, accent)

    # Separate glance-readable steering and speed status chips.
    chip_gap = 12
    chip_w = (width - 76 - chip_gap) / 2
    chip_y = box.y + 60
    steer_text = f'STEER: {getattr(self, "_intent_steer_label", "OFF")}'[:22]
    speed_text = f'SPEED: {getattr(self, "_intent_speed_label", "READY")}'[:22]
    steer_color = colors.get(getattr(self, '_intent_steer_kind', 'idle'), COLORS.WHITE)
    speed_color = colors.get(getattr(self, '_intent_speed_kind', 'idle'), COLORS.WHITE)
    for idx, (label, col) in enumerate(((steer_text, steer_color), (speed_text, speed_color))):
      cx = box.x + 38 + idx * (chip_w + chip_gap)
      chip = rl.Rectangle(cx, chip_y, chip_w, 34)
      rl.draw_rectangle_rounded(chip, .35, 8, rl.Color(col.r, col.g, col.b, 85))
      rl.draw_rectangle_rounded_lines_ex(chip, .35, 8, 2, col)
      fsize = self._fit_text(self._font_semi_bold, label, 20, chip_w - 18)
      rl.draw_text_ex(self._font_semi_bold, label, rl.Vector2(cx + 9, chip_y + 7), fsize, 0, col)

    source_text = self._intent_source[:18]
    source_w = measure_text_cached(self._font_semi_bold, source_text, 20).x + 24
    source_box = rl.Rectangle(box.x + 38, box.y + 106, source_w, 30)
    rl.draw_rectangle_rounded(source_box, .45, 8, rl.Color(accent.r, accent.g, accent.b, 95))
    rl.draw_text_ex(self._font_semi_bold, source_text,
                    rl.Vector2(source_box.x + 12, source_box.y + 5), 20, 0, accent)

    detail_x = source_box.x + source_w + 12
    detail_w = max(40, width - 38 - (detail_x - box.x))
    detail_text = self._intent_detail[:46]
    rl.draw_text_ex(self._font_medium, detail_text,
                    rl.Vector2(detail_x, box.y + 109), self._fit_text(self._font_medium, detail_text, 22, detail_w), 0, COLORS.GREY)

    metrics = []
    if self._intent_target is not None:
      unit = 'KM/H' if ui_state.is_metric else 'MPH'
      metrics.append(f'{getattr(self, "_intent_target_label", "PLAN")} {round(self._intent_target):.0f} {unit}')
    if self._intent_accel is None:
      if self._intent_speed_kind == 'driver':
        metrics.append('MANUAL SPEED')
    elif self._intent_accel <= -0.05:
      metrics.append(f'DECEL {self._intent_accel:.1f} m/s²')
    elif self._intent_accel >= 0.05:
      metrics.append(f'ACCEL {self._intent_accel:.1f} m/s²')
    else:
      metrics.append('HOLDING SPEED')
    if self._intent_lead is not None and self._intent_source != 'LEAD':
      metrics.append(f'LEAD {self._intent_lead:.0f} FT')
    rl.draw_text_ex(self._font_semi_bold, '   ·   '.join(metrics)[:64],
                    rl.Vector2(box.x + 38, box.y + 160), self._fit_text(self._font_semi_bold, '   ·   '.join(metrics)[:64], 23, width - 190), 0, COLORS.WHITE)
    hint = 'TAP: BIG INFO'
    hw = measure_text_cached(self._font_medium, hint, 17).x
    rl.draw_text_ex(self._font_medium, hint, rl.Vector2(box.x + width - hw - 18, box.y + height - 28), 17, 0, rl.Color(170, 185, 200, 210))
    if self._nav_view is not None:
      self._info_card_rect = rl.Rectangle(rect.x + 60, rect.y + 40, width, 440)
    else:
      self._info_card_rect = rl.Rectangle(box.x, box.y, box.width, box.height)

  def _draw_engagement_stats(self, rect: rl.Rectangle) -> None:
    stats = ui_state.engagement_stats
    if not stats.show_onroad:
      return
    snapshot = stats.snapshot()
    text = hud_text(snapshot)
    width = min(570., rect.width / 2 - 250.)
    if width < 400.:
      return
    box = rl.Rectangle(rect.x + 60., rect.y + rect.height - 82., width, 58.)
    rl.draw_rectangle_rounded(box, .25, 8, rl.Color(0, 0, 0, 185))
    size = 30
    extent = measure_text_cached(self._font_medium, text, size)
    if extent.x > width - 36.:
      size = size * (width - 36.) / extent.x
      extent = measure_text_cached(self._font_medium, text, size)
    rl.draw_text_ex(self._font_medium, text,
                    rl.Vector2(box.x + 18., box.y + (box.height - extent.y) / 2.),
                    size, 0, COLORS.WHITE_TRANSLUCENT)

  def get_pip_camera_rect(self, rect: rl.Rectangle) -> rl.Rectangle:
    pip_w = min(820.0, rect.width * 0.40)
    pip_h = pip_w * 0.54
    return rl.Rectangle(rect.x + rect.width - pip_w - 40.0, rect.y + 40.0, pip_w, pip_h)

  def _update_pip_telemetry(self, sm, car_state, controls_state) -> None:
    try:
      self._pip_steer_deg = float(car_state.steeringAngleDeg)
    except Exception:
      self._pip_steer_deg = 0.0
    try:
      self._pip_des_k = float(controls_state.desiredCurvature)
      ls = controls_state.lateralControlState
      if ls.which() == 'angleState':
        self._pip_steer_des_deg = float(ls.angleState.steeringAngleDesiredDeg)
        self._pip_steer_sat = bool(ls.angleState.saturated)
      else:
        self._pip_steer_des_deg = self._pip_steer_deg
        self._pip_steer_sat = False
    except Exception:
      self._pip_steer_des_deg = self._pip_steer_deg
      self._pip_steer_sat = False
      self._pip_des_k = 0.0
    try:
      if sm.valid['modelV2']:
        mv = sm['modelV2']
        self._pip_mod_k = float(mv.action.desiredCurvature)
        probs = list(mv.laneLineProbs)
        if len(probs) >= 3:
          self._pip_lane_l = max(0.0, min(1.0, float(probs[1])))
          self._pip_lane_r = max(0.0, min(1.0, float(probs[2])))
    except Exception:
      pass
    try:
      if sm.valid['radarState']:
        l1 = sm['radarState'].leadOne
        self._pip_lead_ok = bool(l1.status)
        self._pip_lead_d_m = max(0.0, float(l1.dRel)) if self._pip_lead_ok else 0.0
        self._pip_lead_v_mps = max(0.0, float(l1.vLead)) if self._pip_lead_ok else 0.0
      else:
        self._pip_lead_ok = False
    except Exception:
      self._pip_lead_ok = False
    try:
      self._pip_exp_mode = bool(sm['selfdriveState'].experimentalMode)
    except Exception:
      self._pip_exp_mode = False
    try:
      lp = sm['longitudinalPlan']
      if lp.shouldStop:
        self._pip_speed_owner = 'STOP'
      else:
        src_s = str(lp.longitudinalPlanSource).lower()
        if 'lead' in src_s:
          self._pip_speed_owner = 'LEAD'
        elif 'e2e' in src_s:
          self._pip_speed_owner = 'MODEL'
        else:
          self._pip_speed_owner = 'CRUISE'
    except Exception:
      self._pip_speed_owner = 'CRUISE'

  def _draw_pip_lane_card(self, box: rl.Rectangle, draw_frame: bool = True) -> None:
    if draw_frame:
      rl.draw_rectangle_rounded(box, 0.09, 8, rl.Color(20, 25, 32, 255))
      rl.draw_rectangle_rounded_lines_ex(box, 0.09, 8, 3, rl.Color(65, 80, 98, 255))
    rl.draw_text_ex(self._font_semi_bold, 'LANE LINES', rl.Vector2(box.x + 22, box.y + 14), 24, 0, COLORS.GREY)

    l_ok = self._pip_lane_l >= 0.85
    r_ok = self._pip_lane_r >= 0.85
    if l_ok and r_ok:
      g_txt, g_col = 'BOTH', rl.Color(70, 220, 130, 255)
    elif l_ok or r_ok:
      g_txt, g_col = ('1-LINE L' if l_ok else '1-LINE R'), rl.Color(80, 205, 255, 255)
    else:
      g_txt, g_col = 'LOW CONF', rl.Color(150, 160, 170, 255)
    gw = measure_text_cached(self._font_bold, g_txt, 21).x + 20
    gp = rl.Rectangle(box.x + box.width - gw - 18, box.y + 12, gw, 30)
    rl.draw_rectangle_rounded(gp, 0.45, 6, rl.Color(g_col.r, g_col.g, g_col.b, 65))
    rl.draw_text_ex(self._font_bold, g_txt, rl.Vector2(gp.x + 10, gp.y + 4), 21, 0, g_col)

    bar_x = box.x + 62
    bar_w = box.width - 170
    bar_h = 26
    for idx, (lbl, prob) in enumerate((('L', self._pip_lane_l), ('R', self._pip_lane_r))):
      ry = box.y + 62 + idx * 54
      if prob >= 0.85:
        col = rl.Color(70, 220, 130, 255)
      elif prob >= 0.50:
        col = rl.Color(255, 190, 80, 255)
      else:
        col = rl.Color(115, 125, 138, 255)
      rl.draw_text_ex(self._font_bold, lbl, rl.Vector2(box.x + 24, ry - 2), 28, 0, col)
      rl.draw_rectangle_rounded(rl.Rectangle(bar_x, ry, bar_w, bar_h), 0.35, 6, rl.Color(40, 48, 60, 255))
      fw = max(0.0, min(1.0, prob)) * bar_w
      if fw > 2:
        rl.draw_rectangle_rounded(rl.Rectangle(bar_x, ry, fw, bar_h), 0.35, 6, col)
      # 0.85 guard qualification threshold tick
      tx = bar_x + 0.85 * bar_w
      rl.draw_line_ex(rl.Vector2(tx, ry - 4), rl.Vector2(tx, ry + bar_h + 4), 3, COLORS.WHITE)
      rl.draw_text_ex(self._font_bold, f'{prob:.2f}', rl.Vector2(bar_x + bar_w + 14, ry - 2), 28, 0, COLORS.WHITE)

    rl.draw_text_ex(self._font_medium, 'Guard threshold: 0.85', rl.Vector2(box.x + 22, box.y + box.height - 30), 19, 0, COLORS.GREY)

  def _draw_pip_steer_card(self, box: rl.Rectangle, draw_frame: bool = True) -> None:
    sat = self._pip_steer_sat or abs(self._pip_steer_deg) >= 340.0
    border = rl.Color(255, 105, 95, 255) if sat else rl.Color(65, 80, 98, 255)
    if draw_frame:
      rl.draw_rectangle_rounded(box, 0.09, 8, rl.Color(20, 25, 32, 255))
      rl.draw_rectangle_rounded_lines_ex(box, 0.09, 8, 3, border)
    rl.draw_text_ex(self._font_semi_bold, 'STEERING ANGLE', rl.Vector2(box.x + 22, box.y + 14), 24, 0, COLORS.GREY)

    ang_txt = f'{self._pip_steer_deg:+.0f}° / {self._pip_steer_des_deg:+.0f}°'
    aw = measure_text_cached(self._font_bold, ang_txt, 30).x
    rl.draw_text_ex(self._font_bold, ang_txt, rl.Vector2(box.x + box.width - aw - 22, box.y + 11), 30, 0,
                    rl.Color(255, 105, 95, 255) if sat else COLORS.WHITE)

    # Horizontal bar spanning -360..+360 deg (left=positive CCW? display negative left, positive right simply by signed angle)
    bar_x = box.x + 26
    bar_w = box.width - 52
    bar_y = box.y + 68
    bar_h = 30
    mid_x = bar_x + bar_w / 2.0
    rl.draw_rectangle_rounded(rl.Rectangle(bar_x, bar_y, bar_w, bar_h), 0.35, 6, rl.Color(40, 48, 60, 255))
    # Limit ticks at ends
    rl.draw_rectangle(int(bar_x), int(bar_y - 4), 5, int(bar_h + 8), rl.Color(255, 105, 95, 255))
    rl.draw_rectangle(int(bar_x + bar_w - 5), int(bar_y - 4), 5, int(bar_h + 8), rl.Color(255, 105, 95, 255))
    # Center tick
    rl.draw_line_ex(rl.Vector2(mid_x, bar_y - 5), rl.Vector2(mid_x, bar_y + bar_h + 5), 3, COLORS.GREY)

    def _ax(deg):
      return bar_x + ((max(-360.0, min(360.0, deg)) + 360.0) / 720.0) * bar_w

    act_x = _ax(self._pip_steer_deg)
    des_x = _ax(self._pip_steer_des_deg)
    # Fill from center to actual angle
    fx0, fx1 = min(mid_x, act_x), max(mid_x, act_x)
    if fx1 - fx0 > 2:
      fill_col = rl.Color(255, 105, 95, 220) if sat else rl.Color(80, 205, 255, 220)
      rl.draw_rectangle_rounded(rl.Rectangle(fx0, bar_y + 3, fx1 - fx0, bar_h - 6), 0.3, 6, fill_col)
    # Desired angle marker
    rl.draw_line_ex(rl.Vector2(des_x, bar_y - 8), rl.Vector2(des_x, bar_y + bar_h + 8), 5, rl.Color(255, 210, 90, 255))
    # Actual knob
    rl.draw_circle(int(act_x), int(bar_y + bar_h / 2), 13, COLORS.WHITE)

    rl.draw_text_ex(self._font_medium, '-360°', rl.Vector2(bar_x, bar_y + bar_h + 8), 19, 0, rl.Color(255, 130, 120, 255))
    rl.draw_text_ex(self._font_medium, '0°', rl.Vector2(mid_x - 10, bar_y + bar_h + 8), 19, 0, COLORS.GREY)
    rl.draw_text_ex(self._font_medium, '+360°', rl.Vector2(bar_x + bar_w - 58, bar_y + bar_h + 8), 19, 0, rl.Color(255, 130, 120, 255))

    diff_k = abs(self._pip_des_k - self._pip_mod_k)
    status = 'SATURATED / LIMIT' if sat else ('FALLBACK/GEO ACTIVE' if diff_k > 0.008 else 'TRACKING MODEL')
    scol = rl.Color(255, 105, 95, 255) if sat else (rl.Color(255, 190, 80, 255) if diff_k > 0.008 else rl.Color(150, 215, 255, 255))
    bot_txt = f'MOD {self._pip_mod_k:+.3f} · REQ {self._pip_des_k:+.3f}   ·   {status}'
    rl.draw_text_ex(self._font_semi_bold, bot_txt, rl.Vector2(box.x + 22, box.y + box.height - 34),
                    self._fit_text(self._font_semi_bold, bot_txt, 22, box.width - 44), 0, scol)

  def _draw_pip_gap_card(self, box: rl.Rectangle, draw_frame: bool = True) -> None:
    if draw_frame:
      rl.draw_rectangle_rounded(box, 0.14, 8, rl.Color(20, 25, 32, 255))
      rl.draw_rectangle_rounded_lines_ex(box, 0.14, 8, 3, rl.Color(65, 80, 98, 255))
    t_gap_txt, gap_dist_txt = format_follow_gap(self.follow_dist, self._v_ego_mps, ui_state.is_metric)
    t_gap_s = FOLLOW_TIME_GAPS[max(0, min(len(FOLLOW_TIME_GAPS) - 1, int(self.follow_dist) - 1))]
    target_m = t_gap_s * self._v_ego_mps + FOLLOW_STOP_DIST_M
    unit = 'KM/H' if ui_state.is_metric else 'MPH'
    d_conv = 1.0 if ui_state.is_metric else 3.28084
    d_unit = 'm' if ui_state.is_metric else 'ft'
    v_conv = 3.6 if ui_state.is_metric else 2.23694

    if self._pip_lead_ok:
      lead_d = self._pip_lead_d_m * d_conv
      lead_v = self._pip_lead_v_mps * v_conv
      ratio = self._pip_lead_d_m / max(target_m, 1.0)
      if ratio < 0.55:
        col = rl.Color(255, 105, 95, 255)
      elif ratio < 0.85:
        col = rl.Color(255, 190, 80, 255)
      else:
        col = rl.Color(70, 220, 130, 255)
      txt = f'LEAD {lead_d:.0f} {d_unit} ({lead_v:.0f} {unit})   vs   TARGET {gap_dist_txt} ({t_gap_txt})'
    else:
      ratio = 1.0
      col = rl.Color(110, 215, 255, 255)
      spd_lbl = f'{round(self.speed):.0f} {unit}' if self._v_ego_mps >= 0.5 else 'STOPPED'
      txt = f'NO LEAD   ·   DIST {self.follow_dist} · {t_gap_txt}   ·   TARGET GAP {gap_dist_txt} ({spd_lbl})'

    rl.draw_text_ex(self._font_bold, txt, rl.Vector2(box.x + 24, box.y + 12),
                    self._fit_text(self._font_bold, txt, 29, box.width - 48), 0, col)
    bx, by, bw, bh = box.x + 24, box.y + 56, box.width - 48, 22
    rl.draw_rectangle_rounded(rl.Rectangle(bx, by, bw, bh), 0.4, 6, rl.Color(40, 48, 60, 255))
    # Fill actual/target ratio (clamped to 0..1.4 scaled so 1.0 sits at 71%)
    target_px = bw * 0.72
    if self._pip_lead_ok:
      fw = max(0.0, min(1.0, (self._pip_lead_d_m / max(target_m, 1.0)) * 0.72)) * bw
      if fw > 2:
        rl.draw_rectangle_rounded(rl.Rectangle(bx, by, fw, bh), 0.4, 6, col)
    rl.draw_line_ex(rl.Vector2(bx + target_px, by - 4), rl.Vector2(bx + target_px, by + bh + 4), 4, COLORS.WHITE)

  def _render_pip_dashboard(self, rect: rl.Rectangle) -> None:
    colors = {
      'idle': rl.Color(145, 155, 149, 255),
      'driver': rl.Color(255, 190, 80, 255),
      'stop': rl.Color(255, 105, 95, 255),
      'takeover': rl.Color(255, 105, 95, 255),
      'turn': rl.Color(190, 125, 255, 255),
      'lead': rl.Color(80, 205, 255, 255),
      'model': rl.Color(70, 220, 225, 255),
      'slow': rl.Color(255, 190, 80, 255),
      'cruise': COLORS.BTN_ACTIVE,
    }
    accent = colors.get(self._intent_kind, COLORS.WHITE)
    divider = rl.Color(64, 78, 96, 190)
    pip_rect = self.get_pip_camera_rect(rect)
    self.pip_camera_rect = pip_rect

    self._update_nav_view()
    self._poll_easy_trip_hud()

    # FULL-SCREEN consolidated vehicle-status panel (maximizes comma 3X display + large readable fonts).
    self.pip_camera_rect = rl.Rectangle(0, 0, 0, 0)
    self._dist_minus_rect = rl.Rectangle(0, 0, 0, 0)
    self._dist_plus_rect = rl.Rectangle(0, 0, 0, 0)
    self._pers_minus_rect = rl.Rectangle(0, 0, 0, 0)
    self._pers_plus_rect = rl.Rectangle(0, 0, 0, 0)
    left_x = rect.x + 14.0
    left_w = rect.width - 28.0
    panel_y = rect.y + 14.0
    panel_h = rect.height - 28.0
    panel = rl.Rectangle(left_x, panel_y, left_w, panel_h)
    self._intent_card_rect = panel
    self._info_card_rect = panel
    rl.draw_rectangle_rounded(panel, 0.025, 12, rl.Color(14, 20, 28, 250))
    rl.draw_rectangle_rounded_lines_ex(panel, 0.025, 12, 5, accent)

    # ── Band 1 (24%): Driving Intent + Giant Speed / MAX / Exp + Back pill ──
    b1_h = panel_h * 0.235
    rl.draw_rectangle_rounded(rl.Rectangle(left_x + 16, panel_y + 18, 12, b1_h - 36), 0.8, 6, accent)
    title = ('TURN REQUESTED'
             if self._nav_view is not None and self._intent_source == 'NAVIGATION' and self._intent_kind == 'turn'
             else self._intent_title[:28])

    # Right cluster inside Band 1: EXP button, MAX, giant live speed, Mode/Owner tags
    spd_txt = str(round(self.speed))
    u_txt = tr("km/h") if ui_state.is_metric else tr("mph")
    right_edge = left_x + left_w - 28.0
    exp_sz = 128.0
    exp_x = right_edge - exp_sz
    exp_y = panel_y + 22.0
    self._exp_button.render(rl.Rectangle(exp_x, exp_y, exp_sz, exp_sz))

    # MAX set speed box
    max_right = exp_x - 22.0
    if self.is_cruise_available:
      sw = 152.0
      sh = 132.0
      sx = max_right - sw
      sy = panel_y + 20.0
      s_rect = rl.Rectangle(sx, sy, sw, sh)
      rl.draw_rectangle_rounded(s_rect, 0.26, 10, COLORS.BLACK_TRANSLUCENT)
      rl.draw_rectangle_rounded_lines_ex(s_rect, 0.26, 10, 5, COLORS.BORDER_TRANSLUCENT)
      max_color = COLORS.GREY
      set_speed_color = COLORS.DARK_GREY
      if self.is_cruise_set:
        set_speed_color = COLORS.WHITE
        if ui_state.status == UIStatus.ENGAGED: max_color = COLORS.ENGAGED
        elif ui_state.status == UIStatus.DISENGAGED: max_color = COLORS.DISENGAGED
        elif ui_state.status == UIStatus.OVERRIDE: max_color = COLORS.OVERRIDE
      max_text = tr("MAX")
      mw_m = measure_text_cached(self._font_semi_bold, max_text, 28).x
      rl.draw_text_ex(self._font_semi_bold, max_text, rl.Vector2(sx + (sw - mw_m) / 2, sy + 14), 28, 0, max_color)
      set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(self.set_speed))
      stw = measure_text_cached(self._font_bold, set_speed_text, 64).x
      rl.draw_text_ex(self._font_bold, set_speed_text, rl.Vector2(sx + (sw - stw) / 2, sy + 52), 64, 0, set_speed_color)
      spd_right = sx - 28.0
    else:
      spd_right = max_right - 12.0

    spd_sz = measure_text_cached(self._font_bold, spd_txt, 118)
    u_sz = measure_text_cached(self._font_medium, u_txt, 34)
    spd_x = spd_right - spd_sz.x
    rl.draw_text_ex(self._font_bold, spd_txt, rl.Vector2(spd_x, panel_y + 10), 118, 0, COLORS.WHITE)
    rl.draw_text_ex(self._font_medium, u_txt, rl.Vector2(spd_right - u_sz.x, panel_y + 120), 34, 0, COLORS.WHITE_TRANSLUCENT)

    # Mode + Owner tags on row below speed/exp inside Band 1
    m_txt = 'EXP' if self._pip_exp_mode else 'CHILL'
    m_col = rl.Color(255, 165, 60, 255) if self._pip_exp_mode else rl.Color(70, 220, 130, 255)
    o_txt = f'{self._pip_speed_owner}'[:12]
    o_col = rl.Color(80, 205, 255, 255) if self._pip_speed_owner != 'STOP' else rl.Color(255, 105, 95, 255)
    mw_p = measure_text_cached(self._font_bold, m_txt, 28).x + 34
    ow_p = measure_text_cached(self._font_bold, o_txt, 28).x + 34
    tag_x = right_edge - ow_p - 12 - mw_p
    rl.draw_rectangle_rounded(rl.Rectangle(tag_x, panel_y + 168, mw_p, 48), 0.35, 8, rl.Color(m_col.r, m_col.g, m_col.b, 65))
    rl.draw_text_ex(self._font_bold, m_txt, rl.Vector2(tag_x + 17, panel_y + 178), 28, 0, m_col)
    rl.draw_rectangle_rounded(rl.Rectangle(tag_x + mw_p + 12, panel_y + 168, ow_p, 48), 0.35, 8, rl.Color(o_col.r, o_col.g, o_col.b, 65))
    rl.draw_text_ex(self._font_bold, o_txt, rl.Vector2(tag_x + mw_p + 29, panel_y + 178), 28, 0, o_col)

    title_max_w = max(360.0, spd_x - (left_x + 48) - 28)
    rl.draw_text_ex(self._font_bold, title, rl.Vector2(left_x + 48, panel_y + 16),
                    self._fit_text(self._font_bold, title, 76, title_max_w), 0, accent)

    chip_y = panel_y + 104.0
    chip_w = min(460.0, (title_max_w - 20.0) / 2.0)
    steer_text = f'STEER: {getattr(self, "_intent_steer_label", "OFF")}'[:24]
    speed_text = f'SPEED: {getattr(self, "_intent_speed_label", "READY")}'[:24]
    steer_col = colors.get(getattr(self, '_intent_steer_kind', 'idle'), COLORS.WHITE)
    speed_col = colors.get(getattr(self, '_intent_speed_kind', 'idle'), COLORS.WHITE)
    for idx, (label, col) in enumerate(((steer_text, steer_col), (speed_text, speed_col))):
      cx = left_x + 48.0 + idx * (chip_w + 20.0)
      chip = rl.Rectangle(cx, chip_y, chip_w, 60.0)
      rl.draw_rectangle_rounded(chip, 0.25, 8, rl.Color(col.r, col.g, col.b, 60))
      rl.draw_rectangle_rounded_lines_ex(chip, 0.25, 8, 3, col)
      fs = self._fit_text(self._font_semi_bold, label, 36, chip_w - 26)
      th = measure_text_cached(self._font_semi_bold, label, fs).y
      rl.draw_text_ex(self._font_semi_bold, label, rl.Vector2(cx + 14, chip_y + (60.0 - th) / 2), fs, 0, col)

    det_y = panel_y + 178.0
    src_txt = self._intent_source[:18]
    sw_box = measure_text_cached(self._font_semi_bold, src_txt, 28).x + 30
    rl.draw_rectangle_rounded(rl.Rectangle(left_x + 48, det_y, sw_box, 42), 0.35, 8, rl.Color(accent.r, accent.g, accent.b, 85))
    rl.draw_text_ex(self._font_semi_bold, src_txt, rl.Vector2(left_x + 63, det_y + 7), 28, 0, accent)
    dx = left_x + 48 + sw_box + 18
    rl.draw_text_ex(self._font_medium, self._intent_detail[:68], rl.Vector2(dx, det_y + 6),
                    self._fit_text(self._font_medium, self._intent_detail[:68], 32, tag_x - dx - 20), 0, COLORS.GREY)

    # ── Hairline Divider 1 ──
    y2 = panel_y + b1_h
    rl.draw_line_ex(rl.Vector2(left_x + 22, y2), rl.Vector2(left_x + left_w - 22, y2), 3, divider)

    # ── Band 2 (20%): Full-width Navigation & Easy Trip Controls ──
    b2_h = panel_h * 0.205
    cfg = self._et_cfg or {}
    et_on = bool(cfg.get('enabled'))
    et_mode = 'INTENT' if cfg.get('mode') == 'intent' else 'SHADOW'
    v_on = bool(cfg.get('voice_intent_enabled'))
    dest = str(cfg.get('destination_text') or '').strip()
    et_live = self._et_ctx.get('easy_trip') if isinstance(self._et_ctx.get('easy_trip'), dict) else {}
    dist_m = (et_live.get('destination') or {}).get('distance_m') if isinstance(et_live.get('destination'), dict) else None
    r_stat = str(et_live.get('route_status') or '').replace('_', ' ')
    auth_live = et_live.get('assistant_authority') if isinstance(et_live.get('assistant_authority'), dict) else {}
    auth_reason = str(auth_live.get('reason') or '') if et_mode == 'INTENT' else ''
    se_live = et_live.get('speed_engine') if isinstance(et_live.get('speed_engine'), dict) else {}
    se_state = str(se_live.get('state') or '')
    se_tag = (
      'BRAKE READY' if se_live.get('driver_brake_alert') else
      'DRIVER LONG' if se_state == 'DRIVER_YIELD' else
      'STOP COAST' if se_state == 'STOP_COAST' else
      'DECEL' if se_state == 'PREPARE_DECEL' else
      'HOLD TURN' if se_state == 'MANEUVER_HOLD' else
      'RAMP BOOST' if se_state == 'ON_RAMP_BOOST' else
      'RECOVERING' if se_state == 'RECOVER_ACCEL' else ''
    )
    nav_split_x = left_x + left_w * 0.72
    _warn_amb = bool(getattr(self, '_nav_warn_amber', False))
    _amb = rl.Color(255, 196, 42, 255)
    if _warn_amb:
      rl.draw_rectangle_rounded(rl.Rectangle(left_x + 12, y2 + 6, nav_split_x - left_x - 24, b2_h - 12), 0.08, 8, rl.Color(68, 42, 0, 210))

    if self._nav_view is not None:
      direction, away, n_title, n_detail = self._nav_view
      dir_txt = ({'LEFT': '<  LEFT', 'RIGHT': 'RIGHT  >'}.get(direction, direction))[:14]
      head_txt = f"{dir_txt}   {away[:16]}"
      head_col = _amb if (_warn_amb or direction == 'NAV PAUSED') else COLORS.BTN_ACTIVE
      sub1 = n_title[:56]
      sub2 = (f"{se_tag} · {n_detail}" if se_tag else n_detail)[:68]
    elif et_on:
      head_txt = f"EASY TRIP · {et_mode}"
      head_col = rl.Color(115, 250, 195, 255) if et_mode == 'INTENT' else rl.Color(135, 220, 255, 255)
      dist_txt = f" · {dist_m / 1609.34:.1f} mi" if isinstance(dist_m, (int, float)) and dist_m > 0 else ""
      sub1 = f"{dest or 'No destination selected'}{dist_txt}"
      _parts = [x for x in (se_tag, auth_reason, f"Route: {r_stat or 'ready'}", self._nav_map) if x]
      sub2 = "  ·  ".join(_parts)[:78]
    else:
      head_txt = "NAVIGATION & EASY TRIP"
      head_col = rl.Color(175, 190, 206, 255)
      sub1 = "Easy Trip is OFF — tap button on right to enable"
      sub2 = "Pick destinations on the home EASY TRIP screen"

    rl.draw_text_ex(self._font_bold, head_txt, rl.Vector2(left_x + 36, y2 + 18),
                    self._fit_text(self._font_bold, head_txt, 58, nav_split_x - left_x - 60), 0, head_col)
    rl.draw_text_ex(self._font_semi_bold, sub1, rl.Vector2(left_x + 36, y2 + 92),
                    self._fit_text(self._font_semi_bold, sub1, 38, nav_split_x - left_x - 60), 0, COLORS.WHITE)
    rl.draw_text_ex(self._font_medium, sub2, rl.Vector2(left_x + 36, y2 + 144),
                    self._fit_text(self._font_medium, sub2, 32, nav_split_x - left_x - 60), 0, _amb if _warn_amb else COLORS.GREY)

    rl.draw_line_ex(rl.Vector2(nav_split_x, y2 + 18), rl.Vector2(nav_split_x, y2 + b2_h - 18), 3, divider)
    btn_x = nav_split_x + 24
    btn_w = left_x + left_w - btn_x - 28
    bh = (b2_h - 52.0) / 2.0
    self._et_mode_rect = rl.Rectangle(btn_x, y2 + 18, btn_w, bh)
    self._et_voice_rect = rl.Rectangle(btn_x, y2 + 34 + bh, btn_w, bh)
    m_bg = rl.Color(24, 152, 118, 240) if (et_on and et_mode == 'INTENT') else (rl.Color(30, 102, 158, 240) if et_on else rl.Color(42, 52, 66, 240))
    v_bg = rl.Color(40, 128, 198, 240) if v_on else rl.Color(42, 52, 66, 240)
    rl.draw_rectangle_rounded(self._et_mode_rect, 0.22, 8, m_bg)
    rl.draw_rectangle_rounded(self._et_voice_rect, 0.22, 8, v_bg)
    m_btn_lbl = f"MODE: {et_mode}" if et_on else "EASY TRIP: OFF"
    v_btn_lbl = "VOICE: ON" if v_on else "VOICE: OFF"
    for _r, _t in ((self._et_mode_rect, m_btn_lbl), (self._et_voice_rect, v_btn_lbl)):
      _fs = self._fit_text(self._font_bold, _t, 36, _r.width - 24)
      _sz = measure_text_cached(self._font_bold, _t, _fs)
      rl.draw_text_ex(self._font_bold, _t, rl.Vector2(_r.x + (_r.width - _sz.x) / 2, _r.y + (_r.height - _sz.y) / 2), _fs, 0, rl.WHITE)

    # ── Hairline Divider 2 ──
    y3 = y2 + b2_h
    rl.draw_line_ex(rl.Vector2(left_x + 22, y3), rl.Vector2(left_x + left_w - 22, y3), 3, divider)

    # ── Band 3 (29%): Large Lane Confidence + Steering Angle across full screen width ──
    b3_h = panel_h * 0.295
    lane_w = left_w * 0.42
    self._draw_pip_lane_card(rl.Rectangle(left_x + 18, y3 + 10, lane_w - 24, b3_h - 20), draw_frame=False)
    rl.draw_line_ex(rl.Vector2(left_x + lane_w, y3 + 20), rl.Vector2(left_x + lane_w, y3 + b3_h - 20), 3, divider)
    self._draw_pip_steer_card(rl.Rectangle(left_x + lane_w + 18, y3 + 10, left_w - lane_w - 36, b3_h - 20), draw_frame=False)

    # ── Hairline Divider 3 ──
    y4 = y3 + b3_h
    rl.draw_line_ex(rl.Vector2(left_x + 22, y4), rl.Vector2(left_x + left_w - 22, y4), 3, divider)

    # ── Band 4 (26.5%): Large Speed/Accel Metrics + Full-width Lead Gap Bar + Tap-to-Exit hint ──
    b4_h = panel_y + panel_h - y4
    metrics = []
    unit = 'KM/H' if ui_state.is_metric else 'MPH'
    if self._intent_target is not None:
      metrics.append(f'{getattr(self, "_intent_target_label", "PLAN")} {round(self._intent_target):.0f} {unit}')
    if self._intent_accel is None:
      if self._intent_speed_kind == 'driver':
        metrics.append('MANUAL SPEED')
    elif self._intent_accel <= -0.05:
      metrics.append(f'DECEL {self._intent_accel:.1f} m/s²')
    elif self._intent_accel >= 0.05:
      metrics.append(f'ACCEL {self._intent_accel:.1f} m/s²')
    else:
      metrics.append('HOLDING SPEED')
    if self._intent_lead is not None and self._intent_source != 'LEAD':
      metrics.append(f'LEAD {self._intent_lead:.0f} FT')
    met_txt = '   ·   '.join(metrics)[:80] if metrics else 'READY'
    rl.draw_text_ex(self._font_bold, met_txt, rl.Vector2(left_x + 36, y4 + 18),
                    self._fit_text(self._font_bold, met_txt, 44, left_w - 72), 0, COLORS.WHITE)
    self._draw_pip_gap_card(rl.Rectangle(left_x + 20, y4 + 74, left_w - 40, max(100.0, b4_h - 134.0)), draw_frame=False)

    hint = 'TAP ANYWHERE TO RETURN TO FULL CAMERA VIEW'
    h_sz = measure_text_cached(self._font_semi_bold, hint, 26)
    rl.draw_text_ex(self._font_semi_bold, hint, rl.Vector2(left_x + (left_w - h_sz.x) / 2, panel_y + panel_h - 44), 26, 0, rl.Color(170, 192, 214, 230))

  def _render(self, rect: rl.Rectangle) -> None:
    self._handle_touch_input()
    if self.pip_info_mode:
      self._render_pip_dashboard(rect)
      return
    self.pip_camera_rect = rl.Rectangle(0, 0, 0, 0)
    footer_y = rect.y + rect.height - UI_CONFIG.header_height
    rl.draw_rectangle_gradient_v(int(rect.x), int(footer_y), int(rect.width), UI_CONFIG.header_height,
                                 COLORS.HEADER_GRADIENT_END, COLORS.HEADER_GRADIENT_START)
    if self.is_cruise_available: self._draw_set_speed(rect)
    self._draw_current_speed(rect)
    # NAP HUD: driver monitoring now lives at the top, so reclaim the
    # bottom-right corner for the experimental-mode button.
    button_x = rect.x + rect.width - UI_CONFIG.border_size - UI_CONFIG.button_size
    button_y = rect.y + rect.height - UI_CONFIG.border_size - UI_CONFIG.button_size
    self._exp_button.render(rl.Rectangle(button_x, button_y, UI_CONFIG.button_size, UI_CONFIG.button_size))
    self._draw_onscreen_controls(rect)
    self._draw_nav_view(rect)
    self._draw_intent_view(rect)
    self._draw_easy_trip_pill(rect)
    self._draw_engagement_stats(rect)

  def _card_hit(self, mouse_pos) -> bool:
    if self._info_card_rect.width > 0 and rl.check_collision_point_rec(mouse_pos, self._info_card_rect):
      return True
    if self.pip_info_mode and self.pip_camera_rect.width > 0 and rl.check_collision_point_rec(mouse_pos, self.pip_camera_rect):
      return True
    return False

  def _handle_touch_input(self) -> None:
    mouse_pos = rl.get_mouse_position()
    mouse_down = rl.is_mouse_button_down(rl.MouseButton.MOUSE_BUTTON_LEFT)
    active_btn = None
    if rl.check_collision_point_rec(mouse_pos, self._dist_minus_rect): active_btn = "dist_min"
    elif rl.check_collision_point_rec(mouse_pos, self._dist_plus_rect): active_btn = "dist_plus"
    elif rl.check_collision_point_rec(mouse_pos, self._pers_minus_rect): active_btn = "pers_min"
    elif rl.check_collision_point_rec(mouse_pos, self._pers_plus_rect): active_btn = "pers_plus"
    elif self._et_voice_rect.width > 0 and rl.check_collision_point_rec(mouse_pos, self._et_voice_rect): active_btn = "et_voice"
    elif self._et_mode_rect.width > 0 and rl.check_collision_point_rec(mouse_pos, self._et_mode_rect): active_btn = "et_mode"
    elif self._card_hit(mouse_pos): active_btn = "toggle_pip"
    
    if mouse_down:
      if self._btn_pressed is None and active_btn: self._btn_pressed = active_btn
    else:
      if self._btn_pressed:
        if active_btn == self._btn_pressed:
          if active_btn == "dist_min": self._set_dist(-1)
          elif active_btn == "dist_plus": self._set_dist(1)
          elif active_btn == "pers_min": self._set_pers(-1)
          elif active_btn == "pers_plus": self._set_pers(1)
          elif active_btn == "toggle_pip": self.pip_info_mode = not self.pip_info_mode
          elif active_btn == "et_mode": self._toggle_easy_trip_mode()
          elif active_btn == "et_voice": self._toggle_easy_trip_voice()
        self._btn_pressed = None

  def _draw_onscreen_controls(self, rect: rl.Rectangle) -> None:
    x = rect.x + 60
    btn_w = 110; gap = 20; h = 100
    lbl_w = min(570, rect.width / 2 - 250) - 2 * (btn_w + gap)
    # NAP HUD: controls form a visible left-side stack below driving intentions.
    base_y = rect.y + rect.height - h - 105
    
    y_pers = base_y - h - gap
    self._pers_minus_rect = rl.Rectangle(x, y_pers, btn_w, h)
    self._draw_btn(self._pers_minus_rect, "<", self._btn_pressed == "pers_min")
    lbl_rect1 = rl.Rectangle(x + btn_w + gap, y_pers, lbl_w, h)
    self._draw_label(lbl_rect1, PERSONALITIES[self.personality])
    self._pers_plus_rect = rl.Rectangle(x + btn_w + gap + lbl_w + gap, y_pers, btn_w, h)
    self._draw_btn(self._pers_plus_rect, ">", self._btn_pressed == "pers_plus")
    
    y_dist = base_y
    self._dist_minus_rect = rl.Rectangle(x, y_dist, btn_w, h)
    self._draw_btn(self._dist_minus_rect, "-", self._btn_pressed == "dist_min")
    lbl_rect2 = rl.Rectangle(x + btn_w + gap, y_dist, lbl_w, h)
    t_gap_txt, gap_dist_txt = format_follow_gap(self.follow_dist, self._v_ego_mps, ui_state.is_metric)
    dist_lbl = f"DIST {self.follow_dist} · {t_gap_txt} ({gap_dist_txt})" if self.pip_info_mode else f"DIST {self.follow_dist} · {t_gap_txt}"
    self._draw_label(lbl_rect2, dist_lbl)
    self._dist_plus_rect = rl.Rectangle(x + btn_w + gap + lbl_w + gap, y_dist, btn_w, h)
    self._draw_btn(self._dist_plus_rect, "+", self._btn_pressed == "dist_plus")

  def _draw_btn(self, r: rl.Rectangle, text: str, pressed: bool) -> None:
    bg = COLORS.BLACK_TRANSLUCENT if not pressed else rl.Color(40, 40, 40, 220)
    border = COLORS.BTN_ACTIVE if pressed else COLORS.BORDER_TRANSLUCENT
    rl.draw_rectangle_rounded(r, 0.35, 10, bg)
    rl.draw_rectangle_rounded_lines_ex(r, 0.35, 10, 5, border)
    w = measure_text_cached(self._font_bold, text, FONT_SIZES.ctrl_btn).x
    offset_y = 15 if text in ["-", "+"] else 25
    rl.draw_text_ex(self._font_bold, text, rl.Vector2(r.x + (r.width - w) / 2, r.y + offset_y), FONT_SIZES.ctrl_btn, 0, COLORS.WHITE)

  def _draw_label(self, r: rl.Rectangle, text: str) -> None:
    rl.draw_rectangle_rounded(r, 0.35, 10, COLORS.BLACK_TRANSLUCENT)
    rl.draw_rectangle_rounded_lines_ex(r, 0.35, 10, 4, COLORS.BORDER_TRANSLUCENT)
    size = self._fit_text(self._font_semi_bold, text, FONT_SIZES.ctrl_lbl, r.width - 24)
    w = measure_text_cached(self._font_semi_bold, text, size).x
    rl.draw_text_ex(self._font_semi_bold, text, rl.Vector2(r.x + (r.width - w) / 2, r.y + 26), size, 0, COLORS.WHITE)

  def user_interacting(self) -> bool:
    mp = rl.get_mouse_position()
    et_hit = (self._et_mode_rect.width > 0 and rl.check_collision_point_rec(mp, self._et_mode_rect)) or (self._et_voice_rect.width > 0 and rl.check_collision_point_rec(mp, self._et_voice_rect))
    return self._exp_button.is_pressed or (self._btn_pressed is not None) or self._card_hit(mp) or et_hit
  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    set_speed_width = UI_CONFIG.set_speed_width_metric if ui_state.is_metric else UI_CONFIG.set_speed_width_imperial
    x = rect.x + rect.width / 2 + 170
    y = rect.y + rect.height - UI_CONFIG.border_size - UI_CONFIG.set_speed_height
    set_speed_rect = rl.Rectangle(x, y, set_speed_width, UI_CONFIG.set_speed_height)
    rl.draw_rectangle_rounded(set_speed_rect, 0.35, 10, COLORS.BLACK_TRANSLUCENT)
    rl.draw_rectangle_rounded_lines_ex(set_speed_rect, 0.35, 10, 6, COLORS.BORDER_TRANSLUCENT)
    max_color = COLORS.GREY
    set_speed_color = COLORS.DARK_GREY
    if self.is_cruise_set:
      set_speed_color = COLORS.WHITE
      if ui_state.status == UIStatus.ENGAGED: max_color = COLORS.ENGAGED
      elif ui_state.status == UIStatus.DISENGAGED: max_color = COLORS.DISENGAGED
      elif ui_state.status == UIStatus.OVERRIDE: max_color = COLORS.OVERRIDE
    max_text = tr("MAX")
    max_text_width = measure_text_cached(self._font_semi_bold, max_text, FONT_SIZES.max_speed).x
    rl.draw_text_ex(self._font_semi_bold, max_text, rl.Vector2(x + (set_speed_width - max_text_width) / 2, y + 27), FONT_SIZES.max_speed, 0, max_color)
    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(self.set_speed))
    speed_text_width = measure_text_cached(self._font_bold, set_speed_text, FONT_SIZES.set_speed).x
    rl.draw_text_ex(self._font_bold, set_speed_text, rl.Vector2(x + (set_speed_width - speed_text_width) / 2, y + 77), FONT_SIZES.set_speed, 0, set_speed_color)
  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    speed_text = str(round(self.speed))
    speed_text_size = measure_text_cached(self._font_bold, speed_text, FONT_SIZES.current_speed)
    speed_y = rect.y + rect.height - 190
    speed_pos = rl.Vector2(rect.x + rect.width / 2 - speed_text_size.x / 2, speed_y - speed_text_size.y / 2)
    rl.draw_text_ex(self._font_bold, speed_text, speed_pos, FONT_SIZES.current_speed, 0, COLORS.WHITE)
    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    unit_text_size = measure_text_cached(self._font_medium, unit_text, FONT_SIZES.speed_unit)
    unit_y = rect.y + rect.height - 80
    unit_pos = rl.Vector2(rect.x + rect.width / 2 - unit_text_size.x / 2, unit_y - unit_text_size.y / 2)
    rl.draw_text_ex(self._font_medium, unit_text, unit_pos, FONT_SIZES.speed_unit, 0, COLORS.WHITE_TRANSLUCENT)
