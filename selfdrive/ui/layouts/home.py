import time
import math
import json
import threading
from pathlib import Path
import pyray as rl
from collections.abc import Callable
from enum import IntEnum
from openpilot.common.params import Params
from openpilot.selfdrive.ui.widgets.offroad_alerts import UpdateAlert, OffroadAlert
from openpilot.selfdrive.ui.widgets.exp_mode_button import ExperimentalModeButton
from openpilot.selfdrive.ui.widgets.prime import PrimeWidget
from openpilot.selfdrive.ui.widgets.setup import SetupWidget
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.application import gui_app, FontWeight, MousePos
from openpilot.system.ui.lib.multilang import tr, trn
from openpilot.system.ui.widgets.label import gui_label
from openpilot.system.ui.widgets import Widget, DialogResult
from openpilot.system.ui.widgets.keyboard import Keyboard
try:
  from openpilot.selfdrive.nap.easy_trip_bridge import (
    read_config as read_easy_trip_config,
    write_config as write_easy_trip_config,
    record_recent as record_easy_trip_recent,
    search_destinations as search_easy_trip_destinations,
    validate_route_offline as validate_easy_trip_route,
    save_preset as save_easy_trip_preset,
    delete_preset as delete_easy_trip_preset,
    clear_destination as clear_easy_trip_destination,
  )
except Exception:
  read_easy_trip_config = None
  write_easy_trip_config = None
  record_easy_trip_recent = None
  search_easy_trip_destinations = None
  save_easy_trip_preset = None
  delete_easy_trip_preset = None
  clear_easy_trip_destination = None

HEADER_HEIGHT = 80
HEAD_BUTTON_FONT_SIZE = 40
CONTENT_MARGIN = 40
SPACING = 25
RIGHT_COLUMN_WIDTH = 750
REFRESH_INTERVAL = 10.0
PRESETS_PATH = Path('/data/nap_destination_presets.json')
MAP_SNAPSHOT_PATH = Path('/dev/shm/nap_map_context.json')


class HomeLayoutState(IntEnum):
  HOME = 0
  UPDATE = 1
  ALERTS = 2
  ROUTES = 3


class HomeLayout(Widget):
  def __init__(self):
    super().__init__()
    self.params = Params()

    self.update_alert = UpdateAlert()
    self.offroad_alert = OffroadAlert()

    self._layout_widgets = {HomeLayoutState.UPDATE: self.update_alert, HomeLayoutState.ALERTS: self.offroad_alert}

    self.current_state = HomeLayoutState.HOME
    self.last_refresh = 0
    self.settings_callback: Callable[[], None] | None = None

    self.update_available = False
    self.alert_count = 0
    self._version_text = ""
    self._prev_update_available = False
    self._prev_alerts_present = False

    self.header_rect = rl.Rectangle(0, 0, 0, 0)
    self.content_rect = rl.Rectangle(0, 0, 0, 0)
    self.left_column_rect = rl.Rectangle(0, 0, 0, 0)
    self.right_column_rect = rl.Rectangle(0, 0, 0, 0)

    self.update_notif_rect = rl.Rectangle(0, 0, 200, HEADER_HEIGHT - 10)
    self.alert_notif_rect = rl.Rectangle(0, 0, 220, HEADER_HEIGHT - 10)
    self.routes_rect = rl.Rectangle(0, 0, 240, HEADER_HEIGHT - 10)

    # Consolidated Easy Trip state (zero dead phone-nav HTTP calls)
    self.route_rows = []
    self.home_route_rows = []
    self.route_presets = []
    self.et_cfg = self._load_et_cfg()
    self.et_status = {}
    self._last_et_poll = 0.0
    self.route_message = ''
    self.route_busy = False
    self.search_results = []
    self.search_source = ''
    self.search_active = False
    self._search_keyboard = Keyboard(max_text_size=80)
    self._et_toggle_rect = rl.Rectangle(0, 0, 0, 0)
    self._et_mode_rect = rl.Rectangle(0, 0, 0, 0)
    self._et_voice_rect = rl.Rectangle(0, 0, 0, 0)
    self._et_speed_rect = rl.Rectangle(0, 0, 0, 0)
    self._et_clear_rect = rl.Rectangle(0, 0, 0, 0)
    self.route_error = False
    self._et_search_rect = rl.Rectangle(0, 0, 0, 0)
    self._et_save_here_rect = rl.Rectangle(0, 0, 0, 0)
    self._et_qr_rect = rl.Rectangle(0, 0, 0, 0)
    self._et_edit_favs_rect = rl.Rectangle(0, 0, 0, 0)
    self._edit_favs = False
    self._show_qr = False
    self._qr_texture = None
    self._qr_url = ''
    self._chip_rects = []  # list[(rl.Rectangle, chip_key)]
    self._active_chip = 'favs'
    self._save_here_coords = None
    self._save_here_keyboard = Keyboard(max_text_size=28)
    self._route_items = []  # parallel list of destination dicts for tappable rows

    self._prime_widget = PrimeWidget()
    self._setup_widget = SetupWidget()

    self._exp_mode_button = ExperimentalModeButton()
    # PHILLYFORK_OFFROAD_V0_2: home-only wallpaper, never drawn onroad.
    self._phillyfork_bg = None
    self._setup_callbacks()

  def _load_et_cfg(self):
    if read_easy_trip_config is not None:
      try:
        return read_easy_trip_config()
      except Exception:
        pass
    return {'enabled': False, 'voice_intent_enabled': False, 'speed_assist_enabled': False, 'mode': 'shadow', 'destination_text': '', 'recents': []}

  def _poll_et_status(self):
    now = time.monotonic()
    if now - self._last_et_poll < 0.75:
      return
    self._last_et_poll = now
    self.et_cfg = self._load_et_cfg()
    try:
      if MAP_SNAPSHOT_PATH.is_file():
        data = json.loads(MAP_SNAPSHOT_PATH.read_text(encoding='utf-8'))
        if isinstance(data, dict):
          self.et_status = data
    except (OSError, ValueError, TypeError):
      pass

  def show_event(self):
    super().show_event()
    self._exp_mode_button.show_event()
    self.last_refresh = time.monotonic()
    self._last_et_poll = 0.0
    self._poll_et_status()
    self._refresh()
    self._load_routes()

  def _load_routes(self):
    try:
      data = json.loads(PRESETS_PATH.read_text())
      self.route_presets = data.get('presets', [])[:12] if isinstance(data, dict) else []
    except (OSError, ValueError):
      self.route_presets = []
    self.et_cfg = self._load_et_cfg()

  def _home_destinations(self):
    items = []
    for p in self.route_presets:
      loc = p.get('location')
      if isinstance(loc, (list, tuple)) and len(loc) == 2:
        items.append({
          'name': str(p.get('name', 'Destination'))[:35],
          'label': str(p.get('label', ''))[:72],
          'lat': float(loc[1]),
          'lon': float(loc[0]),
          'tag': 'PRESET',
        })
    return items

  def _start_route(self, dest):
    """Select destination directly into Easy Trip config + recents (no HTTP dependency)."""
    if record_easy_trip_recent is None:
      self.route_message = 'Easy Trip bridge unavailable.'
      return
    try:
      name = str(dest.get('name') or 'Destination')[:48]
      label = str(dest.get('label') or name)[:96]
      lat = float(dest['lat']) if 'lat' in dest else float(dest['location'][1])
      lon = float(dest['lon']) if 'lon' in dest else float(dest['location'][0])
      self.et_cfg = record_easy_trip_recent(name, label, lat, lon)
      self.search_active = False
      self.search_results = []
      self.route_error = False
      mode_label = 'INTENT' if self.et_cfg.get('mode') == 'intent' else 'SHADOW'
      self.route_message = f'Checking route to {name} ({mode_label})…'
      # Background offline route verification so a bad address NEVER sits silently!
      olat = olon = None
      fdr = self.et_status.get('fused_dr') or self.et_status.get('gps') or {}
      if isinstance(fdr, dict):
        lv = fdr.get('lat') if 'lat' in fdr else fdr.get('latitude')
        nv = fdr.get('lon') if 'lon' in fdr else fdr.get('longitude')
        if isinstance(lv, (int, float)) and isinstance(nv, (int, float)):
          olat, olon = float(lv), float(nv)
      def _check():
        try:
          ok, msg, _ = validate_easy_trip_route(olat, olon, lat, lon, dest_key=name, label=label)
          self.route_error = not ok
          self.route_message = f'{name} · {msg}' if ok else f'PROBLEM ({name}): {msg}'
        except Exception as exc:
          self.route_error = True
          self.route_message = f'PROBLEM ({name}): {str(exc)[:56]}'
      threading.Thread(target=_check, name='nap-et-verify', daemon=True).start()
    except Exception as exc:
      self.route_message = f'Could not save destination: {str(exc)[:60]}'

  def _open_search_keyboard(self):
    if search_easy_trip_destinations is None:
      self.route_message = 'Search unavailable.'
      return
    self._search_keyboard.reset(min_text_size=1)
    self._search_keyboard.set_title('Address, street, business, or ZIP')
    self._search_keyboard.set_text('')
    self._search_keyboard.set_callback(self._on_search_submit)
    def _live_sugg(q):
      lat, lon = self._current_gps_fix()
      hits, _ = search_easy_trip_destinations(q, near_lat=lat, near_lon=lon, limit=3, allow_online=False)
      return hits
    def _pick_sugg(item):
      gui_app.pop_widget()
      self._start_route(item)
    if hasattr(self._search_keyboard, 'set_suggestions'):
      self._search_keyboard.set_suggestions(_live_sugg, _pick_sugg)
    gui_app.push_widget(self._search_keyboard)

  def _on_search_submit(self, result: DialogResult):
    if result != DialogResult.CONFIRM:
      return
    query = (self._search_keyboard.text or '').strip()
    if not query:
      return
    self.route_busy = True
    self.search_active = True
    self.search_results = []
    self.route_message = f'Searching "{query[:32]}"…'
    near_lat = near_lon = None
    fdr = self.et_status.get('fused_dr') or self.et_status.get('gps') or {}
    if isinstance(fdr, dict):
      lat_v = fdr.get('lat') if 'lat' in fdr else fdr.get('latitude')
      lon_v = fdr.get('lon') if 'lon' in fdr else fdr.get('longitude')
      if isinstance(lat_v, (int, float)) and isinstance(lon_v, (int, float)):
        near_lat, near_lon = float(lat_v), float(lon_v)

    def work():
      try:
        hits, src = search_easy_trip_destinations(query, near_lat=near_lat, near_lon=near_lon, limit=5, allow_online=True)
        self.search_results = hits
        self.search_source = src
        if hits:
          self.route_error = False
          src_lbl = 'Saved preset' if src == 'preset' else ('Offline Missouri index' if src == 'offline' else ('Coordinates' if src == 'offline_coords' else 'Online search'))
          self.route_message = f'{src_lbl} · {len(hits)} match(es) — tap one below.'
        elif src == 'offline_no_internet':
          self.route_error = True
          self.route_message = 'Not found offline and no internet connection for business lookup.'
        else:
          self.route_error = True
          self.route_message = f'No matches for "{query[:24]}" — try street, business, city, ZIP, or lat, lon.'
      except Exception as exc:
        self.route_message = f'Search error: {str(exc)[:60]}'
      finally:
        self.route_busy = False

    threading.Thread(target=work, name='nap-et-search', daemon=True).start()

  def _current_gps_fix(self):
    fdr = self.et_status.get('fused_dr') or self.et_status.get('gps') or {}
    if isinstance(fdr, dict):
      lv = fdr.get('lat') if 'lat' in fdr else fdr.get('latitude')
      nv = fdr.get('lon') if 'lon' in fdr else fdr.get('longitude')
      if isinstance(lv, (int, float)) and isinstance(nv, (int, float)):
        return float(lv), float(nv)
    return None, None


  def _toggle_phone_qr(self):
    self._show_qr = not self._show_qr
    if not self._show_qr:
      return
    try:
      import socket, qrcode
      ip = '192.168.0.24'
      try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('8.8.8.8', 80))
        ip = s.getsockname()[0]
        s.close()
      except Exception:
        try:
          ip = socket.gethostbyname(socket.gethostname())
        except Exception:
          pass
      self._qr_url = f'http://{ip}:7070/pin'
      img = qrcode.make(self._qr_url).resize((380, 380))
      out = Path('/tmp/nap_pin_qr.png')
      img.save(out)
      if self._qr_texture is not None:
        try:
          rl.unload_texture(self._qr_texture)
        except Exception:
          pass
      self._qr_texture = rl.load_texture(str(out))
      self.route_error = False
      self.route_message = f'Scan QR on phone -> {self._qr_url}'
    except Exception as exc:
      self._show_qr = False
      self.route_error = True
      self.route_message = f'QR error: {str(exc)[:48]}'

  def _open_save_here(self):
    if save_easy_trip_preset is None:
      self.route_error = True
      self.route_message = 'Save Here unavailable.'
      return
    lat, lon = self._current_gps_fix()
    if lat is None or lon is None:
      self.route_error = True
      self.route_message = 'Waiting for GPS fix before saving this location.'
      return
    road = str((self.et_status.get('road') or {}).get('name') or '').strip()
    self._save_here_coords = (lat, lon, road)
    self._save_here_keyboard.reset(min_text_size=1)
    self._save_here_keyboard.set_title('Name this saved spot')
    self._save_here_keyboard.set_text(road[:24] if road else 'Saved Spot')
    self._save_here_keyboard.set_callback(self._on_save_here_submit)
    gui_app.push_widget(self._save_here_keyboard)

  def _on_save_here_submit(self, result: DialogResult):
    if result != DialogResult.CONFIRM or self._save_here_coords is None:
      return
    name = (self._save_here_keyboard.text or '').strip()[:28]
    if not name:
      return
    lat, lon, road = self._save_here_coords
    label = f'{road} ({lat:.4f}, {lon:.4f})' if road else f'Saved GPS ({lat:.4f}, {lon:.4f})'
    try:
      save_easy_trip_preset(name, label, lat, lon)
      self._load_routes()
      self._active_chip = 'favs'
      self.search_active = False
      self.route_error = False
      self.route_message = f'Saved "{name}" to Favorites — 1 tap from now on!'
    except Exception as exc:
      self.route_error = True
      self.route_message = f'Could not save: {str(exc)[:48]}'

  def _activate_chip(self, chip_key: str):
    self._active_chip = chip_key
    if chip_key == 'favs':
      self.search_active = False
      self.search_results = []
      self.route_error = False
      self.route_message = 'Tap a Favorite or use a town/type chip — zero typing!'
      return
    near_lat, near_lon = self._current_gps_fix()
    self.route_busy = True
    self.search_active = True
    self.search_results = []
    self.route_error = False
    self.route_message = f'Loading {chip_key.replace("_", " ")}…'
    def work():
      try:
        if chip_key in ('gas_ev', 'food', 'store', 'medical', 'school'):
          if near_lat is None or near_lon is None:
            self.route_error = True
            self.route_message = 'Waiting for GPS fix to show nearby places.'
            return
          from openpilot.selfdrive.nap.offline_router import search_by_category
          hits = search_by_category(chip_key, near_lat, near_lon, limit=6)
          self.search_results = hits
          self.route_error = not hits
          self.route_message = f'{len(hits)} nearby match(es) — tap one below.' if hits else 'No nearby offline places found.'
        else:
          hits, _ = search_easy_trip_destinations(chip_key, near_lat=near_lat, near_lon=near_lon, limit=6, allow_online=False)
          self.search_results = hits
          self.route_error = not hits
          self.route_message = f'{chip_key.title()}: {len(hits)} match(es) — tap one.' if hits else f'No offline matches for {chip_key}.'
      except Exception as exc:
        self.route_error = True
        self.route_message = f'Lookup error: {str(exc)[:48]}'
      finally:
        self.route_busy = False
    threading.Thread(target=work, name='nap-et-chip', daemon=True).start()


  def _setup_callbacks(self):
    self.update_alert.set_dismiss_callback(lambda: self._set_state(HomeLayoutState.HOME))
    self.offroad_alert.set_dismiss_callback(lambda: self._set_state(HomeLayoutState.HOME))
    self._exp_mode_button.set_click_callback(lambda: self.settings_callback() if self.settings_callback else None)

  def set_settings_callback(self, callback: Callable):
    self.settings_callback = callback

  def _set_state(self, state: HomeLayoutState):
    if state != self.current_state:
      if state == HomeLayoutState.HOME:
        self._exp_mode_button.show_event()
      if state in self._layout_widgets:
        self._layout_widgets[state].show_event()
      if self.current_state in self._layout_widgets:
        self._layout_widgets[self.current_state].hide_event()
    self.current_state = state

  def _et_summary_line(self) -> str:
    cfg = self.et_cfg
    if not cfg.get('enabled'):
      return 'Easy Trip OFF · tap EASY TRIP to search or pick a preset.'
    mode_lbl = 'INTENT' if cfg.get('mode') == 'intent' else 'SHADOW'
    dest = (cfg.get('destination_text') or '').strip()
    if not dest:
      return f'Easy Trip ON ({mode_lbl}) · no destination selected.'
    et = self.et_status.get('easy_trip') if isinstance(self.et_status.get('easy_trip'), dict) else {}
    r_stat = str(et.get('route_status') or '')
    dist_m = (et.get('destination') or {}).get('distance_m') if isinstance(et.get('destination'), dict) else None
    dist_txt = f' · {dist_m / 1609.34:.1f} mi' if isinstance(dist_m, (int, float)) and dist_m > 0 else ''
    stat_txt = f' · {r_stat.replace("_", " ")}' if r_stat and r_stat not in ('disabled', 'idle') else ''
    return f'Easy Trip {mode_lbl} · {dest[:28]}{dist_txt}{stat_txt}'

  def _render(self, rect: rl.Rectangle):
    current_time = time.monotonic()
    if current_time - self.last_refresh >= REFRESH_INTERVAL:
      self._refresh()
      self.last_refresh = current_time
    self._poll_et_status()

    if self.current_state == HomeLayoutState.HOME:
      self._render_phillyfork_backdrop(rect)
    self._render_header()

    if self.current_state == HomeLayoutState.HOME:
      self._render_home_content()
    elif self.current_state == HomeLayoutState.UPDATE:
      self._render_update_view()
    elif self.current_state == HomeLayoutState.ALERTS:
      self._render_alerts_view()
    elif self.current_state == HomeLayoutState.ROUTES:
      self._render_routes_view()

  def _update_state(self):
    self.header_rect = rl.Rectangle(
      self._rect.x + CONTENT_MARGIN, self._rect.y + CONTENT_MARGIN, self._rect.width - 2 * CONTENT_MARGIN, HEADER_HEIGHT
    )

    content_y = self._rect.y + CONTENT_MARGIN + HEADER_HEIGHT + SPACING
    content_height = self._rect.height - CONTENT_MARGIN - HEADER_HEIGHT - SPACING - CONTENT_MARGIN

    self.content_rect = rl.Rectangle(
      self._rect.x + CONTENT_MARGIN, content_y, self._rect.width - 2 * CONTENT_MARGIN, content_height
    )

    left_width = self.content_rect.width - RIGHT_COLUMN_WIDTH - SPACING

    self.left_column_rect = rl.Rectangle(self.content_rect.x, self.content_rect.y, left_width, self.content_rect.height)

    self.right_column_rect = rl.Rectangle(
      self.content_rect.x + left_width + SPACING, self.content_rect.y, RIGHT_COLUMN_WIDTH, self.content_rect.height
    )

    self.update_notif_rect.x = self.header_rect.x
    self.update_notif_rect.y = self.header_rect.y + (self.header_rect.height - 60) // 2

    notif_x = self.header_rect.x + (220 if self.update_available else 0)
    self.alert_notif_rect.x = notif_x
    self.alert_notif_rect.y = self.header_rect.y + (self.header_rect.height - 60) // 2
    self.routes_rect.x = self.header_rect.x + self.header_rect.width - self.routes_rect.width - 420
    self.routes_rect.y = self.header_rect.y + (self.header_rect.height - 60) // 2

  def _handle_mouse_release(self, mouse_pos: MousePos):
    super()._handle_mouse_release(mouse_pos)

    if self.update_available and rl.check_collision_point_rec(mouse_pos, self.update_notif_rect):
      self._set_state(HomeLayoutState.UPDATE)
    elif self.alert_count > 0 and rl.check_collision_point_rec(mouse_pos, self.alert_notif_rect):
      self._set_state(HomeLayoutState.ALERTS)
    elif rl.check_collision_point_rec(mouse_pos, self.routes_rect):
      self._load_routes()
      self.search_active = False
      self.search_results = []
      self._set_state(HomeLayoutState.HOME if self.current_state == HomeLayoutState.ROUTES else HomeLayoutState.ROUTES)
    elif self.current_state == HomeLayoutState.HOME and not self.route_busy:
      items = self._home_destinations()
      for index, row in enumerate(self.home_route_rows):
        if rl.check_collision_point_rec(mouse_pos, row) and index < len(items):
          self._start_route(items[index])
          break
    elif self.current_state == HomeLayoutState.ROUTES:
      if rl.check_collision_point_rec(mouse_pos, self._et_toggle_rect) and write_easy_trip_config is not None:
        new_val = not bool(self.et_cfg.get('enabled'))
        self.et_cfg = write_easy_trip_config({'enabled': new_val})
        self.route_message = 'Easy Trip enabled.' if new_val else 'Easy Trip disabled — normal mode active.'
      elif rl.check_collision_point_rec(mouse_pos, self._et_mode_rect) and write_easy_trip_config is not None:
        new_mode = 'shadow' if self.et_cfg.get('mode') == 'intent' else 'intent'
        self.et_cfg = write_easy_trip_config({'mode': new_mode})
        self.route_message = f'Mode set to {new_mode.upper()}.'
      elif rl.check_collision_point_rec(mouse_pos, self._et_voice_rect) and write_easy_trip_config is not None:
        new_v = not bool(self.et_cfg.get('voice_intent_enabled'))
        self.et_cfg = write_easy_trip_config({'voice_intent_enabled': new_v})
        self.route_error = False
        self.route_message = 'Voice intent ON.' if new_v else 'Voice intent OFF.'
      elif rl.check_collision_point_rec(mouse_pos, self._et_speed_rect) and write_easy_trip_config is not None:
        new_s = not bool(self.et_cfg.get('speed_assist_enabled', False))
        self.et_cfg = write_easy_trip_config({'speed_assist_enabled': new_s})
        self.route_error = False
        self.route_message = 'Speed Assist ON (personality-tuned).' if new_s else 'Speed Assist OFF (normal cruise).'
      elif rl.check_collision_point_rec(mouse_pos, self._et_clear_rect) and write_easy_trip_config is not None:
        if clear_easy_trip_destination is not None:
          self.et_cfg = clear_easy_trip_destination()
        else:
          self.et_cfg = write_easy_trip_config({'destination_text': '', 'destination_lat': None, 'destination_lon': None})
        if isinstance(self.et_status, dict) and isinstance(self.et_status.get('easy_trip'), dict):
          self.et_status['easy_trip']['active'] = False
          self.et_status['easy_trip']['route_status'] = 'no_destination'
          self.et_status['easy_trip']['destination'] = {'text': '', 'lat': None, 'lon': None, 'distance_m': None}
          self.et_status['easy_trip']['hud_banner'] = 'Easy Trip Ready'
        self.search_active = False
        self.search_results = []
        self.route_error = False
        self.route_message = 'Destination cleared.'
      elif rl.check_collision_point_rec(mouse_pos, self._et_search_rect) and not self.route_busy:
        self._open_search_keyboard()
      elif self._show_qr:
        self._show_qr = False
        self.route_message = ''
      elif rl.check_collision_point_rec(mouse_pos, self._et_save_here_rect) and not self.route_busy:
        self._open_save_here()
      elif rl.check_collision_point_rec(mouse_pos, self._et_qr_rect) and not self.route_busy:
        self._toggle_phone_qr()
      elif rl.check_collision_point_rec(mouse_pos, self._et_edit_favs_rect) and not self.route_busy:
        self._edit_favs = not self._edit_favs
        self.route_error = False
        self.route_message = 'Tap any PRESET tile to remove it.' if self._edit_favs else ''
      elif not self.route_busy:
        hit_chip = False
        for c_rect, c_key in self._chip_rects:
          if rl.check_collision_point_rec(mouse_pos, c_rect):
            self._edit_favs = False
            self._activate_chip(c_key)
            hit_chip = True
            break
        if not hit_chip:
          for index, row in enumerate(self.route_rows):
            if rl.check_collision_point_rec(mouse_pos, row) and index < len(self._route_items):
              it = self._route_items[index]
              if self._edit_favs and not self.search_active and it.get('tag') == 'PRESET' and delete_easy_trip_preset is not None:
                delete_easy_trip_preset(str(it.get('name', '')))
                self._load_routes()
                self.route_error = False
                self.route_message = f'Removed "{it.get("name", "")}" from Favorites.'
              else:
                self._start_route(it)
              break

  def _render_header(self):
    font = gui_app.font(FontWeight.MEDIUM)
    et_on = bool(self.et_cfg.get('enabled'))
    btn_color = rl.Color(24, 168, 130, 255) if (et_on and self.current_state != HomeLayoutState.ROUTES) else (rl.Color(75, 95, 255, 255) if self.current_state == HomeLayoutState.ROUTES else rl.Color(54, 77, 239, 255))
    rl.draw_rectangle_rounded(self.routes_rect, 0.3, 10, btn_color)
    gui_label(self.routes_rect, 'DONE' if self.current_state == HomeLayoutState.ROUTES else 'EASY TRIP', 34, rl.WHITE, alignment=rl.GuiTextAlignment.TEXT_ALIGN_CENTER)

    version_text_width = 400

    if self.update_available:
      version_text_width -= self.update_notif_rect.width
      highlight_color = rl.Color(75, 95, 255, 255) if self.current_state == HomeLayoutState.UPDATE else rl.Color(54, 77, 239, 255)
      rl.draw_rectangle_rounded(self.update_notif_rect, 0.3, 10, highlight_color)
      text = tr("UPDATE")
      text_size = measure_text_cached(font, text, HEAD_BUTTON_FONT_SIZE)
      text_x = self.update_notif_rect.x + (self.update_notif_rect.width - text_size.x) // 2
      text_y = self.update_notif_rect.y + (self.update_notif_rect.height - text_size.y) // 2
      rl.draw_text_ex(font, text, rl.Vector2(int(text_x), int(text_y)), HEAD_BUTTON_FONT_SIZE, 0, rl.WHITE)

    if self.alert_count > 0:
      version_text_width -= self.alert_notif_rect.width
      highlight_color = rl.Color(255, 70, 70, 255) if self.current_state == HomeLayoutState.ALERTS else rl.Color(226, 44, 44, 255)
      rl.draw_rectangle_rounded(self.alert_notif_rect, 0.3, 10, highlight_color)
      alert_text = trn("{} ALERT", "{} ALERTS", self.alert_count).format(self.alert_count)
      text_size = measure_text_cached(font, alert_text, HEAD_BUTTON_FONT_SIZE)
      text_x = self.alert_notif_rect.x + (self.alert_notif_rect.width - text_size.x) // 2
      text_y = self.alert_notif_rect.y + (self.alert_notif_rect.height - text_size.y) // 2
      rl.draw_text_ex(font, alert_text, rl.Vector2(int(text_x), int(text_y)), HEAD_BUTTON_FONT_SIZE, 0, rl.WHITE)

    if self.update_available or self.alert_count > 0:
      version_text_width -= SPACING * 1.5

    version_rect = rl.Rectangle(self.header_rect.x + self.header_rect.width - version_text_width, self.header_rect.y,
                                version_text_width, self.header_rect.height)
    gui_label(version_rect, self._version_text, 48, rl.WHITE, alignment=rl.GuiTextAlignment.TEXT_ALIGN_RIGHT)

  def _render_phillyfork_backdrop(self, rect: rl.Rectangle):
    if self._phillyfork_bg is None:
      self._phillyfork_bg = gui_app.texture("images/phillyfork_offroad_road.png", 1672, 941)
    tex = self._phillyfork_bg
    if not tex or tex.width <= 0 or tex.height <= 0 or rect.width <= 0 or rect.height <= 0:
      return
    source_ratio = tex.width / tex.height
    target_ratio = rect.width / rect.height
    if source_ratio > target_ratio:
      crop_h = float(tex.height)
      crop_w = crop_h * target_ratio
      crop_x, crop_y = (tex.width - crop_w) / 2, 0
    else:
      crop_w = float(tex.width)
      crop_h = crop_w / target_ratio
      crop_x, crop_y = 0, (tex.height - crop_h) / 2
    source = rl.Rectangle(crop_x, crop_y, crop_w, crop_h)
    rl.draw_texture_pro(tex, source, rect, rl.Vector2(0, 0), 0.0, rl.WHITE)
    rl.draw_rectangle_rec(rect, rl.Color(1, 8, 20, 112))

  def _render_home_content(self):
    self._render_left_column()
    self._render_right_column()

  def _render_update_view(self):
    self.update_alert.render(self.content_rect)

  def _render_alerts_view(self):
    self.offroad_alert.render(self.content_rect)

  def _render_pill(self, rect, label, active, active_color):
    bg = active_color if active else rl.Color(38, 48, 60, 255)
    rl.draw_rectangle_rounded(rect, 0.18, 10, bg)
    gui_label(rect, label, 30, rl.WHITE, font_weight=FontWeight.BOLD, alignment=rl.GuiTextAlignment.TEXT_ALIGN_CENTER)

  def _render_routes_view(self):
    x, y, w, h = self.content_rect.x, self.content_rect.y, self.content_rect.width, self.content_rect.height
    rl.draw_rectangle_rounded(self.content_rect, 0.03, 12, rl.Color(12, 22, 34, 245))

    # Row 1: 5-button consolidated Easy Trip control strip (all behind toggles, NO Park gate!)
    gap = 12
    bw = (w - 48 - gap * 4) / 5.0
    bh = 82
    by = y + 22
    self._et_toggle_rect = rl.Rectangle(x + 24, by, bw, bh)
    self._et_mode_rect = rl.Rectangle(x + 24 + (bw + gap), by, bw, bh)
    self._et_voice_rect = rl.Rectangle(x + 24 + (bw + gap) * 2, by, bw, bh)
    self._et_speed_rect = rl.Rectangle(x + 24 + (bw + gap) * 3, by, bw, bh)
    self._et_clear_rect = rl.Rectangle(x + 24 + (bw + gap) * 4, by, bw, bh)

    et_on = bool(self.et_cfg.get('enabled'))
    is_intent = self.et_cfg.get('mode') == 'intent'
    v_on = bool(self.et_cfg.get('voice_intent_enabled'))
    s_on = bool(self.et_cfg.get('speed_assist_enabled', False))
    self._render_pill(self._et_toggle_rect, 'Trip: ON' if et_on else 'Trip: OFF', et_on, rl.Color(24, 168, 130, 255))
    self._render_pill(self._et_mode_rect, 'INTENT' if is_intent else 'SHADOW', is_intent, rl.Color(217, 130, 32, 255))
    self._render_pill(self._et_voice_rect, 'Voice: ON' if v_on else 'Voice: OFF', v_on, rl.Color(48, 130, 224, 255))
    self._render_pill(self._et_speed_rect, 'Speed: ON' if s_on else 'Speed: OFF', s_on, rl.Color(120, 92, 220, 255))
    self._render_pill(self._et_clear_rect, 'Clear', False, rl.Color(110, 52, 52, 255))

    # Row 2: Search bar + "+ Save Here" + "Phone QR" + "Edit"
    sy = by + bh + 16
    save_w, qr_w, ed_w, r2g = 210, 175, 130, 10
    srch_w = w - 48 - save_w - qr_w - ed_w - r2g * 3
    self._et_search_rect = rl.Rectangle(x + 24, sy, srch_w, 78)
    self._et_save_here_rect = rl.Rectangle(x + 24 + srch_w + r2g, sy, save_w, 78)
    self._et_qr_rect = rl.Rectangle(self._et_save_here_rect.x + save_w + r2g, sy, qr_w, 78)
    self._et_edit_favs_rect = rl.Rectangle(self._et_qr_rect.x + qr_w + r2g, sy, ed_w, 78)
    rl.draw_rectangle_rounded(self._et_search_rect, 0.14, 10, rl.Color(30, 62, 92, 255))
    gui_label(rl.Rectangle(x + 44, sy, srch_w - 44, 78), 'Search street, place, ZIP…', 30, rl.Color(210, 232, 248, 255), font_weight=FontWeight.BOLD)
    rl.draw_rectangle_rounded(self._et_save_here_rect, 0.14, 10, rl.Color(24, 138, 112, 255))
    gui_label(self._et_save_here_rect, '+ Save Here', 26, rl.WHITE, font_weight=FontWeight.BOLD, alignment=rl.GuiTextAlignment.TEXT_ALIGN_CENTER)
    rl.draw_rectangle_rounded(self._et_qr_rect, 0.14, 10, rl.Color(62, 92, 168, 255) if self._show_qr else rl.Color(42, 66, 108, 255))
    gui_label(self._et_qr_rect, 'Phone QR', 26, rl.WHITE, font_weight=FontWeight.BOLD, alignment=rl.GuiTextAlignment.TEXT_ALIGN_CENTER)
    rl.draw_rectangle_rounded(self._et_edit_favs_rect, 0.14, 10, rl.Color(168, 62, 54, 255) if self._edit_favs else rl.Color(44, 54, 68, 255))
    gui_label(self._et_edit_favs_rect, 'Done' if self._edit_favs else 'Edit', 26, rl.WHITE, font_weight=FontWeight.BOLD, alignment=rl.GuiTextAlignment.TEXT_ALIGN_CENTER)

    # Row 3: Zero-typing Town & Category Quick-Chips (100% offline!)
    cy = sy + 92
    chips = [
      ('favs', 'Favs'), ('Richland', 'Richland'), ('Lebanon', 'Lebanon'), ('St Robert', 'St Robert'),
      ('gas_ev', 'Gas/EV'), ('food', 'Food'), ('store', 'Store'), ('medical', 'Medical'), ('school', 'School'),
    ]
    cgap = 8
    cw = (w - 48 - cgap * (len(chips) - 1)) / len(chips)
    self._chip_rects = []
    for ci, (ckey, clbl) in enumerate(chips):
      cr = rl.Rectangle(x + 24 + ci * (cw + cgap), cy, cw, 54)
      self._chip_rects.append((cr, ckey))
      c_act = (self._active_chip == ckey and (ckey != 'favs' or not self.search_active))
      rl.draw_rectangle_rounded(cr, 0.22, 8, rl.Color(42, 148, 212, 255) if c_act else rl.Color(32, 46, 62, 255))
      gui_label(cr, clbl, 24, rl.WHITE if c_act else rl.Color(195, 215, 232, 255), font_weight=FontWeight.BOLD, alignment=rl.GuiTextAlignment.TEXT_ALIGN_CENTER)

    # Row 4: Big 2x4 Favorites Grid (zero typing!) OR distance-ranked Chip/Search list
    self.route_rows = []
    self._route_items = []
    list_y = cy + 68
    avail_h = max(120, (y + h - 82) - list_y)
    if self.search_active:
      if self.route_busy:
        gui_label(rl.Rectangle(x + 32, list_y + 10, w - 64, 60), self.route_message, 32, rl.Color(180, 220, 245, 255))
      else:
        for h_item in self.search_results[:6]:
          self._route_items.append(h_item)
      row_h = min(84, max(62, (avail_h - 40) / 5.0))
      for idx, item in enumerate(self._route_items[:5]):
        ry = list_y + idx * (row_h + 10)
        if ry + row_h > y + h - 78:
          break
        row = rl.Rectangle(x + 24, ry, w - 48, row_h)
        self.route_rows.append(row)
        rl.draw_rectangle_rounded(row, 0.12, 10, rl.Color(36, 48, 62, 255))
        name_txt = str(item.get('name', 'Destination'))[:40]
        dist_km = item.get('distance_km')
        far = isinstance(dist_km, (int, float)) and dist_km > 48.0  # >30 mi warning!
        right_txt = f"{dist_km * 0.621371:.1f} mi" if isinstance(dist_km, (int, float)) else str(item.get('tag', ''))
        sub_txt = str(item.get('label', ''))[:78]
        gui_label(rl.Rectangle(row.x + 24, row.y + 6, row.width - 210, 40), name_txt, 30, rl.WHITE, font_weight=FontWeight.BOLD)
        gui_label(rl.Rectangle(row.x + 24, row.y + 42, row.width - 48, 30), sub_txt, 22, rl.Color(175, 200, 220, 255))
        if right_txt:
          r_col = rl.Color(255, 165, 85, 255) if far else rl.Color(85, 215, 245, 255)
          gui_label(rl.Rectangle(row.x + row.width - 190, row.y + 8, 166, 36), right_txt, 26, r_col, font_weight=FontWeight.BOLD, alignment=rl.GuiTextAlignment.TEXT_ALIGN_RIGHT)
    else:
      for p in self._home_destinations():
        self._route_items.append(p)
      for r in (self.et_cfg.get('recents') or [])[:6]:
        if len(self._route_items) >= 8:
          break
        if not any(abs(it['lat'] - r['lat']) < 1e-4 and abs(it['lon'] - r['lon']) < 1e-4 for it in self._route_items):
          self._route_items.append({'name': r['name'], 'label': r['label'], 'lat': r['lat'], 'lon': r['lon'], 'tag': 'RECENT'})
      cols = 2
      ggap = 12
      tw = (w - 48 - ggap) / 2.0
      rows_n = 4
      th = min(98, max(68, (avail_h - ggap * (rows_n - 1)) / rows_n))
      cur_dest = str(self.et_cfg.get('destination_text') or '').strip().lower()
      for idx, item in enumerate(self._route_items[:8]):
        col_i = idx % cols
        row_i = idx // cols
        tr_rect = rl.Rectangle(x + 24 + col_i * (tw + ggap), list_y + row_i * (th + ggap), tw, th)
        if tr_rect.y + th > y + h - 76:
          break
        self.route_rows.append(tr_rect)
        is_sel = bool(cur_dest and cur_dest == str(item.get('name', '')).strip().lower())
        is_pre = (item.get('tag') == 'PRESET')
        bg = rl.Color(115, 38, 36, 255) if (self._edit_favs and is_pre) else (rl.Color(20, 88, 72, 255) if is_sel else (rl.Color(30, 52, 74, 255) if is_pre else rl.Color(34, 44, 56, 255)))
        rl.draw_rectangle_rounded(tr_rect, 0.14, 10, bg)
        gui_label(rl.Rectangle(tr_rect.x + 20, tr_rect.y + 8, tr_rect.width - 130, 42), str(item.get('name', 'Place'))[:24], 30, rl.WHITE, font_weight=FontWeight.BOLD)
        _t_lbl = '× DEL' if (self._edit_favs and is_pre) else str(item.get('tag', ''))
        gui_label(rl.Rectangle(tr_rect.x + tr_rect.width - 118, tr_rect.y + 12, 100, 32), _t_lbl, 20, rl.Color(255, 195, 185, 255) if (self._edit_favs and is_pre) else (rl.Color(110, 235, 195, 255) if is_pre else rl.Color(165, 190, 215, 255)), alignment=rl.GuiTextAlignment.TEXT_ALIGN_RIGHT)
        gui_label(rl.Rectangle(tr_rect.x + 20, tr_rect.y + 46, tr_rect.width - 36, 30), str(item.get('label', ''))[:44], 20, rl.Color(180, 202, 222, 255))

    # Bottom status line (bright warning tint when destination fails to snap/route!)
    note_box = rl.Rectangle(x + 24, y + h - 72, w - 48, 60)
    note_bg = rl.Color(125, 38, 32, 235) if self.route_error else (rl.Color(18, 68, 56, 225) if 'Verified:' in self.route_message else rl.Color(22, 34, 48, 220))
    rl.draw_rectangle_rounded(note_box, 0.16, 8, note_bg)
    note_col = rl.Color(255, 225, 215, 255) if self.route_error else rl.Color(205, 240, 230, 255)
    gui_label(rl.Rectangle(note_box.x + 18, note_box.y, note_box.width - 36, note_box.height),
              self.route_message or self._et_summary_line(), 26, note_col)

    if self._show_qr and self._qr_texture is not None:
      rl.draw_rectangle_rounded(self.content_rect, 0.03, 12, rl.Color(8, 16, 26, 235))
      qx = x + (w - 380) / 2.0
      qy = y + 90
      rl.draw_rectangle_rounded(rl.Rectangle(qx - 18, qy - 18, 416, 416), 0.08, 10, rl.WHITE)
      rl.draw_texture(self._qr_texture, int(qx), int(qy), rl.WHITE)
      gui_label(rl.Rectangle(x + 24, qy + 422, w - 48, 48), 'Scan with your phone to paste any Maps link or pin', 32, rl.WHITE, font_weight=FontWeight.BOLD, alignment=rl.GuiTextAlignment.TEXT_ALIGN_CENTER)
      gui_label(rl.Rectangle(x + 24, qy + 474, w - 48, 40), self._qr_url, 28, rl.Color(95, 220, 255, 255), alignment=rl.GuiTextAlignment.TEXT_ALIGN_CENTER)
      gui_label(rl.Rectangle(x + 24, qy + 528, w - 48, 36), '(Tap anywhere to close)', 24, rl.Color(175, 195, 215, 255), alignment=rl.GuiTextAlignment.TEXT_ALIGN_CENTER)


  def _render_left_column(self):
    rect = self.left_column_rect
    rl.draw_rectangle_rounded(rect, .035, 12, rl.Color(32, 180, 232, 190))
    card_inset = rl.Rectangle(rect.x + 2, rect.y + 2, rect.width - 4, rect.height - 4)
    rl.draw_rectangle_rounded(card_inset, .035, 12, rl.Color(12, 26, 43, 226))
    title = rl.Rectangle(rect.x + 44, rect.y + 12, rect.width - 88, 70)
    gui_label(title, 'NAP', 55, rl.WHITE, font_weight=FontWeight.BOLD)
    subtitle = rl.Rectangle(rect.x + 44, rect.y + 75, rect.width - 88, 45)
    gui_label(subtitle, 'THE PHILLY FORK', 31, rl.Color(55, 213, 255, 255), font_weight=FontWeight.BOLD)
    hint = rl.Rectangle(rect.x + 44, rect.y + 118, rect.width - 88, 45)
    gui_label(hint, 'Easy Trip — tap a preset or EASY TRIP above', 28, rl.Color(198, 221, 232, 255))
    pulse_alpha = 145 + int(40 * (0.5 + 0.5 * math.sin(time.monotonic() * 1.2)))
    rl.draw_rectangle_rec(rl.Rectangle(rect.x + 44, rect.y + 170, rect.width - 88, 3),
                          rl.Color(25, 195, 245, pulse_alpha))
    self.home_route_rows = []
    items = self._home_destinations()
    if not items:
      empty = rl.Rectangle(rect.x + 44, rect.y + 195, rect.width - 88, 100)
      gui_label(empty, 'Tap EASY TRIP above to search any street or business.', 34, rl.WHITE)
    et_on = bool(self.et_cfg.get('enabled'))
    et_dest = str(self.et_cfg.get('destination_text') or '').strip().lower()
    et_mode = 'INTENT' if self.et_cfg.get('mode') == 'intent' else 'SHADOW'
    for index, preset in enumerate(items[:4]):
      row = rl.Rectangle(rect.x + 40, rect.y + 180 + index * 124, rect.width - 80, 108)
      self.home_route_rows.append(row)
      is_active = et_on and et_dest == preset['name'].strip().lower()
      border_col = rl.Color(42, 232, 165, 255) if is_active else rl.Color(42, 184, 232, 180)
      fill_col = rl.Color(16, 66, 60, 245) if is_active else rl.Color(18, 45, 71, 238)
      rl.draw_rectangle_rounded(row, .1, 10, border_col)
      row_inset = rl.Rectangle(row.x + (4 if is_active else 2), row.y + (4 if is_active else 2),
                               row.width - (8 if is_active else 4), row.height - (8 if is_active else 4))
      rl.draw_rectangle_rounded(row_inset, .1, 10, fill_col)
      name = rl.Rectangle(row.x + 32, row.y + 6, row.width - 250, 55)
      label = rl.Rectangle(row.x + 32, row.y + 56, row.width - 64, 42)
      gui_label(name, preset['name'], 42, rl.WHITE, font_weight=FontWeight.BOLD)
      if is_active:
        badge = rl.Rectangle(row.x + row.width - 235, row.y + 14, 205, 38)
        rl.draw_rectangle_rounded(badge, 0.35, 8, rl.Color(24, 168, 130, 255))
        gui_label(badge, f'ACTIVE · {et_mode}', 22, rl.WHITE, font_weight=FontWeight.BOLD,
                  alignment=rl.GuiTextAlignment.TEXT_ALIGN_CENTER)
      gui_label(label, preset['label'][:68], 27, rl.Color(215, 223, 234, 255))
    note_box = rl.Rectangle(rect.x + 38, rect.y + rect.height - 104, rect.width - 76, 74)
    rl.draw_rectangle_rounded(note_box, 0.16, 8, rl.Color(14, 48, 62, 235) if et_on else rl.Color(20, 30, 44, 210))
    gui_label(rl.Rectangle(note_box.x + 20, note_box.y, note_box.width - 40, note_box.height),
              self.route_message or self._et_summary_line(), 27, rl.Color(195, 245, 225, 255) if et_on else rl.WHITE)

  def _render_right_column(self):
    exp_height = 125
    exp_rect = rl.Rectangle(
      self.right_column_rect.x, self.right_column_rect.y, self.right_column_rect.width, exp_height
    )
    self._exp_mode_button.render(exp_rect)

    setup_rect = rl.Rectangle(
      self.right_column_rect.x,
      self.right_column_rect.y + exp_height + SPACING,
      self.right_column_rect.width,
      self.right_column_rect.height - exp_height - SPACING,
    )
    self._setup_widget.render(setup_rect)

  def _refresh(self):
    self._load_routes()
    self._version_text = self._get_version_text()
    update_available = self.update_alert.refresh()
    alert_count = self.offroad_alert.refresh()
    alerts_present = alert_count > 0

    if not update_available and not alerts_present and self.current_state != HomeLayoutState.ROUTES:
      self._set_state(HomeLayoutState.HOME)
    elif update_available and ((not self._prev_update_available) or (not alerts_present and self.current_state == HomeLayoutState.ALERTS)):
      self._set_state(HomeLayoutState.UPDATE)
    elif alerts_present and ((not self._prev_alerts_present) or (not update_available and self.current_state == HomeLayoutState.UPDATE)):
      self._set_state(HomeLayoutState.ALERTS)

    self.update_available = update_available
    self.alert_count = alert_count
    self._prev_update_available = update_available
    self._prev_alerts_present = alerts_present

  def _get_version_text(self) -> str:
    brand = "openpilot"
    description = self.params.get("UpdaterCurrentDescription")
    return f"{brand} {description}" if description else brand
