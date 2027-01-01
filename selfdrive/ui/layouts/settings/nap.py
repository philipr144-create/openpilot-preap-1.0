import os
import subprocess
import pyray as rl
from openpilot.common.params import Params
from openpilot.selfdrive.ui.engagement_stats import duration, summary_text, summarize
from openpilot.selfdrive.controls.lib.curve_comfort import (
  PROFILE_NAMES, DEFAULT_PROFILE, read_curve_comfort, write_curve_comfort,
)
from openpilot.common.basedir import BASEDIR
from openpilot.system.ui.widgets import Widget, DialogResult
from openpilot.system.ui.widgets.keyboard import Keyboard
from openpilot.system.ui.widgets.list_view import (
  toggle_item, multiple_button_item, button_item, text_item,
  ITEM_PADDING,
)
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets.html_render import HtmlRenderer, ElementType
from openpilot.selfdrive.ui.layouts.settings.nap_content import (
  BACKUP_EPAS_INSTRUCTIONS,
  CALIBRATE_PEDAL_INSTRUCTIONS, CALIBRATE_RADAR_INSTRUCTIONS,
  FLASH_EPAS_INSTRUCTIONS, PEDAL_CAN_BUS_VALUES,
  RADAR_OFFSET_MAX, RADAR_OFFSET_MIN,
  RESTORE_EPAS_INSTRUCTIONS, TEST_RADAR_INSTRUCTIONS,
  acknowledgments_html, find_preset_index,
  PREAP_TOGGLES, PREAP_DEV_TOGGLES,
)
from server.phone_navigation.tesla_gps_assist import enabled as tesla_gps_enabled, set_enabled as set_tesla_gps_enabled
from opendbc.car.tesla.preap.nap_params import NAPParamKeys, DEFAULTS
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.nap.spoken_status_v2 import read_enabled as read_spoken_enabled, write_enabled as write_spoken_enabled
try:
  from openpilot.selfdrive.nap.easy_trip_bridge import (
    read_config as read_easy_trip_config,
    write_config as write_easy_trip_config,
    record_recent as record_easy_trip_recent,
    search_destinations as search_easy_trip_destinations,
    clear_destination as clear_easy_trip_destination,
  )
except Exception:
  read_easy_trip_config = None
  write_easy_trip_config = None
  record_easy_trip_recent = None
  search_easy_trip_destinations = None
  clear_easy_trip_destination = None
from openpilot.selfdrive.ui.onroad.vision_leads import read_enabled as read_vision_leads, write_enabled as write_vision_leads
try:
  from opendbc.car.tesla.preap.steering_override import (
    read_takeover_config,
    write_takeover_config,
    LOW_MIN_NM as TAKEOVER_LOW_MIN,
    LOW_MAX_NM as TAKEOVER_LOW_MAX,
    HIGH_MIN_NM as TAKEOVER_HIGH_MIN,
    HIGH_MAX_NM as TAKEOVER_HIGH_MAX,
  )
except Exception:
  read_takeover_config = None
  write_takeover_config = None
  TAKEOVER_LOW_MIN, TAKEOVER_LOW_MAX = 2.0, 10.0
  TAKEOVER_HIGH_MIN, TAKEOVER_HIGH_MAX = 2.0, 8.0
from opendbc.car.tesla.preap.lead_closing_assist import (
  read_lead_closing_assist, write_lead_closing_assist,
  read_fast_lead_lift, write_fast_lead_lift,
  read_auto_speed_limit, write_auto_speed_limit,
)


class SectionHeader(Widget):
  """Lightweight section label to visually separate groups of settings."""

  HEADER_HEIGHT = 70

  def __init__(self, title: str):
    super().__init__()
    self._title = title
    self._font = gui_app.font(FontWeight.BOLD)
    self.set_rect(rl.Rectangle(0, 0, 0, self.HEADER_HEIGHT))

  def set_parent_rect(self, parent_rect: rl.Rectangle):
    super().set_parent_rect(parent_rect)
    self._rect.width = parent_rect.width

  def _render(self, rect):
    text_size = measure_text_cached(self._font, self._title, 40)
    text_y = self._rect.y + (self._rect.height - text_size.y) / 2
    rl.draw_text_ex(
      self._font, self._title,
      rl.Vector2(self._rect.x + ITEM_PADDING, text_y),
      40, 0, rl.Color(180, 180, 180, 255),
    )


class CreditsBlock(Widget):
  """Static block of HTML-rendered credits text with auto-sized height."""

  def __init__(self, html: str):
    super().__init__()
    self._html = HtmlRenderer(
      text=html,
      text_size={ElementType.P: 40},
      text_color=rl.Color(140, 140, 140, 255),
    )
    self.set_rect(rl.Rectangle(0, 0, 0, 200))  # placeholder height

  def set_parent_rect(self, parent_rect: rl.Rectangle):
    super().set_parent_rect(parent_rect)
    self._rect.width = parent_rect.width
    content_w = int(self._rect.width - ITEM_PADDING * 2)
    self._rect.height = self._html.get_total_height(content_w) + ITEM_PADDING

  def _render(self, rect):
    content_w = int(self._rect.width - ITEM_PADDING * 2)
    h = self._html.get_total_height(content_w)
    html_rect = rl.Rectangle(
      self._rect.x + ITEM_PADDING, self._rect.y,
      content_w, h,
    )
    self._html.set_rect(html_rect)
    self._html.render(html_rect)


def section_header_item(title: str) -> SectionHeader:
  return SectionHeader(title)


class NAPLayout(Widget):
  def __init__(self):
    super().__init__()
    self._params = Params()
    self._build_items()
    self._scroller = Scroller(self._all_items, line_separator=True, spacing=0)

  def _build_items(self):
    """Build all list items organized into sections."""
    self._all_items = []
    self._toggle_map = {}  # param_key -> ListItem (for refresh)

    # ── Section 0: Easy Trip (Nav on OP) — synced with Home EASY TRIP screen ──
    if read_easy_trip_config is not None:
      et_cfg = read_easy_trip_config()
      self._all_items.append(section_header_item("Easy Trip (Nav on OP)"))
      self._easy_trip_toggle = toggle_item(
        "Easy Trip Mode",
        "Supervised trip guidance (right-lane exits only, no auto lane changes). Changeable anytime.",
        initial_state=et_cfg["enabled"],
        callback=self._on_easy_trip_enabled,
      )
      self._easy_trip_toggle.action_item.set_enabled(True)
      self._all_items.append(self._easy_trip_toggle)

      self._easy_trip_mode_buttons = multiple_button_item(
        "Easy Trip Behavior",
        "Shadow announces only. Intent enables blinker pulses, active-route city turns & right-lane exits (auto-syncs maneuvers).",
        buttons=["Shadow", "Intent"],
        button_width=220,
        selected_index=1 if et_cfg["mode"] == "intent" else 0,
        callback=self._on_easy_trip_mode,
      )
      self._easy_trip_mode_buttons.action_item.set_enabled(True)
      self._all_items.append(self._easy_trip_mode_buttons)

      self._easy_trip_voice_toggle = toggle_item(
        "Speak Nav Intent",
        "Speaks driving intent (e.g. 'Driver, check blind spot.' before automated blinkers). Separate from Spoken Control Status.",
        initial_state=et_cfg["voice_intent_enabled"],
        callback=self._on_easy_trip_voice_intent,
      )
      self._easy_trip_voice_toggle.action_item.set_enabled(True)
      self._all_items.append(self._easy_trip_voice_toggle)

      self._easy_trip_speed_toggle = toggle_item(
        "Easy Trip Speed Assist",
        "Personality-tuned slowdowns, quick post-turn recovery, advisory stop coasting & brake alerts. OFF = normal cruise.",
        initial_state=bool(et_cfg.get("speed_assist_enabled", False)),
        callback=self._on_easy_trip_speed_assist,
      )
      self._easy_trip_speed_toggle.action_item.set_enabled(True)
      self._all_items.append(self._easy_trip_speed_toggle)

      self._easy_trip_dest_keyboard = Keyboard(max_text_size=80)
      self._easy_trip_dest_btn = button_item(
        "Destination",
        self._get_easy_trip_dest_text,
        description="Search street, Missouri business, ZIP, or lat, lon. For full pick-list & presets tap EASY TRIP on the home screen.",
        callback=self._on_easy_trip_dest_click,
      )
      self._all_items.append(self._easy_trip_dest_btn)

      self._easy_trip_clear_btn = button_item(
        "Clear Destination",
        "Clear",
        description="Clears only the saved Easy Trip destination.",
        callback=self._on_easy_trip_clear_dest,
      )
      self._all_items.append(self._easy_trip_clear_btn)

    # ── Section 1: Pre-AP Driving Features ──
    self._all_items.append(section_header_item("Pre-AP Driving Features"))
    
    self._tesla_gps_toggle = toggle_item(
      "Tesla GPS Assist",
      description="Use motion-corrected Tesla GPS for maps, navigation and curve planning, with comma GPS fallback. Change while parked.",
      initial_state=tesla_gps_enabled(),
      callback=self._on_tesla_gps_assist,
      enabled=self._can_change_tesla_gps_assist(),
    )
    self._all_items.append(self._tesla_gps_toggle)
    for toggle in PREAP_TOGGLES:
      param_key = toggle["param"]
      
      # Map Tap Lane Change back to its original key to preserve existing user settings
      if param_key == "NAPTapLaneChange":
        param_key = NAPParamKeys.TAP_LANE_CHANGE
        
      self._add_toggle(
        param_key,
        toggle["title"],
        toggle["description"],
      )

    self._add_toggle(
      NAPParamKeys.LANE_CENTERING,
      "Lane Centering Assist (Experimental)",
      "Gently correct toward your selected lane position on clearly marked roads above 20 mph. "
      "Works with Lane Clearance Guard, which can constrain the correction near a detected boundary. Yields during turns, signaling and driver steering. "
      "The green path still shows the original model prediction. Changes apply during a trip.",
    )
    self._spoken_status_toggle = toggle_item(
      "Spoken Control Status",
      "Optional voice messages for driver steering, steering assistance resuming, and speed control enabling. "
      "Standard alerts take priority. Off by default. Changes apply during a trip.",
      read_spoken_enabled(), callback=self._on_spoken_status,
    )
    self._spoken_status_toggle.action_item.set_enabled(True)
    self._all_items.append(self._spoken_status_toggle)

    self._add_toggle(
      NAPParamKeys.LANE_CLEARANCE_GUARD,
      "Lane Clearance Guard (Experimental)",
      "Adds bounded steering correction when the predicted path leaves too little space to a detected lane line. "
      "For clearly marked roads above 20 mph. Yields to driver steering and signaling. "
      "Works with Lane Centering Assist: preserves your preferred lane position when there is space, and constrains the combined correction near a detected boundary. Changes apply during a trip; correction ramps in. "
      "Cannot guarantee lane containment. The green path remains the original model prediction.",
    )
    strength = self._params.get(NAPParamKeys.LANE_CENTERING_STRENGTH, return_default=True)
    self._centering_buttons = multiple_button_item(
      "Centering Strength",
      "Start with Low. Higher settings apply more correction, up to a bounded limit. "
      "Experimental: not road-validated and cannot guarantee lane centering.",
      buttons=["Low", "Medium", "High"], button_width=180,
      selected_index=max(0, min(2, int(strength) - 1)),
      callback=self._on_centering_strength,
    )
    self._centering_buttons.action_item.set_enabled(True)
    self._all_items.append(self._centering_buttons)

    lane_offset = int(self._params.get("NAPLaneCenterOffset", return_default=True))
    self._lane_position_buttons = multiple_button_item(
      "Lane Position",
      "Shifts the lane-centering target left or right without changing steering strength. "
      "Center uses the geometric midpoint between the detected lane lines. "
      "Changes apply during a trip.",
      buttons=['Left 12"', 'Left 9"', 'Left 6"', "Center", 'Right 6"', 'Right 9"', 'Right 12"'],
      button_width=115,
      selected_index=max(0, min(6, lane_offset + 3)),
      callback=self._on_lane_position,
    )
    self._lane_position_buttons.action_item.set_enabled(True)
    self._all_items.append(self._lane_position_buttons)

    self._curve_comfort_buttons = multiple_button_item(
      "Curve Slowdown",
      "Adjust optional Corner Assist and mapped-curve slowing when those features are enabled. "
      "More slows earlier/lower; Standard and Mild allow progressively higher road-curve speeds. "
      "Map Driving Assist includes forward-path curve checks. Lead and stop requests retain priority. "
      "Changes apply during a trip.",
      buttons=["More", "Standard", "Mild"], button_width=180,
      selected_index=PROFILE_NAMES.index(read_curve_comfort().name),
      callback=self._on_curve_comfort,
    )
    self._curve_comfort_buttons.action_item.set_enabled(True)
    self._all_items.append(self._curve_comfort_buttons)

    if read_takeover_config is not None:
      self._takeover_keyboard = Keyboard(max_text_size=10)
      self._takeover_low_btn = button_item(
        "Steer Takeover (<15 mph)",
        self._get_takeover_low_text,
        description="Torque threshold (Nm) to override steering below 15 mph (range 2.0–10.0, default 5.0). Lower = cancels more easily; higher = resists road/rack torque. Hands-on level 3 always overrides.",
        callback=lambda: self._on_takeover_click("low_speed_nm", "Low-Speed Takeover (<15 mph, Nm)", TAKEOVER_LOW_MIN, TAKEOVER_LOW_MAX),
      )
      self._all_items.append(self._takeover_low_btn)
      self._takeover_high_btn = button_item(
        "Steer Takeover (≥15 mph)",
        self._get_takeover_high_text,
        description="Torque threshold (Nm) to override steering at or above 15 mph (range 2.0–8.0, default 3.0). Applies live within 1 s. Hands-on level 3 always overrides.",
        callback=lambda: self._on_takeover_click("high_speed_nm", "High-Speed Takeover (≥15 mph, Nm)", TAKEOVER_HIGH_MIN, TAKEOVER_HIGH_MAX),
      )
      self._all_items.append(self._takeover_high_btn)

    self._all_items.append(section_header_item("Engagement Statistics"))
    stats = ui_state.engagement_stats
    self._stats_strip_toggle = toggle_item(
      "Show Engagement Stats On Road",
      "Compact trip and tracked-total percentages with engaged hours. Display only; does not affect driving.",
      stats.show_onroad, callback=stats.set_show_onroad,
    )
    self._all_items.append(self._stats_strip_toggle)
    for key, title in (("trip", "This Drive"), ("total", "Tracked Total")):
      self._all_items.append(text_item(
        title, lambda key=key: summary_text(stats.snapshot()[key]),
        description=lambda key=key: self._engagement_description(key),
      ))
    for mode, title in (("both", "Steering + Speed"), ("steering", "Steering Only"),
                        ("speed", "Speed Only"), ("manual", "Manual Driving")):
      self._all_items.append(text_item(
        title, lambda mode=mode: duration(stats.snapshot()['total'][mode]),
        description="Total time since this tracker was enabled.",
      ))
    self._all_items.append(text_item(
      "Existing Mileage History", self._engagement_mileage,
      description="Distance-based percentage and engaged miles; separate from time totals.",
    ))

    # ── Section 2: Longitudinal Control ──
    self._all_items.append(section_header_item("Longitudinal Control"))

    self._add_toggle(
      NAPParamKeys.PEDAL_ENABLED,
      "Pedal Interceptor",
      "Enable Comma Pedal hardware for direct throttle control. Requires reboot.",
      enabled=ui_state.is_offroad,
      needs_reboot=True,
    )

    self._add_toggle(
      NAPParamKeys.ADAPTIVE_ACCEL,
      "Adaptive Accel Limits",
      "Limits added acceleration when the selected following gap is short or vision-lead range is inconsistent. "
      "Braking requests retain priority. Uses the shared smooth recovery. Changes apply during a trip.",
    )

    self._add_toggle(
      "NAPMovingEngagement",
      "Immediate Moving Engagement",
      "Seed initial positive acceleration immediately when engaging while moving instead of ramping up smoothly "
      "from neutral. Keep off for gentler engagement transitions. Changes apply during a trip.",
    )

    self._auto_speed_limit_toggle = toggle_item(
      "Auto Speed Limit (MPP)",
      "Automatically update set speed to map speed limits (preserving your stalk offset) in both Normal and Experimental mode. "
      "Also gates Anticipatory Speed Limits. Turn off for manual stalk control only. Changes apply during a trip.",
      initial_state=read_auto_speed_limit(),
      callback=self._on_auto_speed_limit,
    )
    self._all_items.append(self._auto_speed_limit_toggle)

    self._lead_closing_assist_toggle = toggle_item(
      "Lead Closing Rate Assist",
      "Anticipates lead vehicle deceleration by applying early regenerative braking when closing fast (closing speed >= 4 mph), reducing latency before stopping.",
      initial_state=read_lead_closing_assist(),
      callback=self._on_lead_closing_assist,
    )
    self._all_items.append(self._lead_closing_assist_toggle)

    self._fast_pedal_lift_toggle = toggle_item(
      "Fast Throttle Lift",
      "Quickly releases accelerator pedal voltage to motor neutral whenever deceleration is commanded, eliminating coast lag before braking or regen.",
      initial_state=read_fast_lead_lift(),
      callback=self._on_fast_pedal_lift,
    )
    self._all_items.append(self._fast_pedal_lift_toggle)

    follow_dist = self._params.get(NAPParamKeys.FOLLOW_DISTANCE, return_default=True)
    self._follow_buttons = multiple_button_item(
      "Follow Distance",
      "Time gap + 4.5 m stopped gap (speed-dependent). At 30 mph: 46–120 ft · at 60 mph: 76–226 ft. Personality sets accel/jerk only.",
      buttons=["0.7s", "0.95s", "1.2s", "1.5s", "1.8s", "2.1s", "2.4s"],
      button_width=95,
      selected_index=max(0, min(6, follow_dist - 1)),
      callback=self._on_follow_distance,
    )
    self._all_items.append(self._follow_buttons)

    # ── Section 3: Pedal Hardware ──
    self._all_items.append(section_header_item("Pedal Hardware"))


    pedal_bus = self._params.get(NAPParamKeys.PEDAL_CAN_BUS, return_default=True)
    self._pedal_bus_buttons = multiple_button_item(
      "Pedal CAN Bus",
      "Select which CAN bus the Comma Pedal is connected to. Requires reboot.",
      buttons=["Bus 0", "Bus 2"],
      button_width=150,
      selected_index=0 if pedal_bus == 0 else 1,
      callback=self._on_pedal_can_bus,
    )
    self._pedal_bus_buttons.action_item.set_enabled(ui_state.is_offroad)
    self._all_items.append(self._pedal_bus_buttons)

    self._pedal_calib_status = text_item(
      "Pedal Calibration",
      lambda: "Calibrated" if self._params.get_bool(NAPParamKeys.PEDAL_CALIB_DONE) else "Not Calibrated",
      description="Shows whether the pedal interceptor has been calibrated.",
    )
    self._all_items.append(self._pedal_calib_status)

    self._calibrate_pedal_btn = button_item(
      "Calibrate Pedal",
      "Start",
      description="Run the pedal calibration routine. Vehicle must be stationary with ignition on.",
      callback=self._on_calibrate_pedal,
      )
    self._calibrate_pedal_btn.action_item.set_enabled(ui_state.is_offroad)
    self._all_items.append(self._calibrate_pedal_btn)

    # ── Section 4: Radar ──
    self._all_items.append(section_header_item("Radar"))
    self._vision_leads_toggle = toggle_item(
      "Vision Lead Diagnostics",
      "Show the vision model’s lead estimates: cyan for now, amber for 2 and 4 seconds ahead. "
      "These can describe the same object. Box sizes are illustrative; this is not a view of all nearby objects. "
      "Display only; changes apply during a trip.",
      read_vision_leads(), callback=self._on_vision_leads,
    )
    self._all_items.append(self._vision_leads_toggle)


    self._add_toggle(
      NAPParamKeys.RADAR_ENABLED,
      "Radar Enabled",
      "Enable the stock Bosch radar for lead car detection. Requires reboot.",
      enabled=ui_state.is_offroad,
      needs_reboot=True,
    )

    self._add_toggle(
      NAPParamKeys.RADAR_BEHIND_NOSECONE,
      "Radar Behind Nosecone",
      "Apply signal attenuation adjustment for radar mounted behind the nosecone. Requires reboot.",
      enabled=ui_state.is_offroad,
      needs_reboot=True,
    )

    self._radar_offset_keyboard = Keyboard(max_text_size=10)
    self._radar_offset_btn = button_item(
      "Radar Lateral Offset",
      self._get_radar_offset_text,
      description=(
        "Lateral offset in meters added to radar yRel. Negative shifts leads toward the left of current radar "
        + "reading; positive shifts right. Example: -0.27 for the 3D-printed factory-location mount."
      ),
      callback=self._on_radar_offset_click,
    )
    self._all_items.append(self._radar_offset_btn)

    self._calibrate_radar_btn = button_item(
      "Calibrate Radar",
      "Start",
      description="Run the radar calibration routine.",
      callback=self._on_calibrate_radar,
    )
    self._calibrate_radar_btn.action_item.set_enabled(ui_state.is_offroad)
    self._all_items.append(self._calibrate_radar_btn)

    self._test_radar_btn = button_item(
      "Test Radar",
      "Test",
      description="Test radar connectivity and verify signals.",
      callback=self._on_test_radar,
    )
    self._test_radar_btn.action_item.set_enabled(ui_state.is_offroad)
    self._all_items.append(self._test_radar_btn)

    # ── Section 6: Advanced ──
    self._all_items.append(section_header_item("Advanced"))

    # Force Pre-AP is always on for now — grayed out in the ON position
    self._params.put_bool(NAPParamKeys.FORCE_PRE_AP, True)
    self._add_toggle(
      NAPParamKeys.FORCE_PRE_AP,
      "Force Pre-AP Mode",
      "Force the system to treat this vehicle as a Pre-Autopilot Tesla.",
      enabled=False,
    )

    for toggle in PREAP_DEV_TOGGLES:
      self._add_toggle(
        toggle["param"],
        toggle["title"],
        toggle["description"],
      )

    # ── Section 7: Actions ──
    self._all_items.append(section_header_item("Actions"))

    self._backup_epas_btn = button_item(
      "Backup EPAS",
      "Extract",
      description="Extract and save stock EPAS firmware image without flashing.",
      callback=self._on_backup_epas,
    )
    self._backup_epas_btn.action_item.set_enabled(ui_state.is_offroad)
    self._all_items.append(self._backup_epas_btn)

    self._flash_epas_btn = button_item(
      "Flash EPAS",
      "Flash",
      description="Flash the EPAS (Electric Power Assisted Steering) firmware.",
      callback=self._on_flash_epas,
    )
    self._flash_epas_btn.action_item.set_enabled(ui_state.is_offroad)
    self._all_items.append(self._flash_epas_btn)

    self._restore_epas_btn = button_item(
      "Restore EPAS",
      "Restore",
      description="Restore stock EPAS firmware image.",
      callback=self._on_restore_epas,
    )
    self._restore_epas_btn.action_item.set_enabled(ui_state.is_offroad)
    self._all_items.append(self._restore_epas_btn)

    self._emergency_disable_btn = button_item(
      "Emergency Disable",
      "Disable",
      description="Immediately disable pedal interceptor and clear calibration. Restart required.",
      callback=self._on_emergency_disable,
    )
    self._all_items.append(self._emergency_disable_btn)

    self._reset_defaults_btn = button_item(
      "Reset to Defaults",
      "Reset",
      description="Reset all NAP settings to factory defaults. This cannot be undone.",
      callback=self._on_reset_defaults,
    )
    self._reset_defaults_btn.action_item.set_enabled(ui_state.is_offroad)
    self._all_items.append(self._reset_defaults_btn)

    # ── Acknowledgments ──
    self._all_items.append(section_header_item("Acknowledgments"))
    self._all_items.append(CreditsBlock(acknowledgments_html()))

  def _add_toggle(self, param_key: str, title: str, description: str,
                   enabled: bool | None = None, needs_reboot: bool = False):
    """Helper to add a toggle item and register it for state refresh."""
    kwargs = {}
    if enabled is not None:
      kwargs['enabled'] = enabled

    def on_toggle(state, k=param_key):
      self._params.put_bool(k, state)
      if needs_reboot:
        self._show_reboot_modal()

    item = toggle_item(
      title,
      description=description,
      initial_state=self._params.get_bool(param_key),
      callback=on_toggle,
      **kwargs,
    )
    self._toggle_map[param_key] = item
    self._all_items.append(item)

  # ── Multiple-button callbacks ──

  def _on_curve_comfort(self, index: int):
    if not 0 <= index < len(PROFILE_NAMES):
      return
    try:
      write_curve_comfort(PROFILE_NAMES[index])
    except OSError:
      gui_app.push_widget(ConfirmDialog("Could not save Curve Slowdown. Please try again.", "OK"))
    self._curve_comfort_buttons.action_item.set_selected_button(
      PROFILE_NAMES.index(read_curve_comfort().name))

  def _on_centering_strength(self, index: int):
    self._params.put(NAPParamKeys.LANE_CENTERING_STRENGTH, index + 1)

  def _on_lane_position(self, index: int):
    # UI indexes 0..6 map to signed settings -3..+3.
    self._params.put("NAPLaneCenterOffset", index - 3)

  def _on_follow_distance(self, index: int):
    self._params.put(NAPParamKeys.FOLLOW_DISTANCE, index + 1)

  def _on_pedal_can_bus(self, index: int):
    self._params.put(NAPParamKeys.PEDAL_CAN_BUS, PEDAL_CAN_BUS_VALUES[index])
    self._show_reboot_modal()

  def _get_radar_offset(self) -> float:
    raw = self._params.get(NAPParamKeys.RADAR_OFFSET, return_default=True)
    try:
      return float(raw) if raw is not None else 0.0
    except (TypeError, ValueError):
      return 0.0

  def _get_radar_offset_text(self) -> str:
    return f"{self._get_radar_offset():+.2f}m"

  def _on_radar_offset_click(self):
    self._radar_offset_keyboard.reset(min_text_size=1)
    self._radar_offset_keyboard.set_title("Radar Lateral Offset (m)")
    self._radar_offset_keyboard.set_text(f"{self._get_radar_offset():.2f}")
    self._radar_offset_keyboard.set_callback(self._on_radar_offset_submit)
    gui_app.push_widget(self._radar_offset_keyboard)

  def _on_radar_offset_submit(self, result: DialogResult):
    if result != DialogResult.CONFIRM:
      return
    try:
      text = (self._radar_offset_keyboard.text or "").strip()
      value = float(text)
    except (TypeError, ValueError, AttributeError):
      return  # silently reject blank/non-numeric input; label stays at prior value
    value = max(RADAR_OFFSET_MIN, min(RADAR_OFFSET_MAX, value))
    # Pass raw float (matches the BRAKE_FACTOR put pattern). Params
    # previously got str(value) which threw inside Params for FLOAT-typed
    # keys; exception propagated out of the Keyboard Enter callback,
    # crashing the UI and leaving the Params value unset (label stuck at
    # the 0.0 default). Keep the try/except so no future value ever kills
    # the UI.
    try:
      self._params.put(NAPParamKeys.RADAR_OFFSET, value)
    except Exception:
      pass

  # ── Script runner ──

  def _show_script_runner(self, title: str, instructions: str, script_module: str):
    """Launch the script runner as a separate process that takes over the screen."""
    script_path = os.path.join(BASEDIR, "scripts", "nap", "run_script.py")
    log_path = "/tmp/nap_script_runner.log"

    with open(log_path, "w") as log_file:
      subprocess.Popen(
        ["python", script_path, title, script_module, instructions],
        cwd=BASEDIR,
        start_new_session=True,
        stdout=log_file,
        stderr=log_file,
      )

  # ── Action button callbacks ──

  def _on_calibrate_pedal(self):
    self._show_script_runner(
      title="Pedal Calibration",
      instructions=CALIBRATE_PEDAL_INSTRUCTIONS,
      script_module="scripts.nap.calibrate_pedal",
    )

  def _on_calibrate_radar(self):
    self._show_script_runner(
      title="Radar Calibration",
      instructions=CALIBRATE_RADAR_INSTRUCTIONS,
      script_module="scripts.nap.calibrate_radar",
    )

  def _on_test_radar(self):
    self._show_script_runner(
      title="Radar Test",
      instructions=TEST_RADAR_INSTRUCTIONS,
      script_module="scripts.nap.test_radar",
    )

  def _on_flash_epas(self):
    self._show_script_runner(
      title="Flash EPAS Firmware",
      instructions=FLASH_EPAS_INSTRUCTIONS,
      script_module="scripts.nap.flash_epas",
    )

  def _on_backup_epas(self):
    self._show_script_runner(
      title="Backup EPAS Firmware",
      instructions=BACKUP_EPAS_INSTRUCTIONS,
      script_module="scripts.nap.extract_epas",
    )

  def _on_restore_epas(self):
    self._show_script_runner(
      title="Restore EPAS Firmware",
      instructions=RESTORE_EPAS_INSTRUCTIONS,
      script_module="scripts.nap.restore_epas",
    )

  def _show_reboot_modal(self):
    """Show a modal prompting the user to reboot for the change to take effect."""
    def confirm_callback(result: int):
      if result == DialogResult.CONFIRM:
        self._params.put_bool("DoReboot", True)

    content = "<h1>Reboot Required</h1><br><p>This change requires a reboot to take effect.</p>"
    dlg = ConfirmDialog(content, "Reboot", cancel_text="Ignore", rich=True, callback=confirm_callback)
    gui_app.push_widget(dlg)

  def _on_emergency_disable(self):
    def confirm_callback(result: int):
      if result == DialogResult.CONFIRM:
        self._params.put_bool(NAPParamKeys.PEDAL_ENABLED, False)
        self._params.put_bool(NAPParamKeys.PEDAL_CALIB_DONE, False)
        self._refresh_toggles()

    content = (
      "<h1>Emergency Disable</h1><br>"
      + "<p>This will disable the pedal interceptor and clear calibration. "
      + "You will need to restart the device for changes to take effect.</p>"
    )
    dlg = ConfirmDialog(content, "Disable", rich=True, callback=confirm_callback)
    gui_app.push_widget(dlg)

  def _on_reset_defaults(self):
    def confirm_callback(result: int):
      if result == DialogResult.CONFIRM:
        self._reset_all_to_defaults()
        self._refresh_toggles()

    content = (
      "<h1>Reset to Defaults</h1><br>"
      + "<p>This will reset all NAP settings to their factory default values. "
      + "This action cannot be undone.</p>"
    )
    dlg = ConfirmDialog(content, "Reset All", rich=True, callback=confirm_callback)
    gui_app.push_widget(dlg)

  def _reset_all_to_defaults(self):
    """Write default value for each NAP param."""
    write_curve_comfort(DEFAULT_PROFILE)
    for key, default in DEFAULTS.items():
      if isinstance(default, bool):
        self._params.put_bool(key, default)
      elif isinstance(default, (int, float)):
        self._params.put(key, default)
    self._params.put_bool("NAPMovingEngagement", False)
    # Force Pre-AP is locked on in the panel but DEFAULTS keeps it off
    # for non-UI consumers. Re-apply the lock after the wholesale loop
    # so reset doesn't silently flip the invariant.
    self._params.put_bool(NAPParamKeys.FORCE_PRE_AP, True)

  # ── Render / lifecycle ──

  def _render(self, rect):
    self._scroller.render(rect)

  def show_event(self):
    self._scroller.show_event()
    self._refresh_toggles()

  def _engagement_description(self, key):
    snap = ui_state.engagement_stats.snapshot()
    if snap['storage_error']:
      return snap['storage_error']
    data = summarize(snap[key])
    prefix = "This trip" if key == 'trip' else "Since time tracking was enabled"
    return (f"{prefix}: {duration(data['drive'])} driving. "
            "Engaged = steering or speed assistance active. Traffic stops in Drive count; parked time does not.")

  def _engagement_mileage(self):
    value = ui_state.engagement_stats.snapshot()['mileage']
    if value is None:
      return 'Unavailable'
    total = value['manual'] + value['engaged']
    pct = 100. * value['engaged'] / total if total else 0.
    return f"{pct:.1f}% · {value['engaged']:,.0f} mi"

  def _on_auto_speed_limit(self, enabled):
    write_auto_speed_limit(enabled)
    self._auto_speed_limit_toggle.action_item.set_state(read_auto_speed_limit())

  def _on_lead_closing_assist(self, enabled):
    write_lead_closing_assist(enabled)
    self._lead_closing_assist_toggle.action_item.set_state(read_lead_closing_assist())

  def _on_fast_pedal_lift(self, enabled):
    write_fast_lead_lift(enabled)
    self._fast_pedal_lift_toggle.action_item.set_state(read_fast_lead_lift())

  def _on_vision_leads(self, enabled):
    if not write_vision_leads(enabled):
      gui_app.push_widget(ConfirmDialog("Could not save Vision Lead Diagnostics. Please try again.", "OK"))
    self._vision_leads_toggle.action_item.set_state(read_vision_leads())

  def _on_spoken_status(self, enabled):
    write_spoken_enabled(enabled)
    self._spoken_status_toggle.action_item.set_state(read_spoken_enabled())

  @staticmethod
  def _can_change_tesla_gps_assist():
    if ui_state.is_offroad:
      return True
    try:
      sm = ui_state.sm
      if not sm.all_checks(["carState", "selfdriveState"]):
        return False
      car, drive = sm["carState"], sm["selfdriveState"]
      return car.gearShifter == "park" and abs(car.vEgo) < .01 and not drive.enabled and not drive.active
    except (AttributeError, KeyError):
      return False

  def _on_tesla_gps_assist(self, enabled):
    if self._can_change_tesla_gps_assist():
      set_tesla_gps_enabled(enabled)
    self._tesla_gps_toggle.action_item.set_state(tesla_gps_enabled())

  def _on_easy_trip_enabled(self, enabled):
    if write_easy_trip_config is not None:
      write_easy_trip_config({"enabled": bool(enabled)})

  def _on_easy_trip_mode(self, index: int):
    if write_easy_trip_config is not None:
      write_easy_trip_config({"mode": "intent" if index == 1 else "shadow"})

  def _on_easy_trip_voice_intent(self, enabled):
    if write_easy_trip_config is not None:
      write_easy_trip_config({"voice_intent_enabled": bool(enabled)})

  def _on_easy_trip_speed_assist(self, enabled):
    if write_easy_trip_config is not None:
      write_easy_trip_config({"speed_assist_enabled": bool(enabled)})

  def _get_easy_trip_dest_text(self) -> str:
    if read_easy_trip_config is None:
      return "Unavailable"
    text = read_easy_trip_config().get("destination_text") or ""
    return text[:24] if text else "Not set"

  def _on_easy_trip_dest_click(self):
    if read_easy_trip_config is None:
      return
    self._easy_trip_dest_keyboard.reset(min_text_size=1)
    self._easy_trip_dest_keyboard.set_title("Street, business, ZIP, or lat, lon")
    self._easy_trip_dest_keyboard.set_text("")
    self._easy_trip_dest_keyboard.set_callback(self._on_easy_trip_dest_submit)
    gui_app.push_widget(self._easy_trip_dest_keyboard)

  def _on_easy_trip_dest_submit(self, result: DialogResult):
    if result != DialogResult.CONFIRM or write_easy_trip_config is None:
      return
    text = (self._easy_trip_dest_keyboard.text or "").strip()
    if not text:
      return
    if search_easy_trip_destinations is not None and record_easy_trip_recent is not None:
      hits, _ = search_easy_trip_destinations(text, limit=1, allow_online=True)
      if hits:
        h = hits[0]
        record_easy_trip_recent(h["name"], h["label"], h["lat"], h["lon"])
        return
    write_easy_trip_config({"enabled": True, "destination_text": text})

  def _get_takeover_low_text(self) -> str:
    if read_takeover_config is None:
      return "5.0 Nm"
    return f"{read_takeover_config()['low_speed_nm']:.1f} Nm"

  def _get_takeover_high_text(self) -> str:
    if read_takeover_config is None:
      return "3.0 Nm"
    return f"{read_takeover_config()['high_speed_nm']:.1f} Nm"

  def _on_takeover_click(self, key: str, title: str, lo: float, hi: float):
    if read_takeover_config is None:
      return
    cur = read_takeover_config()[key]
    self._takeover_active_key = key
    self._takeover_active_bounds = (lo, hi)
    self._takeover_keyboard.reset(min_text_size=1)
    self._takeover_keyboard.set_title(f"{title} [{lo:.1f}–{hi:.1f}]")
    self._takeover_keyboard.set_text(f"{cur:.1f}")
    self._takeover_keyboard.set_callback(self._on_takeover_submit)
    gui_app.push_widget(self._takeover_keyboard)

  def _on_takeover_submit(self, result: DialogResult):
    if result != DialogResult.CONFIRM or write_takeover_config is None:
      return
    try:
      val = float((self._takeover_keyboard.text or "").strip())
    except (TypeError, ValueError, AttributeError):
      return
    lo, hi = getattr(self, "_takeover_active_bounds", (2.0, 10.0))
    key = getattr(self, "_takeover_active_key", "low_speed_nm")
    val = max(lo, min(hi, val))
    try:
      write_takeover_config({key: val})
    except OSError:
      gui_app.push_widget(ConfirmDialog("Could not save steering takeover setting.", "OK"))

  def _on_easy_trip_clear_dest(self):
    if clear_easy_trip_destination is not None:
      clear_easy_trip_destination()
    elif write_easy_trip_config is not None:
      write_easy_trip_config({"destination_text": "", "destination_lat": None, "destination_lon": None})

  def _refresh_toggles(self):
    """Sync all toggle states from params (handles external changes)."""
    if read_easy_trip_config is not None and hasattr(self, "_easy_trip_toggle"):
      et_cfg = read_easy_trip_config()
      self._easy_trip_toggle.action_item.set_state(et_cfg["enabled"])
      if hasattr(self, "_easy_trip_speed_toggle"):
        self._easy_trip_speed_toggle.action_item.set_state(bool(et_cfg.get("speed_assist_enabled", False)))
      self._easy_trip_voice_toggle.action_item.set_state(et_cfg["voice_intent_enabled"])
      self._easy_trip_mode_buttons.action_item.set_selected_button(1 if et_cfg["mode"] == "intent" else 0)
    self._tesla_gps_toggle.action_item.set_state(tesla_gps_enabled())
    self._tesla_gps_toggle.action_item.set_enabled(self._can_change_tesla_gps_assist())
    self._vision_leads_toggle.action_item.set_state(read_vision_leads())
    self._auto_speed_limit_toggle.action_item.set_state(read_auto_speed_limit())
    self._lead_closing_assist_toggle.action_item.set_state(read_lead_closing_assist())
    self._fast_pedal_lift_toggle.action_item.set_state(read_fast_lead_lift())
    self._spoken_status_toggle.action_item.set_state(read_spoken_enabled())
    self._spoken_status_toggle.action_item.set_enabled(True)
    self._stats_strip_toggle.action_item.set_state(ui_state.engagement_stats.show_onroad)
    for key, item in self._toggle_map.items():
      item.action_item.set_state(self._params.get_bool(key))

    self._centering_buttons.action_item.set_selected_button(max(0, min(2,
      int(self._params.get(NAPParamKeys.LANE_CENTERING_STRENGTH, return_default=True)) - 1)))
    self._centering_buttons.action_item.set_enabled(True)

    lane_offset = int(self._params.get("NAPLaneCenterOffset", return_default=True))
    self._lane_position_buttons.action_item.set_selected_button(
      max(0, min(6, lane_offset + 3))
    )
    self._lane_position_buttons.action_item.set_enabled(True)

    self._curve_comfort_buttons.action_item.set_selected_button(
      PROFILE_NAMES.index(read_curve_comfort().name))
    self._curve_comfort_buttons.action_item.set_enabled(True)

    # Refresh multiple-button selections
    follow_dist = self._params.get(NAPParamKeys.FOLLOW_DISTANCE, return_default=True)
    self._follow_buttons.action_item.set_selected_button(
      max(0, min(6, follow_dist - 1)))

    pedal_bus = self._params.get(NAPParamKeys.PEDAL_CAN_BUS, return_default=True)
    self._pedal_bus_buttons.action_item.set_selected_button(
      0 if pedal_bus == 0 else 1)

