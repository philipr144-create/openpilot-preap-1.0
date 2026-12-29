import types
import unittest
from unittest.mock import patch

from openpilot.selfdrive.ui.onroad import hud_renderer
from openpilot.selfdrive.ui.onroad.hud_renderer import classify_intent, classify_turn_hud, HudRenderer


class IntentHud(unittest.TestCase):
  def state(self, **updates):
    values = dict(enabled=True, gas=False, brake=False, steering=False,
                  left_blinker=False, right_blinker=False, decision={},
                  should_stop=False, stopping=False, source="cruise",
                  accel=0., lead_distance=None)
    values.update(updates)
    return classify_intent(**values)

  def turn_state(self, **updates):
    values = dict(enabled=True, gas=False, brake=False, steering=False,
                  left_blinker=False, right_blinker=False, decision={},
                  should_stop=False, stopping=False, source="cruise",
                  accel=0., lead_distance=None, lat_active=True,
                  long_active=True, steer_fault=False, city_status=None,
                  alert_text1="", alert_text2="", alert_status="normal")
    values.update(updates)
    return classify_turn_hud(**values)

  def test_priority_and_longitudinal_sources(self):
    self.assertEqual(self.state(enabled=False)[0], "ASSIST READY")
    self.assertEqual(self.state(brake=True, should_stop=True)[0], "DRIVER BRAKING")
    self.assertEqual(self.state(should_stop=True, source="e2e", accel=-2.5)[:2],
                     ("MAX REGEN", "MODEL STOP"))
    self.assertEqual(self.state(source="lead0", lead_distance=72.)[:2],
                     ("FOLLOWING", "LEAD"))
    self.assertEqual(self.state(source="e2e")[:2], ("END-TO-END", "MODEL"))
    self.assertEqual(self.state(accel=-.4)[0], "SLOWING")
    self.assertEqual(self.state(accel=.4)[0], "ACCELERATING")

  def test_city_turn_direction_and_geometry_wait(self):
    decision = dict(city_turns_enabled=True, manual_turn_direction=1,
                    final_desire="none")
    self.assertEqual(self.state(left_blinker=True, decision=decision)[0],
                     "CHECKING LEFT")
    decision["final_desire"] = "turnLeft"
    self.assertEqual(self.state(left_blinker=True, decision=decision)[:2],
                     ("TURNING LEFT", "CITY TURN"))
    # A stale/mismatched direction cannot be shown as an active City Turn.
    self.assertEqual(self.state(right_blinker=True, decision=decision)[0],
                     "CRUISING")

  def test_separate_steering_and_speed_during_turn(self):
    decision = dict(city_turns_enabled=True, manual_turn_direction=2,
                    final_desire="turnRight")
    city = dict(title="CITY TURN: TURN ASSIST", source="CITY TURNS",
                detail="Steering and turn-speed assistance active",
                kind="turn", target_mps=6.5)
    view = self.turn_state(right_blinker=True, decision=decision,
                           city_status=city, source="lead0",
                           lead_distance=42., accel=-0.6)
    self.assertEqual(view["steer_label"], "TURNING RIGHT")
    self.assertEqual(view["steer_kind"], "turn")
    self.assertEqual(view["speed_label"], "TURN SLOWING")
    self.assertEqual(view["speed_kind"], "slow")
    self.assertFalse(view["takeover_active"])

    # Driver accel keeps steering turn visible separately from speed override.
    view_gas = self.turn_state(right_blinker=True, decision=decision,
                               city_status=city, gas=True, source="cruise")
    self.assertEqual(view_gas["steer_label"], "TURNING RIGHT")
    self.assertEqual(view_gas["speed_label"], "DRIVER ACCEL")
    self.assertEqual(view_gas["title"], "DRIVER ACCEL")

    # Non-turn driving splits lane keep and lead following cleanly.
    view_follow = self.turn_state(source="lead1", lead_distance=60.)
    self.assertEqual(view_follow["steer_label"], "LANE KEEP")
    self.assertEqual(view_follow["speed_label"], "FOLLOWING")

  def test_takeover_warnings_always_have_priority(self):
    decision = dict(city_turns_enabled=True, manual_turn_direction=2,
                    final_desire="turnRight")
    city_ok = dict(title="CITY TURN: TURN ASSIST", source="CITY TURNS",
                   detail="Active", kind="turn", target_mps=6.0)
    # 1. EPAS steer fault beats active turn, gas, brake, and steering override.
    v_fault = self.turn_state(right_blinker=True, decision=decision,
                              city_status=city_ok, brake=True, gas=True,
                              steering=True, steer_fault=True)
    self.assertTrue(v_fault["takeover_active"])
    self.assertEqual(v_fault["kind"], "takeover")
    self.assertEqual(v_fault["steer_label"], "EPAS FAULT")
    self.assertEqual(v_fault["speed_label"], "DRIVER BRAKING")

    # 2. Critical selfdriveState alert beats city turn and gas press.
    v_alert = self.turn_state(right_blinker=True, decision=decision,
                              city_status=city_ok, gas=True,
                              alert_text1="CANNOT MAKE TURN",
                              alert_text2="STEER NOW — TAKE CONTROL",
                              alert_status="critical")
    self.assertTrue(v_alert["takeover_active"])
    self.assertEqual(v_alert["title"], "CANNOT MAKE TURN")
    self.assertEqual(v_alert["steer_label"], "TAKE CONTROL")
    self.assertEqual(v_alert["speed_label"], "DRIVER ACCEL")

    # 3. City turn takeover (e.g. stale/unavailable turn data) beats turn/gas.
    city_bad = dict(title="CITY TURN: UNAVAILABLE", source="CITY TURNS",
                    detail="Turn data unavailable; driver control needed",
                    kind="takeover", target_mps=None)
    v_city = self.turn_state(right_blinker=True, decision=decision,
                             city_status=city_bad, gas=True)
    self.assertTrue(v_city["takeover_active"])
    self.assertEqual(v_city["title"], "CITY TURN: UNAVAILABLE")
    self.assertEqual(v_city["kind"], "takeover")
    self.assertEqual(v_city["speed_label"], "DRIVER ACCEL")

    # 4. Steering override beats brake/gas/turn in headline & steering chip.
    v_ovr = self.turn_state(right_blinker=True, decision=decision,
                            city_status=city_ok, brake=True, steering=True)
    self.assertEqual(v_ovr["title"], "DRIVER STEERING")
    self.assertEqual(v_ovr["steer_label"], "DRIVER STEERING")
    self.assertEqual(v_ovr["speed_label"], "DRIVER BRAKING")

  def test_draw_intent_view_preserves_takeover_over_nav(self):
    hud = HudRenderer.__new__(HudRenderer)
    hud._nav_view = ("RIGHT", "50 ft", "Turn right", "NAV")
    hud._intent_title = "TAKE CONTROL"
    hud._intent_source = "EPAS FAULT"
    hud._intent_detail = "Steering fault detected; steer now"
    hud._intent_kind = "takeover"
    hud._intent_steer_label = "EPAS FAULT"
    hud._intent_steer_kind = "takeover"
    hud._intent_speed_label = "CRUISING"
    hud._intent_speed_kind = "cruise"
    hud._intent_takeover = True
    hud._intent_target = 15.0
    hud._intent_target_label = "TURN MAX"
    hud._intent_accel = -0.3
    hud._intent_lead = 40.0
    hud._font_bold = hud._font_semi_bold = hud._font_medium = object()

    drawn_texts = []
    borders = []
    fake_rl = types.SimpleNamespace(
      Color=lambda r, g, b, a: types.SimpleNamespace(r=r, g=g, b=b, a=a),
      Rectangle=lambda x, y, w, h: types.SimpleNamespace(x=x, y=y, width=w, height=h),
      Vector2=lambda x, y: (x, y),
      draw_rectangle_rounded=lambda *a, **kw: None,
      draw_rectangle_rounded_lines_ex=lambda r, rad, seg, th, col: borders.append((th, col)),
      draw_text_ex=lambda font, txt, pos, size, sp, col: drawn_texts.append(txt),
    )
    fake_ui = types.SimpleNamespace(is_metric=False)
    fake_measure = lambda font, text, size: types.SimpleNamespace(x=len(text) * size * 0.5)
    rect = types.SimpleNamespace(x=0, y=0, width=1080, height=720)
    with patch.object(hud_renderer, "rl", fake_rl), \
         patch.object(hud_renderer, "ui_state", fake_ui), \
         patch.object(hud_renderer, "measure_text_cached", fake_measure), \
         patch.object(HudRenderer, "_fit_text", staticmethod(lambda f, t, s, w: s)):
      hud._draw_intent_view(rect)

    self.assertIn("TAKE CONTROL", drawn_texts)
    self.assertNotIn("TURN REQUESTED", drawn_texts)
    self.assertIn("STEER: EPAS FAULT", drawn_texts)
    self.assertIn("SPEED: CRUISING", drawn_texts)
    self.assertTrue(any(th >= 6 for th, _ in borders))

  def test_refresh_rates_tightened_with_safety_ages_preserved(self):
    src = open(hud_renderer.__file__).read()
    self.assertIn(">= 0.05", src)
    self.assertIn("self._nav_checked < .1", src)
    self.assertIn("'received_mono', .6", src)
    self.assertIn("'producer_mono', .15", src)

  def physical_turn(self, phase, **kw):
    from openpilot.selfdrive.controls.lib.city_turn_policy import driver_feedback
    N = types.SimpleNamespace
    d = dict(city_turns_enabled=True, manual_turn_direction=2, manual_turn_phase=phase,
             manual_turn_blocked=phase in ('CANCELLED', 'COMPLETE'), signal_owner='driver',
             source='none', tap_signal_active=False, synthetic_indicator_request='none',
             received_mono=10., frame_id=17, model_evaluated=True,
             final_desire='turnRight' if phase in ('CANDIDATE', 'TURN') else 'none')
    model = N(frameId=kw.pop('frame', 18), action=N(shouldStop=False))
    cs = N(leftBlinker=False, rightBlinker=True, brakePressed=kw.get('brake',False),
           gasPressed=kw.get('gas',False), steeringPressed=kw.get('steering',False))
    cc = N(longActive=False, latActive=kw.get('lat_active', True))
    city = driver_feedback(cs, cc, model, d, {}, 10.05, city_enabled=True, valid=True)
    self.assertIsNotNone(city)
    return self.turn_state(right_blinker=True, decision=d, city_status=city, long_active=False, **kw)

  def test_approach_cue_is_not_turning(self):
    v = self.physical_turn('CANDIDATE')
    self.assertEqual((v['title'],v['steer_label'],v['speed_label']),
                     ('CHECKING RIGHT','CHECKING RIGHT','DRIVER'))
    self.assertEqual(self.physical_turn('TURN')['title'],'TURNING RIGHT')
    self.assertEqual(self.physical_turn('TURN',lat_active=False)['steer_label'],'OFF')
    self.assertEqual(self.physical_turn('COMPLETE')['title'],'TURN FINISHED')

  def test_cancel_wins_when_longitudinal_is_off(self):
    for extra in ({},dict(brake=True),dict(steering=True),dict(gas=True)):
      v = self.physical_turn('CANCELLED', **extra)
      self.assertTrue(v['takeover_active'])
      self.assertEqual(v['title'],'TURN CANCELLED')
    self.assertEqual(self.physical_turn('CANCELLED',steer_fault=True)['steer_label'],'EPAS FAULT')
    self.assertEqual(self.physical_turn('CANCELLED',alert_status='critical')['title'],'TAKE CONTROL')

  def test_stale_data_wins_over_cached_status(self):
    for phase in ('CANDIDATE','TURN','CANCELLED'):
      v = self.physical_turn(phase,frame=20)
      self.assertTrue(v['takeover_active'])
      self.assertEqual(v['title'],'CITY TURN: UNAVAILABLE')

  def test_speed_off_does_not_claim_automatic_braking(self):
    v = self.physical_turn('CANDIDATE',should_stop=True)
    self.assertEqual(v['speed_label'],'DRIVER')
    self.assertEqual(v['title'],'STOP REQUESTED')
    self.assertEqual(self.turn_state(long_active=False)['title'],'MANUAL SPEED')


if __name__ == "__main__":
  unittest.main()
