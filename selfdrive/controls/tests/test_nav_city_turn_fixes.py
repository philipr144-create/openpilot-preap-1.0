"""Regression tests for the 4 Nav-on-OP city-turn fixes (drives 0000064d/64e)."""
import hashlib
import json
import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as N

from opendbc.car.tesla.preap.tap_lane_change import (
  NavigationSignalController,
  PhysicalStalk,
  Snapshot,
  TapController,
  crc8,
)
from openpilot.selfdrive.controls.lib.city_turn_plan import CityTurnPlan
from openpilot.selfdrive.controls.lib.navigation_turn_commit import NavigationTurnCommit
from openpilot.selfdrive.controls.lib.unified_city_turn import UnifiedCityTurnIntent
from openpilot.selfdrive.modeld.navigation_city_turn import NavigationCityTurn


def _raw(cru=0, direction=0, counter=0):
  b = bytearray(8)
  b[0] = cru
  b[2] = direction
  b[6] = (counter & 15) << 4
  b[7] = crc8(b[:7])
  return bytes(b)


def _curve(fid, sign=-1, k=0.065, raw=0.014):
  ts = [0.0, 0.2, 0.5, 0.8, 1.0, 1.5, 2.0, 2.5, 3.0]
  d = [3.5 * t for t in ts]
  return N(
    frameId=fid,
    position=N(t=ts, x=[math.sin(k * s) / k for s in d], y=[sign * (1 - math.cos(k * s)) / k for s in d]),
    orientation=N(z=[sign * k * s for s in d]),
    action=N(desiredCurvature=sign * raw),
    laneLineProbs=[0.8] * 4,
  )


def _state(now, dist, route_id='rt', mid='5', modifier='left'):
  return dict(
    version=4, enabled=True, route_active=True, route_state='active',
    route_id=route_id, maneuver_id=mid, received_mono=now, expires_mono=now + 2.0,
    maneuver=dict(type='turn', modifier=modifier, distance_m=dist),
    position_quality=dict(projection_valid=True, path_ambiguous=False,
                          heading_error_deg=1.0, match_error_m=1.0,
                          gps_accuracy_m=8.0, gps_age_s=0.1),
  )


def _ack(now, nav, route_id='rt', mid='5', direction=1):
  tok = hashlib.sha256('|'.join((nav.controller, route_id, mid)).encode()).hexdigest()[:32]
  return dict(time=now, request_key=tok, route_id=route_id, maneuver_id=mid,
              controller=nav.controller, direction=direction, active=True,
              sent_recent=True, physical_override=False)


class TestNavCityTurnFixes(unittest.TestCase):
  def test_0x45_cruise_and_indicator_coexist_and_keep_safety_gates(self):
    with tempfile.TemporaryDirectory() as tmp:
      rp, sp = Path(tmp) / 'req', Path(tmp) / 'stat'
      ctrl = NavigationSignalController(rp, sp)
      stalk = PhysicalStalk()
      cs = N(canValid=True, vEgo=5.0, leftBlinker=False, rightBlinker=False, gearShifter='drive')
      ns = 10_000_000_000
      stalk.feed([(ns, [(0x45, _raw(0, 0, 1), 0)])])
      ns += 20_000_000
      stalk.feed([(ns, [(0x45, _raw(0, 0, 2), 0)])])
      now = ns * 1e-9

      def write_req(mid, direction=1):
        tok = hashlib.sha256(f'c|r|{mid}'.encode()).hexdigest()[:32]
        Snapshot(rp).write({'version': 2, 'active': True, 'signal_owner': 'navigation',
                            'cadence_mode': 'factory', 'controller': 'c', 'route_id': 'r',
                            'maneuver_id': mid, 'request_key': tok, 'direction': direction,
                            'stationary_wait_allowed': False}, now)

      write_req('1', 1)
      sends = ctrl.update(stalk, cs, lateral_active=True, overriding=False, existing=[], now=now)
      self.assertEqual([m[1][2] & 3 for m in sends], [1])

      # StockCCSpoofer cruise-only 0x45 merges in place without stopping the blinker.
      ns += 20_000_000
      stalk.feed([(ns, [(0x45, _raw(0, 0, 3), 0)])])
      now = ns * 1e-9
      write_req('1', 1)
      can_sends = [(0x45, _raw(cru=1, direction=0, counter=6), 0)]
      extra = ctrl.update(stalk, cs, lateral_active=True, overriding=False, existing=can_sends, now=now)
      self.assertEqual(extra, [])
      self.assertEqual(len(can_sends), 1)
      m_raw = can_sends[0][1]
      self.assertEqual(m_raw[0] & 63, 1)
      self.assertEqual(m_raw[2] & 3, 1)
      self.assertEqual((m_raw[6] >> 4) & 15, 6)
      self.assertEqual(crc8(m_raw[:7]), m_raw[7])
      self.assertEqual(ctrl.direction, 1)
      self.assertFalse(ctrl.cleanup)
      status = json.loads(sp.read_text())
      self.assertTrue(status['active'] and status['sent'] and status['sent_recent'])

      # RX echo of merged frame is ignored.
      ns += 20_000_000
      stalk.feed([(ns, [(0x45, m_raw, 0)])])
      self.assertEqual(stalk.direction, 0)

      # Conflicting indicator sender still stops immediately.
      ctrl.update(stalk, cs, lateral_active=True, overriding=False,
                  existing=[(0x45, _raw(cru=1, direction=2, counter=7), 0)], now=ns * 1e-9)
      self.assertEqual(ctrl.direction, 0)

      # Driver takeover still cancels in 1 tick even alongside cruise-only 0x45.
      ns += 20_000_000
      stalk.feed([(ns, [(0x45, _raw(0, 0, 4), 0)])])
      now = ns * 1e-9
      ctrl.cleanup.clear()
      write_req('2', 1)
      ctrl.update(stalk, cs, lateral_active=True, overriding=False, existing=[], now=now)
      self.assertEqual(ctrl.direction, 1)
      ns += 20_000_000
      stalk.feed([(ns, [(0x45, _raw(0, 0, 5), 0)])])
      now = ns * 1e-9
      ctrl.update(stalk, cs, lateral_active=True, overriding=True,
                  existing=[(0x45, _raw(cru=1, direction=0, counter=8), 0)], now=now)
      self.assertEqual(ctrl.direction, 0)
      self.assertIn(('r', '2'), ctrl.cancelled_maneuvers)

      # TapController also merges cruise-only 0x45 cleanly.
      tstalk = PhysicalStalk()
      tstalk.feed([(ns - 20_000_000, [(0x45, _raw(0, 0, 1), 0)])])
      tstalk.feed([(ns, [(0x45, _raw(0, 0, 2), 0)])])
      tstalk.events.clear()
      trp, tap_ack = Path(tmp) / 'treq', Path(tmp) / 'tack'
      tap = TapController(trp, tap_ack, session='ts')
      tap.phase, tap.direction, tap.started, tap.model, tap.request_id = 'active', 2, now, 'm1', 1
      Snapshot(tap_ack).write({'controller': 'ts', 'model': 'm1', 'id': 1, 'status': 'starting'}, now)
      tap.params = N(get_bool=lambda k: True)
      cs_tap = N(canValid=True, vEgo=15.0, leftBlinker=False, rightBlinker=False, gearShifter='drive')
      t_sends = [(0x45, _raw(cru=1, direction=0, counter=9), 0)]
      t_extra = tap.update(tstalk, cs_tap, enabled=True, lateral_active=True, overriding=False, existing=t_sends, now=now)
      self.assertEqual(t_extra, [])
      self.assertEqual(t_sends[0][1][0] & 63, 1)
      self.assertEqual(t_sends[0][1][2] & 3, 2)
      self.assertEqual(crc8(t_sends[0][1][:7]), t_sends[0][1][7])
      self.assertEqual(tap.phase, 'active')

  def test_outside_approach_does_not_poison_and_hysteresis_holds(self):
    nav = NavigationCityTurn()
    cs = N(vEgo=11.0, canValid=True, gearShifter='drive', steeringPressed=False,
           steeringDisengage=False, leftBlindspot=False, rightBlindspot=False,
           leftBlinker=True, rightBlinker=False, gasPressed=False, brakePressed=False,
           brake=0.0, steeringAngleDeg=0.0)
    cc = N(latActive=True, longActive=True, enabled=True)
    o1 = nav.step(_state(100.0, 79.5), 79.5, cs, cc, now=100.0, enabled=True,
                  model=_curve(1), model_valid=True, signal_status=_ack(100.0, nav), actual_curvature=0.0)
    self.assertEqual(o1['indicator'], 1)
    o2 = nav.step(_state(100.05, 81.5), 81.5, cs, cc, now=100.05, enabled=True,
                  model=_curve(2), model_valid=True, signal_status=_ack(100.05, nav), actual_curvature=0.0)
    self.assertEqual(o2['indicator'], 1)
    self.assertNotIn(('rt', '5'), nav.completed)
    o3 = nav.step(_state(100.10, 95.0), 95.0, cs, cc, now=100.10, enabled=True,
                  model=_curve(3), model_valid=True, signal_status=_ack(100.10, nav), actual_curvature=0.0)
    self.assertEqual(o3['reason'], 'OUTSIDE_APPROACH_OR_UNACCEPTED_ZERO')
    self.assertNotIn(('rt', '5'), nav.completed)
    o4 = nav.step(_state(100.15, 78.0), 78.0, cs, cc, now=100.15, enabled=True,
                  model=_curve(4), model_valid=True, signal_status=_ack(100.15, nav), actual_curvature=0.0)
    self.assertEqual(o4['indicator'], 1)

  def test_monotone_guidance_window_and_unified_nav_executor_through_flash_gaps(self):
    nav = NavigationCityTurn()
    self.assertIsInstance(nav.intent, UnifiedCityTurnIntent)
    plan = CityTurnPlan()
    wrapper = NavigationTurnCommit()
    wrapper.city_enabled = True
    wrapper.enabled = True
    wrapper._refresh = lambda now: None

    def forbid_legacy(*args, **kwargs):
      raise AssertionError('legacy ManualTurnCommit called for nav turn')

    wrapper.manual.update = forbid_legacy
    cs = N(vEgo=11.0, canValid=True, gearShifter='drive', steeringPressed=False,
           steeringDisengage=False, leftBlindspot=False, rightBlindspot=False,
           leftBlinker=True, rightBlinker=False, gasPressed=False, brakePressed=False,
           brake=0.0, steeringAngleDeg=0.0, steerFaultTemporary=False, steerFaultPermanent=False)
    cc = N(latActive=True, longActive=True, enabled=True)
    ever_active = False
    dark_active = False
    for i in range(40):
      t = 200.0 + i * 0.05
      cs.vEgo = max(2.2, 11.0 - i * 0.35)  # 25 mph -> 5 mph
      cs.leftBlinker = (i % 24) < 14
      m = _curve(10 + i, raw=0.001)
      o = nav.step(_state(t, 30.0), 30.0, cs, cc, now=t, enabled=True,
                   model=m, model_valid=True, signal_status=_ack(t, nav), actual_curvature=0.0)
      self.assertGreaterEqual(nav._guidance_window_max, 40.0)
      self.assertNotEqual(o['reason'], 'ANNOUNCE_BEFORE_GUIDANCE')
      p = plan.update(intent=nav.intent, model=m, cs=cs, now=t, enabled=True, inputs_valid=True,
                      controller=nav.controller + o['request']['key'], direction=1,
                      owner='navigation', request=o['request'])
      dec = dict(received_mono=t, frame_id=m.frameId, model_evaluated=True, signal_owner='navigation',
                 source='navigation_city_turn', city_turns_enabled=True, route_id='rt',
                 maneuver_id='5', tap_signal_active=False, final_desire=o['desire'],
                 manual_turn_direction=0, manual_turn_phase=nav.intent.phase,
                 navigation_turn=o, city_turn_plan=p)
      wrapper.decision = dec
      wrapper.update(-0.001, cs, True, now=t, model=m, healthy=True)
      if wrapper.active and wrapper.state.startswith('NAV UNIFIED'):
        ever_active = True
        if not cs.leftBlinker:
          dark_active = True
    self.assertTrue(ever_active)
    self.assertTrue(dark_active)

    cs.steeringPressed = True
    self.assertEqual(wrapper.update(-0.001, cs, True, now=202.0, model=m, healthy=True), -0.001)
    self.assertFalse(wrapper.active)
    self.assertIn('CANCELLED', wrapper.state)


if __name__ == '__main__':
  unittest.main(verbosity=2)
