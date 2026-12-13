"""City-turn entry geometry regression; no processes, CAN or parameter writes."""
import json
import math
import unittest
from pathlib import Path
from types import SimpleNamespace as N
from openpilot.selfdrive.controls.lib import navigation_turn_commit as nav
DATA=json.loads((Path(__file__).parent/'fixtures/city_turn_entry_case.json').read_text())

def model(data):
    return N(frameId=data['frame'], position=N(**data['model']['position']), orientation=N(**data['model']['orientation']), action=N(**data['model']['action']))

def circular(k=0.03, sign=-1, rotation=0.0, shift=(0.0, 0.0)):
    distances = [i * 0.25 for i in range(33)]
    c, s = (math.cos(rotation), math.sin(rotation))
    xs = [math.sin(k * d) / k for d in distances]
    ys = [sign * (1 - math.cos(k * d)) / k for d in distances]
    return N(frameId=0, position=N(t=[d / 4 for d in distances], x=[shift[0] + c * x - s * y for x, y in zip(xs, ys)], y=[shift[1] + s * x + c * y for x, y in zip(xs, ys)]), orientation=N(z=[rotation + sign * k * d for d in distances]), action=N(desiredCurvature=0.0))

def decision(i, t, direction=1):
    return dict(manual_turn_direction=direction, manual_turn_phase='TURN', manual_turn_blocked=False, city_turns_enabled=True, source='driver_desire_helper', final_desire='turnLeft' if direction == 1 else 'turnRight', model_evaluated=True, signal_owner='driver', tap_signal_active=False, synthetic_indicator_request='none', received_mono=t, frame_id=i)

def vehicle(direction=1, speed=4.0, **kw):
    d = dict(vEgo=speed, canValid=True, leftBlinker=direction == 1, rightBlinker=direction == 2, steeringPressed=False, steeringDisengage=False, brakePressed=False, brake=0.0, gasPressed=False, leftBlindspot=False, rightBlindspot=False, gearShifter='drive')
    d.update(kw)
    return N(**d)

def run_helper(m, raw=0.0, cs=None, count=16):
    p = nav.ManualTurnCommit()
    cs = cs or vehicle()
    out = []
    for i in range(count):
        m.frameId = i
        t = 100.0 + i * 0.05
        m.action.desiredCurvature = raw
        out.append(p.update(raw, cs, True, decision(i, t, 1 if cs.leftBlinker else 2), m, True, 0.0, t))
    return (p, out)

class EntrySeedTests(unittest.TestCase):

    def test_recorded_early_turn_cap_is_below_the_immediate_model_request(self):
        row = min(DATA['samples'], key=lambda x: abs(x['mono'] - 34732.773458326))
        m = model(row)
        cap = nav.ManualTurnCommit.entry_seed_ceiling(m, -1)
        self.assertGreater(cap, 0.0)
        self.assertLess(cap, abs(m.action.desiredCurvature))
        p, out = run_helper(m, raw=m.action.desiredCurvature, cs=vehicle(speed=row['latest']['carState']['data']['vEgo']))
        self.assertAlmostEqual(out[-1], m.action.desiredCurvature)

    def test_near_straight_then_ninety_degree_bend_adds_no_seed(self):
        m = circular()
        ds = [i * 0.5 for i in range(33)]
        m.position.t = [d / 4 for d in ds]
        m.position.x = [min(d, 2.0) + math.sin(0.12 * max(0.0, d - 2.0)) / 0.12 for d in ds]
        m.position.y = [-(1 - math.cos(0.12 * max(0.0, d - 2.0))) / 0.12 for d in ds]
        m.orientation.z = [-0.12 * max(0.0, d - 2.0) for d in ds]
        self.assertEqual(nav.ManualTurnCommit.entry_seed_ceiling(m, -1), 0.0)
        p, out = run_helper(m)
        self.assertTrue(all((v == 0.0 for v in out)))
        self.assertIsNotNone(p.started)

    def test_visible_near_corner_still_gets_a_bounded_seed_with_zero_model_action(self):
        p, out = run_helper(circular(0.06))
        self.assertTrue(p.active)
        self.assertLess(out[-1], 0.0)
        self.assertGreaterEqual(out[-1], -nav.ManualTurnCommit.SEED_MAX_CURVATURE)

    def test_model_owned_turn_and_unwind_are_not_replaced(self):
        p, out = run_helper(circular(0.06), raw=-0.07)
        self.assertTrue(p.model_acquired)
        self.assertTrue(all((v == -0.07 for v in out)))
        m = circular(0.06)
        m.frameId = 17
        t = 100.85
        self.assertEqual(p.update(-0.001, vehicle(), True, decision(17, t), m, True, 0.0, t), -0.001)

    def test_left_and_right_are_mirrored(self):
        a = nav.ManualTurnCommit.entry_seed_ceiling(circular(sign=-1), -1)
        b = nav.ManualTurnCommit.entry_seed_ceiling(circular(sign=1), 1)
        self.assertAlmostEqual(a, b)
        _, left = run_helper(circular(sign=-1))
        _, right = run_helper(circular(sign=1), cs=vehicle(direction=2))
        self.assertEqual(left, [-x for x in right])

    def test_translation_and_heading_frame_do_not_change_the_bound(self):
        a = nav.ManualTurnCommit.entry_seed_ceiling(circular(), -1)
        for yaw in [-0.6, 0.3, 1.0]:
            self.assertAlmostEqual(a, nav.ManualTurnCommit.entry_seed_ceiling(circular(rotation=yaw, shift=(8.0, -4.0)), -1))

    def test_circle_curvature_is_not_exceeded(self):
        for k in [0.003, 0.008, 0.015, 0.03, 0.06, 0.12]:
            cap = nav.ManualTurnCommit.entry_seed_ceiling(circular(k), -1)
            self.assertGreater(cap, 0.0)
            self.assertLessEqual(cap, min(k, nav.ManualTurnCommit.SEED_MAX_CURVATURE) + 1e-08)

    def test_directional_disagreement_or_straight_heading_has_zero_added_authority(self):
        self.assertEqual(nav.ManualTurnCommit.entry_seed_ceiling(circular(sign=1), -1), 0.0)
        m = circular()
        m.orientation.z = [0.0] * 33
        self.assertEqual(nav.ManualTurnCommit.entry_seed_ceiling(m, -1), 0.0)

    def test_bad_or_missing_path_returns_no_seed(self):
        for kind in ['nan', 'time', 'length', 'missing', 'jump', 'empty', 'sign']:
            m = circular()
            sign = -1
            if kind == 'nan':
                m.position.x[4] = float('nan')
            elif kind == 'time':
                m.position.t[4] = m.position.t[3]
            elif kind == 'length':
                m.orientation.z.pop()
            elif kind == 'missing':
                del m.orientation
            elif kind == 'jump':
                m.position.x[1] = 100.0
            elif kind == 'empty':
                m.position.x = []
            else:
                sign = 0
            self.assertEqual(nav.ManualTurnCommit.entry_seed_ceiling(m, sign), 0.0)

    def test_repeated_model_frame_does_not_acquire_entry(self):
        m = circular(0.06)
        p = nav.ManualTurnCommit()
        for i in range(20):
            t = 100.0 + i * 0.05
            p.update(0.0, vehicle(), True, decision(0, t), m, True, 0.0, t)
        self.assertFalse(p.active)

    def test_fresh_near_path_loss_removes_old_seed(self):
        p, out = run_helper(circular(0.06))
        self.assertLess(out[-1], 0.0)
        m = circular(0.06)
        m.frameId = 17
        m.position.y[:9] = [0.0] * 9
        m.orientation.z[:9] = [0.0] * 9
        self.assertEqual(p.update(0.0, vehicle(), True, decision(17, 100.85), m, True, 0.0, 100.85), 0.0)

    def test_standstill_adds_no_steering_and_rollout_still_works(self):
        m = circular(0.06)
        p, at_stop = run_helper(m, cs=vehicle(speed=0.0))
        self.assertTrue(all((v == 0.0 for v in at_stop)))
        self.assertTrue(p.stop_intent_armed)
        values = []
        for i in range(17, 25):
            m.frameId = i
            t = 100.0 + i * 0.05
            values.append(p.update(0.0, vehicle(speed=1.0), True, decision(i, t), m, True, 0.0, t))
        self.assertLess(min(values), 0.0)

    def test_driver_and_vehicle_priority_revoke_entry(self):
        for change in [dict(steeringPressed=True), dict(steeringDisengage=True), dict(canValid=False), dict(leftBlindspot=True), dict(gearShifter='park')]:
            p, _ = run_helper(circular(0.06))
            m = circular(0.06)
            m.frameId = 17
            self.assertEqual(p.update(0.0, vehicle(**change), True, decision(17, 100.85), m, True, 0.0, 100.85), 0.0)

    def test_health_lateral_and_freshness_gates_are_unchanged(self):
        for kind in ['healthy', 'lat', 'stale', 'frame', 'master', 'tap', 'source']:
            p, _ = run_helper(circular(0.06))
            m = circular(0.06)
            m.frameId = 17
            d = decision(17, 100.85)
            healthy = lat = True
            if kind == 'healthy':
                healthy = False
            elif kind == 'lat':
                lat = False
            elif kind == 'stale':
                d['received_mono'] = 99.0
            elif kind == 'frame':
                d['frame_id'] = 5
            elif kind == 'master':
                d['city_turns_enabled'] = False
            elif kind == 'tap':
                d['tap_signal_active'] = True
            else:
                d['source'] = 'unexpected'
            self.assertEqual(p.update(0.0, vehicle(), lat, d, m, healthy, 0.0, 100.85), 0.0)

    def test_city_turns_master_off_preserves_the_raw_request(self):
        m = circular(0.06)
        wrapper = nav.NavigationTurnCommit()
        wrapper.city_enabled = False
        wrapper.enabled = False
        wrapper._refresh = lambda _: None
        wrapper.decision = decision(0, 100.0)
        self.assertEqual(wrapper.update(-0.002, vehicle(), True, 100.0, model=m, healthy=True, actual_curvature=0.0), -0.002)

    def test_existing_city_master_is_sufficient_without_a_new_or_coordination_toggle(self):
        wrapper = nav.NavigationTurnCommit()
        wrapper.city_enabled = True
        wrapper.enabled = False
        wrapper._refresh = lambda _: None
        m = circular(0.06)
        for i in range(16):
            m.frameId = i
            t = 100.0 + i * 0.05
            wrapper.decision = decision(i, t)
            value = wrapper.update(0.0, vehicle(), True, t, model=m, healthy=True, actual_curvature=0.0)
        self.assertTrue(wrapper.active)
        self.assertLess(value, 0.0)
if __name__ == '__main__':
    unittest.main(verbosity=2)
