#!/usr/bin/env python3
"""서버 연결/차량 생성 없이 정지 제어와 외곽 계산을 검증한다."""
import math
import csv
from pathlib import Path
from types import SimpleNamespace
import unittest

import carla
from stop_line_test import StopController, footprint, heading_error, read_reported_control, CFG, make_control, require_first_gear


class StopLineOfflineTests(unittest.TestCase):
    def test_final_brake_requires_near_goal_and_low_speed(self):
        for front, speed, expected in ((23.71, 0.19, 'BRAKE'), (23.69, 0.19, 'APPROACH'),
                                       (23.71, 0.21, 'APPROACH')):
            c = StopController(12.4)
            c.update(0, front, speed)
            self.assertEqual(c.phase, expected)

    def test_first_gear_is_preserved_for_drive_and_brake(self):
        for values in (dict(throttle=0.1), dict(brake=1.0, hand_brake=True)):
            control = make_control(values, True)
            self.assertEqual(control.gear, 1)
            self.assertTrue(control.manual_gear_shift)
            self.assertFalse(control.reverse)
        self.assertFalse(make_control(dict(throttle=0.1)).manual_gear_shift)

    def test_first_gear_confirmation_rejects_neutral_auto_reverse(self):
        good = dict(reported_gear=1, reported_manual_gear_shift=True, reported_reverse=False)
        require_first_gear(good)
        for key, value in (('reported_gear', 0), ('reported_manual_gear_shift', False), ('reported_reverse', True)):
            with self.assertRaisesRegex(RuntimeError, '1단 적용 미확인'):
                require_first_gear(dict(good, **{key: value}))

    def test_approach_speed_and_saturation(self):
        c = StopController(12.4)
        u, event, desired = c.update(0, 12.4, 0)
        self.assertEqual(u['throttle'], 0)
        self.assertEqual(u['brake'], 0)
        self.assertEqual(desired, 0)
        self.assertEqual(event, '')
        for i in range(1, 21):
            u, _, desired = c.update(i/10, 12.4+i/100, 0)
            self.assertLessEqual(u['throttle'], CFG['max_throttle'])
        self.assertAlmostEqual(u['throttle'], 0.12)
        self.assertEqual(desired, 1)

    def test_slows_before_goal(self):
        c = StopController(12.4)
        c.update(0, 12.4, 0)
        u, _, desired = c.update(2, 23.5, 1.0)
        self.assertAlmostEqual(desired, 0.4)
        self.assertEqual(u['throttle'], 0)
        self.assertGreater(u['brake'], 0)

    def test_hold_and_no_reacceleration(self):
        c = StopController(12.4)
        u, event, _ = c.update(0, 23.86, 0.2)
        self.assertEqual(event, 'final_brake_command')
        self.assertEqual(u['brake'], 1)
        c.update(0.1, 23.9, 0.05)
        c.update(1.09, 23.9, 0)
        self.assertNotEqual(c.phase, 'DONE')
        u, event, _ = c.update(1.11, 23.9, 0)
        self.assertEqual(event, 'stop_confirmed')
        self.assertEqual(c.phase, 'DONE')
        self.assertTrue(u['hand_brake'])

    def test_hold_resets_when_speed_rises(self):
        c = StopController(12.4)
        c.update(0, 23.9, 0)
        c.update(0.8, 23.95, 0.11)
        self.assertIsNone(c.low_since)
        c.update(0.9, 23.96, 0)
        c.update(1.1, 23.96, 0)
        self.assertNotEqual(c.phase, 'DONE')

    def test_overspeed(self):
        with self.assertRaisesRegex(RuntimeError, '속도 제한'):
            StopController(12.4).update(0, 15, 1.501)

    def test_line_violation(self):
        with self.assertRaisesRegex(RuntimeError, '정지선 침범'):
            StopController(12.4).update(0, 25.01, 0)

    def test_target_overshoot_even_before_line(self):
        with self.assertRaisesRegex(RuntimeError, '허용 범위 초과'):
            StopController(12.4).update(0, 24.51, 0)

    def test_short_motion_not_success(self):
        c = StopController(23.8)
        c.update(0, 23.9, 0)
        with self.assertRaisesRegex(RuntimeError, '최소 이동거리'):
            c.update(1.01, 23.9, 0)

    def test_stopped_far_from_goal_is_not_success(self):
        c = StopController(12.4)
        for t in range(3):
            c.update(t, 12.4, 0)
        self.assertEqual(c.phase, 'APPROACH')
        with self.assertRaisesRegex(RuntimeError, '출발 응답 지연'):
            c.update(3, 12.4, 0)

    def test_invalid_and_nonincreasing_time(self):
        for v in (float('nan'), float('inf')):
            with self.assertRaisesRegex(RuntimeError, '유효하지'):
                StopController(12.4).update(0, v, 0)
        c = StopController(12.4)
        c.update(1, 12.4, 0)
        with self.assertRaisesRegex(RuntimeError, '시간'):
            c.update(1, 12.4, 0)

    def test_backwards_motion_rejected(self):
        with self.assertRaisesRegex(RuntimeError, '뒤로 이동'):
            StopController(12.4).update(0, 12.2, 0)

    def test_bbox_offset(self):
        box = carla.BoundingBox(carla.Location(x=1), carla.Vector3D(2, 1, 0.5))
        transform = carla.Transform(carla.Location(x=10, y=4))
        ref = carla.Transform(carla.Location(x=25, y=4))
        result = footprint(box, transform, ref)
        self.assertAlmostEqual(result['front_s_m'], 13, places=4)
        self.assertAlmostEqual(result['rear_s_m'], 9, places=4)
        self.assertAlmostEqual(result['lateral_min_m'], -1, places=4)
        self.assertAlmostEqual(result['lateral_max_m'], 1, places=4)

    def test_rotated_bbox_changes_longitudinal_extent(self):
        box = carla.BoundingBox(carla.Location(x=1), carla.Vector3D(2, 1, 0.5))
        transform = carla.Transform(carla.Location(x=10, y=4), carla.Rotation(yaw=90))
        ref = carla.Transform(carla.Location(x=25, y=4))
        result = footprint(box, transform, ref)
        self.assertAlmostEqual(result['front_s_m'], 11, places=4)
        self.assertAlmostEqual(result['rear_s_m'], 9, places=4)
        self.assertAlmostEqual(result['lateral_min_m'], -1, places=4)
        self.assertAlmostEqual(result['lateral_max_m'], 3, places=4)

    def test_road_heading_projection_and_angle_wrap(self):
        box = carla.BoundingBox(carla.Location(), carla.Vector3D(2, 1, 0.5))
        transform = carla.Transform(carla.Location(y=10), carla.Rotation(yaw=90))
        ref = carla.Transform(carla.Location(y=25), carla.Rotation(yaw=90))
        result = footprint(box, transform, ref)
        self.assertAlmostEqual(result['front_s_m'], 12, places=4)
        self.assertAlmostEqual(heading_error(359, 1), 2)

    def test_throttle_rise_is_time_based(self):
        for dt in (0.01, 0.02, 0.05):
            c = StopController(12.4)
            previous = 0
            for i in range(int(1/dt)+1):
                u, _, _ = c.update(i*dt, 12.4, 0)
                self.assertLessEqual(u['throttle']-previous, CFG['throttle_rise_per_s']*dt+1e-10)
                previous = u['throttle']
            self.assertAlmostEqual(previous, 0.08)

    def test_rising_speed_brakes_below_cruise(self):
        c = StopController(12.4)
        c.update(0, 12.4, 0)
        c.update(2, 12.5, 0)
        u, _, desired = c.update(2.1, 12.54, 0.8)
        self.assertLess(0.8, desired)
        self.assertEqual(u['throttle'], 0)
        self.assertEqual(u['brake'], 1)
        self.assertEqual(c.control_reason, '속도 상승 예방 제동')

    def test_preventive_brake_hold_and_slow_restart(self):
        c = StopController(12.4)
        c.update(0, 12.4, 0)
        c.update(2, 12.5, 0)
        c.update(2.1, 12.54, 0.8)
        u, _, _ = c.update(2.18, 12.57, 0)
        self.assertEqual(u['brake'], 1)
        u, _, _ = c.update(2.31, 12.57, 0)
        self.assertLessEqual(u['throttle'], 0.08*0.13+1e-10)
        self.assertEqual(u['brake'], 0)

    def test_no_simultaneous_throttle_and_brake(self):
        c = StopController(12.4)
        for i in range(250):
            speed = max(0, 0.5+0.5*math.sin(i/8))
            u, _, _ = c.update(i*0.01, 12.4+i*0.002, speed)
            self.assertGreaterEqual(u['throttle'], 0)
            self.assertLessEqual(u['throttle'], 0.12)
            self.assertGreaterEqual(u['brake'], 0)
            self.assertLessEqual(u['brake'], 1)
            self.assertFalse(u['throttle'] > 0 and u['brake'] > 0)

    def test_small_fast_velocity_jitter_does_not_latch_brake(self):
        c = StopController(12.4)
        for i in range(500):
            speed = 0.03 if i % 2 else 0
            u, _, _ = c.update(i*0.004, 12.4, speed)
            self.assertNotEqual(c.control_reason, '속도 상승 예방 제동')

    def test_failure_trace_triggers_earlier_brake(self):
        path = Path(__file__).resolve().parents[1]/'results/stop-line-20260926-151531-2h947jdz/trial-01/vehicle.csv'
        with path.open() as f:
            rows = [r for r in csv.DictReader(f) if r['phase'] != 'SETTLE']
        c = StopController(float(rows[0]['front_s_m']))
        old_first = next(float(r['sim_time_s']) for r in rows if float(r['brake']) > 0)
        new_first = None
        for r in rows:
            if float(r['speed_m_s']) > 1.5:
                with self.assertRaisesRegex(RuntimeError, '속도 제한'):
                    c.update(float(r['sim_time_s']), float(r['front_s_m']), float(r['speed_m_s']))
                break
            u, _, _ = c.update(float(r['sim_time_s']), float(r['front_s_m']), float(r['speed_m_s']))
            if new_first is None and u['brake'] > 0:
                new_first = float(r['sim_time_s'])
        self.assertIsNotNone(new_first)
        self.assertLess(new_first, old_first)

    def test_reported_control_frame_mismatch_is_explicit(self):
        u = carla.VehicleControl(throttle=0.2, gear=1)
        vehicle = SimpleNamespace(get_control=lambda: u)
        frames = iter([SimpleNamespace(id=7, frame=12), SimpleNamespace(id=7, frame=13)])
        world = SimpleNamespace(get_snapshot=lambda: next(frames))
        r = read_reported_control(vehicle, world, 12, 7)
        self.assertFalse(r['control_frame_matches_state'])
        self.assertEqual(r['reported_gear'], 1)

    def test_reported_control_matching_frame(self):
        vehicle = SimpleNamespace(get_control=lambda: carla.VehicleControl())
        world = SimpleNamespace(get_snapshot=lambda: SimpleNamespace(id=7, frame=12))
        self.assertTrue(read_reported_control(vehicle, world, 12, 7)['control_frame_matches_state'])

    def test_reported_control_world_change_is_failure(self):
        vehicle = SimpleNamespace(get_control=lambda: carla.VehicleControl())
        frames = iter([SimpleNamespace(id=7, frame=12), SimpleNamespace(id=8, frame=13)])
        world = SimpleNamespace(get_snapshot=lambda: next(frames))
        with self.assertRaisesRegex(RuntimeError, '월드 변경'):
            read_reported_control(vehicle, world, 12, 7)


if __name__ == '__main__':
    unittest.main(verbosity=2)
