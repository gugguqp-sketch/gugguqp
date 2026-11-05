"""서버 없이 조향 부호·경계·간단한 운동 모델을 검사한다. 실제 물리 검증 아님."""
import json
import math
from pathlib import Path
import unittest

from path_tracking_geometry import Pursuit, clearances, shape, curve_scale
from prepare_single_vehicle_path import body_polygon
from single_vehicle_path_test import StopController, CFG

ROOT = Path(__file__).resolve().parents[1]
PLAN = json.loads((ROOT/'results/path-tracking-20260927-211017-osv4ve0_/path.json').read_text())


class PathTests(unittest.TestCase):
    def test_plan_matches(self):
        for p in PLAN['points']:
            self.assertAlmostEqual(shape(p['s_m'])[0], p['n_m'])

    def test_straight_and_correction_sign(self):
        for n, sign in ((2, 0), (2.1, -1), (1.9, 1)):
            p = Pursuit(2.8, -1.4, 70)
            p.update(10, n, 0, 0)
            steer, _ = p.update(10, n, 0, .1)
            if sign:
                self.assertGreater(steer*sign, 0)
            else:
                self.assertAlmostEqual(steer, 0)

    def test_whole_polygon_intersection(self):
        c = clearances([(40, -4), (60, -4), (60, 0), (40, 0)])
        self.assertLess(c['core_clearance_m'], 0)
        c = clearances([(10, 1), (15, 1), (15, 3), (10, 3)])
        self.assertIsNone(c['core_clearance_m'])
        self.assertEqual(c['road_clearance_m'], 1)

    def test_nonfinite_and_time(self):
        with self.assertRaises(ValueError):
            clearances([(0, 0), (1, float('nan')), (0, 2)])
        p = Pursuit(2.8, -1.4, 70)
        p.update(10, 2, 0, 1)
        with self.assertRaises(ValueError):
            p.update(10, 2, 0, 1)

    def test_end_stop_controller(self):
        c = StopController(12.4)
        c.update(0, 12.4, 0)
        u, _, _ = c.update(100, 88.75, .15)
        self.assertEqual(u['brake'], 1)
        c.update(100.1, 88.76, .05)
        _, event, _ = c.update(101.2, 88.76, 0)
        self.assertEqual(event, 'stop_confirmed')
        self.assertEqual(CFG['target_front_s_m'], 89)

    def test_overspeed(self):
        with self.assertRaises(RuntimeError):
            StopController(12.4).update(0, 12.4, 1.51)

    def test_curve(self):
        self.assertAlmostEqual(curve_scale([(0, 1), (10, .5)], 5/3.6), .75)

    def test_kinematic_tracking(self):
        # 뒤 차축 기준 자전거 모델. 미끄럼/조향 지연/노면/변속기 물리는 포함하지 않는다.
        for wheelbase, rear_x in ((2.8, -1.4), (2.9, -1.5)):
            p = Pursuit(wheelbase, rear_x, 70)
            rear_s, rear_n, yaw = 10+rear_x, 2.0, 0.0
            dt, speed = .02, .8
            max_error, min_core = 0, float('inf')
            for i in range(6000):
                s, n = rear_s-rear_x*math.cos(yaw), rear_n-rear_x*math.sin(yaw)
                steer, _ = p.update(s, n, yaw, i*dt)
                max_error = max(max_error, abs(n-shape(s)[0]))
                c = clearances(body_polygon(s, n, yaw, PLAN['bounding_box']))
                self.assertGreaterEqual(c['road_clearance_m'], .3)
                if c['core_clearance_m'] is not None:
                    min_core = min(min_core, c['core_clearance_m'])
                    self.assertGreaterEqual(c['core_clearance_m'], .3)
                if s >= 86.5:
                    break
                rear_s += speed*math.cos(yaw)*dt
                rear_n += speed*math.sin(yaw)*dt
                yaw += speed/wheelbase*math.tan(steer*math.radians(70))*dt
            else:
                self.fail('간단한 운동 모델의 끝점 미도달')
            self.assertLess(max_error, .25)
            print(f'간단한 모델: 축간거리 {wheelbase}m, 최대 위치오차 {max_error:.4f}m, 핵심 여유 {min_core:.4f}m')


if __name__ == '__main__':
    unittest.main()
