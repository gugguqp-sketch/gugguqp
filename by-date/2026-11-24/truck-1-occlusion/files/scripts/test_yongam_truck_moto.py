"""트럭 뒤 오토바이 시나리오 도우미 시험. CARLA 없이 실행."""
import json
import tempfile
import unittest
from pathlib import Path

from yongam_truck_moto import (sample_params, offset_route, lane_shift_ok, moto_spawn_due, PathMover,
                               write_motorcycle_outputs, write_paths_svg)

LANE_X = -1.65


def southbound(y0=-90., y1=30., step=.5):
    pts, y = [], y0
    while y <= y1:
        pts.append(dict(x=LANE_X, y=y, yaw=90.))
        y += step
    return pts


class ParamTest(unittest.TestCase):
    def test_same_seed_same_params(self):
        self.assertEqual(sample_params(7), sample_params(7))
        self.assertNotEqual(sample_params(7), sample_params(8))

    def test_ranges(self):
        for s in range(300):
            p = sample_params(s)
            self.assertTrue(60 <= p['moto_kmh'] <= 100)
            self.assertTrue(0.3 <= p['headway_s'] <= 2.0)
            self.assertTrue(-0.8 <= p['lateral_m'] <= 0.8)
        ratio = sum(sample_params(s)['right_turn'] for s in range(2000)) / 2000
        self.assertTrue(.10 < ratio < .20)


class RouteTest(unittest.TestCase):
    def test_offset_stays_in_lane_and_fades(self):
        for s in range(200):
            p = sample_params(s)
            r = offset_route(southbound(), p, junction_y=-10.6)
            self.assertTrue(lane_shift_ok(r, LANE_X))
            inside = [q for q in r if q['y'] >= -10.6]
            self.assertTrue(all(abs(q['x'] - LANE_X) < 1e-9 for q in inside))   # 교차로 안은 원래 중심선

    def test_original_untouched(self):
        base = southbound()
        offset_route(base, sample_params(1), junction_y=-10.6)
        self.assertTrue(all(q['x'] == LANE_X for q in base))


class SpawnTest(unittest.TestCase):
    def test_spawn_timing(self):
        # 트럭 뒤끝이 교차 구간(y=-6)까지 20 m, 10 m/s → 2초. 간격 1초 → 오토바이는 3초 뒤 도착해야 함.
        # 오토바이 25 m/s: 75 m 이상 떨어져 있으면 지금 등장.
        self.assertTrue(moto_spawn_due(0., -26., 10., -6., -6. - 80., 25., 1.))
        self.assertFalse(moto_spawn_due(0., -26., 10., -6., -6. - 60., 25., 1.))


class MoverTest(unittest.TestCase):
    def test_constant_speed_and_heading(self):
        m = PathMover(southbound(-90., -60.))
        p0 = m.pose()
        for _ in range(30):
            p = m.advance(27.8 / 30)                    # 100 km/h, 1/30초 칸
        self.assertAlmostEqual(p['y'] - p0['y'], 27.8, places=3)
        self.assertAlmostEqual(p['yaw'], 90., places=6)
        m.advance(100.)
        self.assertTrue(m.done)


class OutputTest(unittest.TestCase):
    def test_files_written(self):
        with tempfile.TemporaryDirectory() as d:
            out = Path(d)
            rows = [dict(vehicle='M', frame=1, sim_s=.1, x=1, y=2, yaw=90, speed_m_s=20, throttle=1, brake=0, steer=0),
                    dict(vehicle='A', frame=1, sim_s=.1, x=0, y=0, yaw=-90, speed_m_s=0, throttle=0, brake=1, steer=0)]
            write_motorcycle_outputs(out, southbound()[:3], sample_params(3), rows)
            self.assertEqual(len((out / 'M-trajectory.csv').read_text().strip().splitlines()), 2)
            self.assertIn('params', json.loads((out / 'M-route-planned.json').read_text()))
            write_paths_svg(out / 'paths.svg', [dict(points=[(0, 0), (1, 5)], color='#2f6fd6', label='A')],
                            [dict(x=0, y=0, color='#c43c33', label='충돌')], title='t')
            self.assertIn('<svg', (out / 'paths.svg').read_text())


if __name__ == '__main__':
    unittest.main()
