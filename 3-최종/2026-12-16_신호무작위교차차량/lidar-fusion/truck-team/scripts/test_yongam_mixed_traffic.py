"""교차로 혼합 교통 계산 검사(CARLA 없이)."""
import math
import unittest

from yongam_mixed_traffic import (sample_mix, Track, conflicts, resolve, follow_speed, path_hits, cutin_route,
                                  ROUTE_SPECS, time_to_cover, side_profile, turn_start_y)


def straight(x0, y0, x1, y1, step=.5):
    n = int(math.hypot(x1 - x0, y1 - y0) / step)
    yaw = math.degrees(math.atan2(y1 - y0, x1 - x0))
    return [dict(x=x0 + (x1 - x0) * k / n, y=y0 + (y1 - y0) * k / n, z=0., yaw=yaw) for k in range(n + 1)]


class MixTest(unittest.TestCase):
    def test_counts_speeds_routes(self):
        types = set()
        for seed in range(200):
            m = sample_mix(seed)
            types.add(m['moto_type'])
            self.assertTrue(3 <= len(m['oncoming']) <= 4)
            self.assertTrue(3 <= len(m['ew']) <= 4)
            for it in m['oncoming'] + m['ew']:
                self.assertIn(it['route'], ROUTE_SPECS)
                self.assertTrue(30 / 3.6 - 1e-9 <= it['v'] <= 40 / 3.6 + 1e-9)
            self.assertTrue(all(it['route'].startswith('N_') for it in m['oncoming']))
            self.assertTrue(all(it['route'][0] in 'EW' for it in m['ew']))
        self.assertEqual(types, {'cutin', 'truck_yield'})      # 예전 트럭 앞 추월은 기본 비율 0
        self.assertEqual(sample_mix(7), sample_mix(7))

    def test_crossing_conflict_resolved_by_delay(self):
        a = Track('A1', straight(-60, 0, 60, 0), 4.8, 2., 10.)
        b = Track('B1', straight(0, -60, 0, 60), 4.8, 2., 10.)
        a.set_entry(3.); b.set_entry(3.)
        self.assertTrue(conflicts([a, b]))
        tracks, dropped, bad = resolve([a, b], {'B1'}, {'B1': (0., 1e9)})
        self.assertEqual(bad, []); self.assertEqual(dropped, [])
        self.assertGreater(b.junction_times()[0], a.junction_times()[0])

    def test_window_drop(self):
        a = Track('A1', straight(-60, 0, 60, 0), 4.8, 2., 10.)
        b = Track('B1', straight(0, -60, 0, 60), 4.8, 2., 10.)
        a.set_entry(3.); b.set_entry(3.)
        tracks, dropped, bad = resolve([a, b], {'B1'}, {'B1': (0., 3.5)})
        self.assertEqual([d[0] for d in dropped], ['B1'])
        self.assertEqual([t.name for t in tracks], ['A1'])

    def test_follow_speed_stops_before_obstacle(self):
        v, s, dt = 10., 0., 1 / 30
        for _ in range(600):
            gap = 30. - s
            v = follow_speed(v, 10., [(gap, 0.)], dt)
            s += v * dt
        self.assertLess(s, 30. - 2.)
        self.assertLess(v, .2)

    def test_path_hits_direction_filter(self):
        tr = Track('M', straight(0, 0, 0, -60), 2.2, .8, 20.)
        ahead_same = dict(name='X', x=0., y=-20., yaw=math.radians(-90), ex=2.4, ey=1., vx=0., vy=-5.)
        oncoming = dict(name='Y', x=-.3, y=-20., yaw=math.radians(90), ex=2.4, ey=1.3, vx=0., vy=8.)
        crossing = dict(name='Z', x=0., y=-20., yaw=0., ex=2.4, ey=1., vx=8., vy=0.)
        self.assertEqual([h[2] for h in path_hits(tr, 2.2, 0., [ahead_same], 40.)], ['X'])
        self.assertEqual(path_hits(tr, 2.2, 0., [oncoming], 40.), [])
        self.assertEqual([h[2] for h in path_hits(tr, 2.2, 0., [oncoming], 40., opposite=True)], ['Y'])
        self.assertEqual(path_hits(tr, 2.2, 0., [crossing], 40.), [])
        self.assertEqual([h[2] for h in path_hits(tr, 2.2, 0., [dict(crossing, is_A=True)], 40.)], ['Z'])

    def test_cutin_route_shape(self):
        r = cutin_route()
        xs = {round(p['y']): p['x'] for p in r}
        self.assertAlmostEqual(xs[60], 1.65, places=2)      # 우리 차로에서 출발
        self.assertAlmostEqual(xs[0], 0.0, places=2)        # 우리 차 옆·교차로에서는 지나가는 가로 위치(x_pass=0)
        self.assertAlmostEqual(xs[-40], 1.65, places=2)     # 맞은편 도로의 북쪽 진행 차로로 복귀
        self.assertTrue(all(b['y'] < a['y'] for a, b in zip(r, r[1:])))


class ACTest(unittest.TestCase):
    def test_random_ranges(self):
        for seed in range(200):
            m = sample_mix(seed)
            self.assertTrue(0.5 <= m['cutin']['gap_m'] <= 1.0)
            self.assertTrue(-1.0 <= m['yield']['line_offset_s'] <= 0.0)
            self.assertTrue(-0.3 <= m['cutin']['arrive_after_s'] <= 0.5)
            self.assertTrue(0.3 <= m['yield']['beside_gap_m'] <= 0.8)

    def test_time_to_cover(self):
        self.assertAlmostEqual(time_to_cover(0., 0.), 0.)
        self.assertAlmostEqual(time_to_cover(4., 0., a=2., vmax=7.), 2.)          # 0.5·2·t² = 4
        self.assertAlmostEqual(time_to_cover(14., 7., a=2., vmax=7.), 2.)         # 이미 최고 속도
        self.assertGreater(time_to_cover(30., 0.), time_to_cover(30., 5.))

    def test_side_profile(self):
        f = side_profile(10., 20., 2., 40., 55.)
        self.assertEqual(f(0.), 0.); self.assertAlmostEqual(f(15.), 1.)
        self.assertAlmostEqual(f(30.), 2.); self.assertAlmostEqual(f(60.), 0.)

    def test_turn_start(self):
        r = straight(1.65, 20., 1.65, 5.) + [dict(x=1.65 - k, y=5. - k, z=0., yaw=-135.) for k in range(1, 5)]
        y, x = turn_start_y(r)
        self.assertAlmostEqual(y, 4.)

    def test_path_hits_lateral_profile(self):
        tr = Track('M', straight(0, 0, 0, -60), 2.2, .8, 20.)
        truck = dict(name='T', x=0., y=-30., yaw=math.radians(-90), ex=5.3, ey=1.3, vx=0., vy=0.)
        self.assertEqual([h[2] for h in path_hits(tr, 2.2, 0., [truck], 40.)], ['T'])
        f = side_profile(5., 15., 2.3, 100., 120.)                   # 트럭 옆으로 2.3 m 빠짐
        self.assertEqual(path_hits(tr, 2.2, f, [truck], 40.), [])


class BalancedEWTest(unittest.TestCase):
    def test_one_each(self):
        from yongam_mixed_traffic import sample_mix
        for seed in range(30):
            m = sample_mix(seed, dict(oncoming=(1, 1), ew=(2, 2), ew_balanced=True))
            self.assertEqual(len(m['oncoming']), 1)
            self.assertEqual(sorted(e['name'][0] for e in m['ew']), ['E', 'W'])


if __name__ == '__main__':
    unittest.main()
