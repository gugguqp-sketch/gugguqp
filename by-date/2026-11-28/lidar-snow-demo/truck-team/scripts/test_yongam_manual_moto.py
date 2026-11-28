"""CARLA 없이: 수동 오토바이 조작·판정 규칙 검사."""
import time
import unittest

from yongam_manual_moto import (MotoDriver, Judge, RealTimePacer, ScriptInput, a_frame, plan_launch, dist_profile,
                                speed_profile, arrival_time)


class DriverTest(unittest.TestCase):
    def test_speed_cap(self):
        d = MotoDriver(vmax_m_s=80 / 3.6)
        self.assertGreater(d.update(dict(up=True), 10., .05)['throttle'], .5)
        self.assertEqual(d.update(dict(up=True), 80 / 3.6, .05)['throttle'], 0.)       # 80 km/h 에서는 가속 안 먹힘
        c = d.update(dict(up=True), 85 / 3.6, .05)
        self.assertEqual(c['throttle'], 0.); self.assertGreater(c['brake'], 0.)       # 넘으면 살짝 브레이크

    def test_brake_and_no_reverse(self):
        d = MotoDriver()
        self.assertGreater(d.update(dict(down=True), 10., .05)['brake'], .5)
        c = d.update(dict(down=True), 0., .05)
        self.assertEqual(c['brake'], 1.); self.assertEqual(c['throttle'], 0.)

    def test_steer_smooth_and_smaller_when_fast(self):
        d = MotoDriver()
        s1 = d.update(dict(right=True), 5., .05)['steer']
        self.assertTrue(0. < s1 < .2)                       # 한 번에 꺾지 않음
        for _ in range(40):
            d.update(dict(right=True), 5., .05)
        self.assertAlmostEqual(d.steer, d.steer_limit(5.))
        self.assertLess(d.steer_limit(80 / 3.6), d.steer_limit(20 / 3.6))
        for _ in range(40):
            d.update(dict(), 5., .05)
        self.assertEqual(d.steer, 0.)                        # 떼면 가운데로
        self.assertLess(MotoDriver().update(dict(left=True), 5., .05)['steer'], 0.)   # 왼쪽 = 음수


class FrameTest(unittest.TestCase):
    def test_left_is_west_for_northbound(self):
        lon, left = a_frame(0., 0., -90., -2., 0.)          # 북쪽 진행 차의 서쪽 2 m
        self.assertAlmostEqual(lon, 0.); self.assertAlmostEqual(left, 2.)
        lon, left = a_frame(0., 0., -90., 0., -3.)          # 북쪽 3 m 앞
        self.assertAlmostEqual(lon, 3.); self.assertAlmostEqual(left, 0.)


class JudgeCutinTest(unittest.TestCase):
    A = dict(x=1.65, y=10., yaw=-90., ey=1.)

    def run_pass(self, x, v, window=True):
        j = Judge('cutin', min_kmh=50., side_m=3.)
        for y in (14., 12., 10.5, 9.5, 8.):                   # 오토바이가 남쪽에서 북쪽으로 우리 차 옆을 지나감
            j.update_cutin(1., self.A, dict(x=x, y=y, ey=.4), v, window_open=window)
        return j

    def test_valid(self):
        j = self.run_pass(-.4, 60 / 3.6)
        self.assertEqual(j.outcome(), '유효'); self.assertEqual(j.decision['how'], '우리 차 왼쪽 옆')

    def test_slow(self):
        self.assertEqual(self.run_pass(-.4, 45 / 3.6).outcome(), '속도 미달')

    def test_right_side_or_far_or_window_is_not_established(self):
        self.assertEqual(self.run_pass(3.8, 60 / 3.6).outcome(), '불성립')     # 오른쪽
        self.assertEqual(self.run_pass(-3.5, 60 / 3.6).outcome(), '불성립')    # 왼쪽 3 m 넘게(왼쪽 면에서 4.15 m)
        self.assertEqual(self.run_pass(-.4, 60 / 3.6, window=False).outcome(), '불성립')

    def test_collision_counts(self):
        j = Judge('cutin')
        j.update_cutin(1., self.A, dict(x=.5, y=13., ey=.4), 15., window_open=True)
        j.update_cutin(1.1, self.A, dict(x=.5, y=12.5, ey=.4), 15., window_open=True, collided_with_A=True)
        self.assertEqual(j.outcome(), '유효'); self.assertEqual(j.decision['how'], '우리 차와 부딪힘')


class JudgeYieldTest(unittest.TestCase):
    def run_cross(self, x, v, window=True, yielding=True):
        j = Judge('truck_yield', north_line_y=-17.)
        for y in (-22., -19.5, -18.2, -16.):                   # 남쪽으로 진행(앞끝 = y + 1.1)
            j.update_yield(1., dict(x=x, y=y, yaw=90., ex=1.1), v, window, yielding, -1.65)
        return j

    def test_valid_and_slow(self):
        self.assertEqual(self.run_cross(.3, 60 / 3.6).outcome(), '유효')
        self.assertEqual(self.run_cross(.3, 40 / 3.6).outcome(), '속도 미달')

    def test_not_established(self):
        self.assertEqual(self.run_cross(.3, 60 / 3.6, window=False).outcome(), '불성립')
        self.assertEqual(self.run_cross(.3, 60 / 3.6, yielding=False).outcome(), '불성립')
        self.assertEqual(self.run_cross(-3.0, 60 / 3.6).outcome(), '불성립')          # 트럭 바깥쪽(서쪽)
        self.assertEqual(self.run_cross(.3, 60 / 3.6, window=False).misses[0]['why'][:6], '우리 차가 ')


class InputPacerTest(unittest.TestCase):
    def test_script(self):
        s = ScriptInput([(0, 1, 'up'), (.5, 2, 'left'), (3, 4, 'esc')])
        self.assertTrue(s.read(.7)['up'] and s.read(.7)['left'])
        self.assertFalse(s.read(1.5)['up'])
        s.read(3.5); self.assertTrue(s.quit)

    def test_pacer_real_time(self):
        p = RealTimePacer(.02)
        t0 = time.monotonic()
        for _ in range(10):
            p.wait()
        self.assertGreaterEqual(time.monotonic() - t0, .17)
        self.assertLessEqual(p.ratio(), 1.2)


class LaunchPlanTest(unittest.TestCase):
    def test_on_time_reaches_target_speed(self):
        p = plan_launch(39., 3.4, 0., 22.2)                    # 80 km/h, 3.4 초 뒤 39 m
        self.assertEqual(p['case'], '맞춤')
        self.assertAlmostEqual(p['t_arrive'], 3.4, places=2)
        self.assertAlmostEqual(p['v_arrive'], 22.2, places=2)
        self.assertTrue(2. <= p['a'] <= 7.)

    def test_late_uses_max_accel(self):
        p = plan_launch(60., 3.4, 0., 22.2)
        self.assertEqual(p['case'], '늦음'); self.assertEqual(p['a'], 7.)
        self.assertGreater(p['late_s'], .5)

    def test_early_waits_then_goes(self):
        p = plan_launch(35.6, 3.8, 0., 22.2)
        self.assertEqual(p['case'], '일찍(기다렸다 출발)')
        self.assertGreater(p['t_wait'], 0.)
        self.assertAlmostEqual(p['t_arrive'], 3.8, places=2)
        self.assertEqual(dist_profile(p['t_wait'], 0., 22.2, p['a'], p['t_wait']), 0.)     # 기다리는 동안은 안 움직임

    def test_rolling_start(self):
        p = plan_launch(30., 3., 5., 18.)                       # 이미 5 m/s 로 굴러가는 중
        self.assertAlmostEqual(arrival_time(30., 5., 18., p['a'], p['t_wait']), 3., places=2)

    def test_profile_consistency(self):
        for t in (0., .5, 1., 2., 5.):
            self.assertLessEqual(speed_profile(t, 0., 20., 5.), 20.)
        self.assertAlmostEqual(dist_profile(10., 0., 20., 5.), 20 * 10 - 20 ** 2 / (2 * 5))


if __name__ == '__main__':
    unittest.main()
