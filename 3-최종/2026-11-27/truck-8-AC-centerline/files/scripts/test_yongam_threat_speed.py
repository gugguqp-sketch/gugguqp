"""CARLA 없이: 트럭 시험 설정 turn_threat_min_speed_m_s(느리게 흔들리는 고정물·잡음 후보 무시) 검사.
기본값(0.5 m/s, v29 와 같음)은 그대로 급정거, 2.5 m/s 로 올리면 2~8 km/h 후보는 무시, 빠른 오토바이는 그대로 급정거."""
import unittest

from yongam_flow_guard import FlowTurnGuard
from test_yongam_flow_guard import left_turn_route, left_rear_m, nearest


class ThreatSpeedTest(unittest.TestCase):
    def setUp(self):
        self.route = left_turn_route()
        self.i0 = nearest(self.route, 1.65, 13.0)
        self.ego = dict(x=1.65, y=13.0, speed=4.0, yaw=-90.0)

    def run_case(self, vy, thr=None):
        cfg = dict(turn_speeds_m_s=[3.0, 2.0, 1.2, 0.7])
        if thr is not None:
            cfg['turn_threat_min_speed_m_s'] = thr
        g = FlowTurnGuard(cfg)
        return g.update(0.0, self.ego, [left_rear_m(self.ego, 5.2, vy)], self.route, self.i0, 4.0)

    def test_default_unchanged(self):
        self.assertTrue(self.run_case(-1.5)['stop'])                  # 5.4 km/h 후보 5.2 m: 기본은 급정거(v29 동작)

    def test_slow_clutter_ignored(self):
        self.assertFalse(self.run_case(-1.5, 2.5)['stop'])            # 2.5 m/s 미만은 위험 후보 아님

    def test_fast_moto_still_stops(self):
        r = self.run_case(-18.0, 2.5)                                 # 65 km/h 오토바이는 그대로 급정거
        self.assertTrue(r['stop'] and r['emergency'], r)


if __name__ == '__main__':
    unittest.main()
