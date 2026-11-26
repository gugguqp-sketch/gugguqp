"""양보 수락 판단 검사(CARLA 없이)."""
import unittest

from yongam_yield_accept import YieldAcceptGuard


class Inner:
    def __init__(self):
        self.stop_front_y = 17.3; self.route = None

    def update(self, now, ego, tracks, free_speed, observation_valid=True):
        return dict(allowed=False, target_m_s=0., reason='관측 중인 맞은편 차량에 초입 양보')


def tr(i, y_front, vy=0., x=-1.65, L=10.):
    return dict(id=i, observed=True, hits=30, lo=[x - 1.2, y_front - L, .3], hi=[x + 1.2, y_front, 3.], vx=0., vy=vy)


class YieldAcceptTest(unittest.TestCase):
    def setUp(self):
        self.g = YieldAcceptGuard(Inner(), north_stop_y=-17.05, hold_s=1.5, conflict_y=-3.)
        self.ego = dict(x=1.65, y=20., speed=0.)

    def test_accept_after_hold(self):
        t = [tr(1, -17.2)]
        self.assertFalse(self.g.update(0., self.ego, t, 7.)['allowed'])
        self.assertFalse(self.g.update(1.0, self.ego, t, 7.)['allowed'])
        out = self.g.update(1.6, self.ego, t, 7.)
        self.assertTrue(out['allowed']); self.assertIn('양보 수락', out['reason'])
        self.assertTrue(self.g.update(2.0, self.ego, t, 7.)['allowed'])          # 한 번 받으면 유지

    def test_moving_truck_not_accepted(self):
        for k in range(30):
            self.assertFalse(self.g.update(k * .1, self.ego, [tr(1, -17.2, vy=3.)], 7.)['allowed'])

    def test_other_car_in_junction_blocks(self):
        t = [tr(1, -17.2), tr(2, -8., vy=8., L=4.5)]
        for k in range(30):
            self.assertFalse(self.g.update(k * .1, self.ego, t, 7.)['allowed'])

    def test_car_behind_truck_ignored(self):
        t = [tr(1, -17.2), tr(2, -30., vy=5., L=4.5)]                         # 트럭 뒤(북쪽)에서 오는 차는 못 지나옴
        self.g.update(0., self.ego, t, 7.)
        self.assertTrue(self.g.update(1.6, self.ego, t, 7.)['allowed'])

    def test_off_without_stop_line(self):
        g = YieldAcceptGuard(Inner(), None)
        self.assertFalse(g.update(5., self.ego, [tr(1, -17.2)], 7.)['allowed'])


if __name__ == '__main__':
    unittest.main()
