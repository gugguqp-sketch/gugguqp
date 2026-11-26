"""가려진 구역 확인 시험. CARLA 없이 실행."""
import math
import unittest

from yongam_occlusion import visibility_ranges, visible, check_stretch, OcclusionEntryGate
from yongam_flow_guard import conflict_window


def box_points(x0, x1, y0, y1, step=.2):
    """트럭 옆면처럼 직사각형 테두리에 반사점을 찍는다."""
    pts = []
    x = x0
    while x <= x1:
        pts += [(x, y0, 1.), (x, y1, 1.)]
        x += step
    y = y0
    while y <= y1:
        pts += [(x0, y, 1.), (x1, y, 1.)]
        y += step
    return pts


def left_turn_route():
    """정지선 남쪽에서 북쪽(-y)으로 오다가 서쪽(-x)으로 좌회전. 맞은편 차로(x -3.4~-0.6)를 가로지름."""
    pts = [dict(x=1.65, y=20 - .5*i, yaw=-90.) for i in range(30)]   # y 20 → 5.5
    cx, cy, r = -8.35, 5.0, 10.0
    for k in range(1, 31):
        a = math.radians(k * 3)                  # 0~90도
        pts.append(dict(x=cx + r*math.cos(a), y=cy - r*math.sin(a), yaw=-90. - k*3))
    return pts


WIN = dict(y_min=-4.0, y_max=9.0, t_in=1., t_out=3.)
SENSOR = (1.65, 12.0)


class StretchTest(unittest.TestCase):
    def test_empty_road_is_clear(self):
        st = check_stretch(SENSOR, [], WIN, need_m=25., max_range_m=45.)   # 가장 먼 점까지 약 41 m
        self.assertTrue(st['clear'])

    def test_truck_shadow_hides_lane_behind(self):
        truck = box_points(-2.9, -0.4, -16., -6.)          # 맞은편 차로 북쪽 트럭
        st = check_stretch(SENSOR, truck, WIN, need_m=30., max_range_m=45.)
        self.assertFalse(st['clear'])
        self.assertGreater(st['hidden_m'], 5.)

    def test_need_beyond_lidar_range_is_hidden(self):
        st = check_stretch(SENSOR, [], WIN, need_m=60., max_range_m=45.)
        self.assertFalse(st['clear'])
        st100 = check_stretch(SENSOR, [], WIN, need_m=60., max_range_m=100.)
        self.assertTrue(st100['clear'])

    def test_bins_take_nearest_return(self):
        bins, ranges = visibility_ranges((0, 0), [(10, 0, 1), (5, 0, 1)], 45.)
        self.assertAlmostEqual(min(ranges.values()), 5.)
        self.assertFalse(visible((0, 0), (8, 0), 45., bins, ranges))
        self.assertTrue(visible((0, 0), (3, 0), 45., bins, ranges))


class FakeInner:
    """기존 진입 판단 대역: 처음부터 '출발 가능'이라고 답한다."""
    def __init__(self, route):
        self.route, self.route_index, self.stop_front_y, self.turn_m_s = route, 20, 7.5, 8.   # 경로 20번째 점 = 자기 위치 근처

    def update(self, now, ego, tracks, free_speed, observation_valid=True):
        return dict(target_m_s=free_speed, allowed=True, reason='센서로 맞은편 통과 확인', approaching_ids=[])


EGO = dict(x=1.65, y=7.5 + 2.4 + .1, speed=0.)          # 앞 범퍼가 정지선 바로 앞


class GateTest(unittest.TestCase):
    def setUp(self):
        self.route = left_turn_route()
        self.win = conflict_window(self.route, 20, EGO, 3.)
        self.assertIsNotNone(self.win)

    def test_waits_while_truck_hides_lane(self):
        g = OcclusionEntryGate(FakeInner(self.route), dict(assumed_m_s=3.))      # 필요 거리가 LiDAR 안에 들도록
        g.set_scan(0., (1.65, 10.), box_points(-2.9, -0.4, -16., -6.))
        out = g.update(0., EGO, [], 7.)
        self.assertFalse(out['allowed'])
        self.assertEqual(out['target_m_s'], 0.)
        self.assertIn('가려진', out['reason'])

    def test_releases_after_hold_when_visible(self):
        g = OcclusionEntryGate(FakeInner(self.route), dict(assumed_m_s=3., hold_s=.3))
        g.set_scan(0., (1.65, 10.), [])
        self.assertFalse(g.update(0., EGO, [], 7.)['allowed'])
        self.assertFalse(g.update(.2, EGO, [], 7.)['allowed'])
        self.assertTrue(g.update(.35, EGO, [], 7.)['allowed'])
        self.assertTrue(g.update(.4, EGO, [], 7.)['allowed'])   # 한 번 출발하면 되돌리지 않음

    def test_object_in_stretch_blocks(self):
        g = OcclusionEntryGate(FakeInner(self.route), dict(assumed_m_s=3., hold_s=0.))
        g.set_scan(0., (1.65, 10.), [])
        moto = dict(id=7, hits=2, observed=True, lo=[-2.2, -20., .3], hi=[-1.4, -18., 1.5], vx=0., vy=0.)
        out = g.update(0., EGO, [moto], 7.)
        self.assertFalse(out['allowed'])
        self.assertIn('물체', out['reason'])

    def test_high_assumed_speed_with_short_lidar_never_releases(self):
        g = OcclusionEntryGate(FakeInner(self.route), dict(assumed_m_s=27.8, max_range_m=45., hold_s=0.))
        g.set_scan(0., (1.65, 10.), [])
        out = g.update(0., EGO, [], 7.)
        self.assertFalse(out['allowed'])
        self.assertIn('LiDAR', out['reason'])

    def test_capped_mode_checks_only_what_lidar_can_see(self):
        g = OcclusionEntryGate(FakeInner(self.route), dict(assumed_m_s=27.8, max_range_m=45., hold_s=0., cap_to_range=True))
        g.set_scan(0., (1.65, 10.), [])
        out = g.update(0., EGO, [], 7.)
        self.assertTrue(out['allowed'])
        self.assertIn('미확인', out['reason'])
        self.assertGreater(g.last['unchecked_beyond_m'], 0.)
        self.assertLess(g.last['need_m'], 45.)

    def test_capped_mode_still_waits_for_truck_shadow(self):
        g = OcclusionEntryGate(FakeInner(self.route), dict(assumed_m_s=27.8, max_range_m=45., hold_s=0., cap_to_range=True))
        g.set_scan(0., (1.65, 10.), box_points(-2.9, -0.4, -16., -6.))
        self.assertFalse(g.update(0., EGO, [], 7.)['allowed'])

    def test_known_slow_far_object_does_not_block(self):
        g = OcclusionEntryGate(FakeInner(self.route), dict(assumed_m_s=3., hold_s=0.))
        g.set_scan(0., (1.65, 10.), [])
        far = dict(id=8, hits=9, observed=True, velocity_confirmed=True, lo=[-2.6, -20., .3], hi=[-0.9, -16., 1.5], vx=0., vy=1.)
        self.assertTrue(g.update(0., EGO, [far], 7.)['allowed'])
        fast = dict(far, vy=12.)
        g2 = OcclusionEntryGate(FakeInner(self.route), dict(assumed_m_s=3., hold_s=0.))
        g2.set_scan(0., (1.65, 10.), [])
        self.assertFalse(g2.update(0., EGO, [fast], 7.)['allowed'])


if __name__ == '__main__':
    unittest.main()
