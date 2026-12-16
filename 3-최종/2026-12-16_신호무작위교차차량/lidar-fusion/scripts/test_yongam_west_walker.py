# -*- coding: utf-8 -*-
"""서쪽 도로 정차 밴 앞 사각지대 보행자(yongam_west_walker) 계산 검사. CARLA 없이 실행.

실행: python3 -m unittest test_yongam_west_walker
"""
import math
import unittest

import yongam_west_walker as ww

SPRINTER = (5.91, 1.98)          # vehicle.mercedes.sprinter 길이·폭(대략). 실행 때는 실제 차체 값으로 다시 계산해 기록


def ego_route(ds=.25):
    """시연 경로 A 근사: 남쪽 도로 x=1.65(y 19.6 → 10.3) → 반지름 11.95 m 좌회전 → 서쪽 도로 안쪽 차로 y=-1.65.
    (x, y, 방향 도) 목록. CARLA 좌표(북쪽 = y 감소)."""
    pts = []
    y = 19.6
    while y > 10.3:
        pts.append((1.65, y, -90.))
        y -= ds
    r = 11.95
    n = int(r * math.pi / 2 / ds)
    for k in range(n + 1):
        a = k / n * math.pi / 2
        pts.append((-10.3 + r * math.cos(a), 10.3 - r * math.sin(a), -90. - math.degrees(a)))
    x = -10.3
    while x > -45.:
        x -= ds
        pts.append((x, -1.65, 180.))
    return pts


def sensors(ahead=1.4, dy=0.):
    """LiDAR 평면 위치(경로 점에서 진행 방향으로 ahead m). dy: 서쪽 도로 구간 차로 안 좌우 치우침."""
    out = []
    for x, y, yaw in ego_route():
        if y < 0.:
            y += dy
        out.append((x + ahead * math.cos(math.radians(yaw)), y + ahead * math.sin(math.radians(yaw))))
    return out


def first_seen_dx(length=SPRINTER[0], width=SPRINTER[1], hood=ww.HOOD_M, r=ww.WALKER_R, ahead=ww.WALKER_AHEAD_M,
                  walker_y=ww.WALKER_Y, sensor_ahead=1.4, dy=0.):
    box = ww.van_box(ww.VAN_CENTER_X, length, width, hood=hood)
    spot = ww.walker_spot(ww.VAN_CENTER_X, length, ahead, walker_y)
    seen = ww.first_visible(sensors(sensor_ahead, dy), spot, box, r)
    return None if seen is None else seen['dx_to_walker_m']


class BlindSpotTest(unittest.TestCase):
    def test_spot_is_on_road_edge_just_in_front_of_van(self):
        x, y = ww.walker_spot(ww.VAN_CENTER_X, SPRINTER[0])
        self.assertAlmostEqual(x, ww.VAN_CENTER_X - SPRINTER[0] / 2. - ww.WALKER_AHEAD_M, places=9)   # 밴 앞(서쪽)
        self.assertGreater(y - ww.WALKER_R, ww.CURB_Y)              # 보도 턱 안쪽(차도 가장자리)
        self.assertLess(y, ww.LANE_Y - SPRINTER[1] / 2.)            # 밴 북쪽 면보다 보도 쪽
        self.assertLess(ww.DONE_X, x)                               # 완료 판정은 보행자를 지난 뒤

    def test_hidden_until_ego_is_close(self):
        for sensor_ahead in (0., 1.4):                              # 뒤 차축 기준 / 차 중심(LiDAR) 기준
            dx = first_seen_dx(sensor_ahead=sensor_ahead)
            self.assertIsNotNone(dx, sensor_ahead)                  # 지나가기 전에는 결국 보임
            self.assertGreater(dx, 2., sensor_ahead)
            self.assertLess(dx, 7., sensor_ahead)                   # 그 전(교차로·좌회전·서쪽 도로 앞부분)에는 가려짐

    def test_hidden_over_54_variations(self):
        """밴 길이·보닛·차로 안 치우침·보행자 크기를 바꿔도 8 m 넘게 먼저 보이는 경우가 없음."""
        worst, count = 0., 0
        for length in (5.6, 5.91, 6.2):
            for hood in (.8, 1., 1.3):
                for dy in (-.4, 0., .4):
                    for r in (.3, .4):
                        dx = first_seen_dx(length=length, hood=hood, dy=dy, r=r)
                        count += 1
                        self.assertIsNotNone(dx, (length, hood, dy, r))
                        self.assertLess(dx, 8., (length, hood, dy, r))
                        worst = max(worst, dx)
        self.assertEqual(count, 54)
        self.assertGreater(worst, 3.)

    def test_parked_demo_layout_would_be_seen_early(self):
        """정차 차량 뒤 보행자 시연 배치(밴 앞 1.25 m, y -5.8)를 그대로 쓰면 멀리서부터 보임 → 이번 자리로 옮긴 이유."""
        dx = first_seen_dx(ahead=1.25, walker_y=-5.8)
        self.assertIsNotNone(dx)
        self.assertGreater(dx, 20.)


class WestWalkerEvalTest(unittest.TestCase):
    def test_sequence_input_entry_brake_return_restart(self):
        x0, y0 = ww.walker_spot(ww.VAN_CENTER_X, SPRINTER[0])
        e = ww.WestWalkerEval((x0, y0))
        #        now  위치            입력  관측   위험   제동  우리속도 우리x   간격
        e.update(0., (x0, y0),        0.,  False, False, 0.,  3.5, -15.,  18.)
        e.update(1., (x0, y0 + .2),   1.5, False, False, 0.,  3.5, -20.,  13.)
        e.update(1.5, (x0, y0 + 1.6), 1.5, True,  True,  .8,  2.,  -24.,   8.)   # 1.5 m 넘게 차도로 → 진입, 관측·위험·제동
        e.update(2., (x0, y0 + 1.2),  1.5, True,  True,  1.,  0.,  -25.,   7.)
        e.update(2.5, (x0, y0 + .1),  1.5, True,  False, 1.,  0.,  -25.,   7.5)  # 0.55 m 안으로 돌아옴 → 복귀
        e.update(3., (x0, y0),        0.,  True,  False, 0.,  .3,  -25.1,  7.5)  # 아직 느림(재출발 아님)
        e.update(3.5, (x0, y0),       0.,  True,  False, 0.,  .7,  -25.4,  7.6)  # 0.5 m/s 넘고 제동 없음 → 재출발
        s = e.summary()
        self.assertEqual(s['first_input_s'], 1.)
        self.assertEqual(s['entered_road_s'], 1.5)
        self.assertEqual(s['returned_s'], 2.5)
        self.assertEqual((s['risk_s'], s['brake_s'], s['resume_s']), (1.5, 1.5, 3.5))
        self.assertEqual(s['restart_after_return_s'], 1.)
        self.assertFalse(s['seen_before_input'])
        self.assertTrue(s['blind_spot_held'])
        self.assertEqual((s['first_seen_s'], s['first_seen_ego_x']), (1.5, -24.))
        self.assertAlmostEqual(s['first_seen_dx_m'], -24. - x0, places=2)
        self.assertAlmostEqual(s['max_into_road_m'], 1.6, places=6)
        self.assertEqual(s['minimum_gap_m'], 7.)

    def test_seen_close_while_still_is_normal(self):
        e = ww.WestWalkerEval((-33.7, -6.1))
        e.update(0., (-33.7, -6.1), 0., True, True, .8, 2., -26., 6.)   # 움직이기 전, 7.7 m 앞에서 밴 옆으로 보임
        s = e.summary()
        self.assertTrue(s['seen_before_input'])
        self.assertEqual(s['seen_still_frames'], 1)
        self.assertEqual(s['seen_early_frames'], 0)
        self.assertTrue(s['blind_spot_held'])
        self.assertIsNone(s['risk_s'])                                  # 보행자 조작 전 위험·제동은 반응으로 세지 않음
        self.assertIsNone(s['brake_s'])

    def test_seen_far_while_still_means_blind_spot_failed(self):
        e = ww.WestWalkerEval((-33.7, -6.1))
        e.update(0., (-33.7, -6.1), 0., True, False, 0., 3.5, -5., 30.)   # 우리 차가 교차로 근처일 때 이미 보임
        e.update(1., (-33.7, -6.1), 0., True, False, 0., 3.5, -26., 6.)
        s = e.summary()
        self.assertEqual(s['seen_early_frames'], 1)
        self.assertFalse(s['blind_spot_held'])
        self.assertAlmostEqual(s['first_seen_dx_m'], 28.7, places=2)

    def test_no_brake_no_resume(self):
        e = ww.WestWalkerEval((-33.7, -6.1))
        e.update(1., (-33.7, -4.4), 1.5, True, False, 0., 3.5, -24., 8.)
        e.update(2., (-33.7, -6.), 1.5, True, False, 0., 3.5, -28., 6.)
        s = e.summary()
        self.assertIsNotNone(s['returned_s'])
        self.assertIsNone(s['resume_s'])
        self.assertIsNone(s['restart_after_return_s'])


if __name__ == '__main__':
    unittest.main()
