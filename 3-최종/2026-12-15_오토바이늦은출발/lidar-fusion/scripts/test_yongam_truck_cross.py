# -*- coding: utf-8 -*-
"""맞은편 트럭 뒤 오토바이 장면(yongam_truck_cross) 계산 검사. CARLA 없이 실행.

실행: PYTHONPATH=../truck-team/scripts python3 -m unittest test_yongam_truck_cross
"""
import math
import os
import sys
import unittest

# 실행 스크립트처럼 프로젝트의 모듈을 우선하고 팀 폴더는 누락된 모듈에만 쓴다.
team_scripts = os.path.realpath(os.path.join(os.path.dirname(__file__), '..', 'truck-team', 'scripts'))
if team_scripts not in sys.path:
    sys.path.append(team_scripts)

from yongam_manual_moto import arrival_time
from yongam_truck_cross import (PARAM_RANGES, TruckBikeScene, TruckTurn, center_line_s, convex_gap, ego_time_to_center,
                                route_arc, route_position, sample_params, sidewalk_depth, step_inputs, time_to_cover,
                                truck_step)
import yongam_west_walker as ww

STOP_Y = -17.05          # 지도 road 3 lane 1 s=6.45(북쪽 정지선)
TRUCK_LEN, TRUCK_HALF_W = 10.6, 1.25
MOTO_LEN, MOTO_HALF_W = 2.2, .4
DT = 1 / 30


def scene(seed=7, **kw):
    return TruckBikeScene(seed, STOP_Y, TRUCK_LEN, TRUCK_HALF_W, MOTO_LEN, MOTO_HALF_W, **kw)


def drive(sc, d0, v0=0., a=1.2, vmax=2.6, arm_at=0., walker=None, T=20., actual=None, predict=None):
    """우리 차를 움직여 본다. actual(now, v, x) → 이번 칸 실제 속도(없으면 예측 모델 그대로 a 로 vmax 까지).
    predict(remaining, v, x) → 오토바이에 주는 예상 시간(없으면 a·vmax 모델).
    반환: (오토바이 앞끝 정지선 통과 시각, 우리 차 중앙선 도달 시각)."""
    x, v = 0., v0
    t_line = t_center = None
    for k in range(int(T / DT)):
        now = k * DT
        remaining = d0 - x
        if now >= arm_at and sc.armed_s is None and sc.release_s is None and not sc.requests:
            sc.request(now, remaining <= 0.)
        t_ego = (None if remaining <= 0. else time_to_cover(remaining, v, a, vmax) if predict is None
                 else predict(remaining, v, x))
        ahead = None
        if walker is not None:
            ahead = walker - sc.front_y()
            ahead = ahead if ahead >= 0. else None
        sc.update(now, DT, t_ego, walker_ahead_m=ahead)
        if t_line is None and sc.front_y() >= STOP_Y:
            t_line = now
        if t_center is None and remaining <= 0.:
            t_center = now
        v = min(vmax, v + a * DT) if actual is None else actual(now, v, x)
        x += v * DT
    return t_line, t_center


class TruckCrossTest(unittest.TestCase):
    def test_params_fixed_by_seed_and_in_range(self):
        self.assertEqual(sample_params(11), sample_params(11))
        self.assertNotEqual(sample_params(11), sample_params(12))
        for seed in range(50):
            p = sample_params(seed)
            for name, (lo, hi) in PARAM_RANGES:
                self.assertTrue(lo <= p[name] <= hi, (seed, name, p[name]))

    def test_path_stays_on_road_and_passes_truck_with_gap(self):
        for seed in range(40):
            sc = scene(seed)
            truck_east = sc.lane_x + TRUCK_HALF_W
            s = 0.
            while s <= sc.path_len:
                x, yc, yaw = sc.center_at(s)
                self.assertGreaterEqual(x - MOTO_HALF_W, -3.3 - 1e-9)      # 남북 도로 차로 폭 안(서쪽 끝)
                self.assertLessEqual(x + MOTO_HALF_W, 3.3 + 1e-9)          # 동쪽 끝(중앙선 넘어 반대 차로까지만)
                self.assertTrue(60. < yaw < 120., (seed, s, yaw))           # 계속 남쪽으로
                if yc + MOTO_LEN / 2 > sc.truck_tail_y and yc - MOTO_LEN / 2 < sc.truck_front_y:
                    gap = (x - MOTO_HALF_W) - truck_east                     # 트럭과 길이 방향으로 겹치는 동안 옆 간격
                    self.assertGreaterEqual(gap, sc.p['beside_gap_m'] - 1e-6, (seed, s))
                s += .25
            self.assertAlmostEqual(sc.center_at(0.)[0], sc.lane_x)          # 출발은 트럭 뒤 같은 차로
            self.assertAlmostEqual(sc.center_at(sc.path_len)[0], sc.lane_x)  # 교차로 지나 제 차로

    def test_hidden_start_far_behind_truck(self):
        sc = scene(3)
        self.assertAlmostEqual(sc.front_y(0.), STOP_Y - 45.)
        self.assertLess(sc.front_y(0.), sc.truck_tail_y - 10.)

    def test_meets_planned_offset_when_ego_moves_as_predicted(self):
        checked = 0
        for seed in range(30):
            for d0, v0 in ((20., 0.), (12., 2.6), (30., 1.)):
                sc = scene(seed)
                t_line, t_center = drive(sc, d0, v0)
                if sc.plan is None or sc.plan['case'] == '늦음':
                    continue                                    # 너무 늦어 취소 또는 늦음(아래 시험에서 따로 봄)
                self.assertIn(sc.plan['case'], ('맞춤', '일찍(기다렸다 출발)'))
                self.assertAlmostEqual(t_line - t_center, sc.p['line_offset_s'], delta=.1, msg=(seed, d0, v0))
                self.assertEqual(sc.hidden_waits, 0, (seed, d0, v0))   # 예측대로면 가려진 동안 늦출 일 없음
                checked += 1
        self.assertGreater(checked, 50)

    def test_slightly_late_press_launches_at_once(self):
        sc = scene(5)
        t_min = arrival_time(45., 0., sc.vt, sc.a_max)          # 최대 가속으로도 걸리는 시간
        t_ego = t_min - .25 - sc.p['line_offset_s']               # 0.25 초 늦을 만큼 가까운 우리 차
        t_line, t_center = drive(sc, d0=2.6 * t_ego, v0=2.6)
        self.assertEqual(sc.plan['case'], '늦음')
        self.assertAlmostEqual(sc.release_s, 0., delta=DT)
        self.assertAlmostEqual(t_line - t_center, sc.p['line_offset_s'] + .25, delta=.1)

    def test_very_late_press_still_launches_at_once(self):
        sc = scene(5)
        t_line, t_center = drive(sc, d0=2., v0=2.6)              # 우리 차가 중앙선 1초 전: 3초 넘게 늦어도 바로 출발
        self.assertAlmostEqual(sc.release_s, 0., delta=DT)
        self.assertEqual(sc.plan['case'], '늦음')
        self.assertEqual(sc.plan['a'], sc.a_max)
        self.assertFalse(sc.plan['after_center_line'])
        self.assertGreater(t_line, t_center + 2.)

    def test_crawl_with_known_cap_meets_timing(self):
        # 횡단보도 저속 접근: 처음 6 m 는 1.05 m/s 상한, 그 뒤 2.6 m/s 까지 가속. 예측도 이 상한을 앎(시연 반복문과 같음)
        cap_end, d0 = 6., 14.
        crawl = lambda now, v, x: min(1.05, v + 1.2 * DT) if x < cap_end else min(2.6, v + 1.2 * DT)
        pred = lambda rem, v, x: ego_time_to_center(rem, v, 1.2, 2.6, 1.05 if x < cap_end else None, cap_end - x)
        errors, waited = [], 0
        for seed in range(25):
            sc = scene(seed)
            t_line, t_center = drive(sc, d0=d0, v0=0., actual=crawl, predict=pred, T=30.)
            errors.append(t_line - t_center - sc.p['line_offset_s'])
            waited += sc.release_s > 0.5
        self.assertLess(max(abs(e) for e in errors), .12, errors)
        self.assertGreater(waited, 0)                              # 상한을 알면 출발을 늦추는 판이 생김

    def test_bike_adapts_hidden_when_ego_slower_than_predicted(self):
        # 예측은 바로 가속한다고 보지만 실제는 처음 5초 1 m/s(상한 정보 없이 예측이 틀림). 가려진 동안은 맞춰 늦추고,
        # 보이기 시작한 뒤에도 우리 차가 기어가면 그만큼 일찍 도착(한계: 이 설정에서 최대 약 0.8초 이름)
        slow = lambda now, v, x: 1. if now < 5. else min(2.6, v + 1.2 * DT)
        errors = []
        for seed in range(20):
            sc = scene(seed)
            t_line, t_center = drive(sc, d0=14., v0=0., actual=slow, T=30.)
            self.assertIsNotNone(sc.release_s, seed)
            self.assertGreater(sc.hidden_waits, 0, seed)
            errors.append(t_line - t_center - sc.p['line_offset_s'])
        errors.sort()
        self.assertLess(abs(errors[len(errors) // 2]), .1, errors)     # 대부분은 맞춤
        self.assertLess(max(abs(e) for e in errors), .8, errors)

    def test_bike_keeps_going_when_ego_suddenly_faster(self):
        # 오토바이 출발 0.3초 뒤 우리 차가 예측보다 훨씬 빨라져도(6 m/s) 멈추지 않고 최대 가속으로 계속 감(늦게 도착)
        sc = scene(2)
        fast = lambda now, v, x: 6. if sc.release_s is not None and now > sc.release_s + .3 else min(2.6, v + 1.2 * DT)
        t_line, t_center = drive(sc, d0=13., v0=0., actual=fast, T=20.)
        self.assertIsNotNone(sc.reveal)
        self.assertIn(sc.reveal['last_case'], ('늦음', '중앙선 넘음'))
        self.assertIsNotNone(t_line)
        self.assertGreater(t_line, t_center)

    def test_bike_waiting_hidden_goes_when_ego_crosses(self):
        # 출발 뒤 우리 차가 서 있어 가려진 채 기다리다가, 우리 차가 중앙선을 넘으면 바로 최대 가속으로 나옴
        sc = scene(8)
        sc.request(0., False)
        k = 1
        while sc.release_s is None:
            sc.update(k * DT, DT, 5.4 - k * DT)
            k += 1
        for j in range(k, k + 150):
            sc.update(j * DT, DT, 4., ego_holding=True)
        self.assertLess(sc.v, .05)
        self.assertIsNone(sc.reveal)
        for j in range(k + 150, k + 450):
            sc.update(j * DT, DT, None, ego_holding=True)      # 넘은 뒤에는 서 있으려 해도 기다리지 않음
        self.assertIsNotNone(sc.reveal)
        self.assertEqual(sc.reveal['last_case'], '중앙선 넘음')
        self.assertGreater(sc.front_y(), STOP_Y)

    def test_early_press_waits(self):
        sc = scene(5)
        drive(sc, d0=60., v0=0.)
        self.assertGreater(sc.release_s, 5.)                                # 우리 차가 멀면 기다렸다 출발

    def test_waiting_bike_prerolls_to_hold_point_but_stays_hidden(self):
        for seed in range(15):
            sc = scene(seed)
            self.assertIsNone(sc.request(0., False))
            for k in range(1, int(20 / DT)):                       # 20초 동안 우리 차가 서 있음 → 계산하지 않고 다가가 섬
                self.assertIn(sc.update(k * DT, DT, 6., ego_holding=True), (None, 'wait_ego'))
                self.assertLess(sc.start_c + sc.s, sc.hold_c)
            self.assertAlmostEqual(sc.start_c + sc.s, sc.wait_c, delta=.3, msg=seed)
            self.assertGreater(sc.hold_c - sc.wait_c, 5.)                 # 대기 지점에서 출발해도 가려진 거리가 남음
            self.assertLess(sc.v, .05)
            self.assertIsNone(sc.release_s)
            self.assertIsNotNone(sc.preroll_s)
            # 우리 차가 다시 움직이면 대기 지점에서 출발 계획(남은 거리가 짧아 우리 차가 가까워도 제때 옴)
            k0 = k = k + 1
            while sc.release_s is None:                            # 우리 차는 중앙선 4초 전부터 다가옴
                sc.update(k * DT, DT, 4. - (k - k0) * DT)
                k += 1
                self.assertLess(k - k0, 100)
            self.assertNotIn('cancel_reason', sc.requests[-1])
            self.assertAlmostEqual(sc.plan['start_center_y'], sc.wait_c, delta=.3)

    def test_ego_holding_keeps_bike_waiting_then_launches(self):
        sc = scene(4)
        sc.request(0., False)
        for k in range(1, 90):                                     # 3초 동안 우리 차가 서 있으려 함
            sc.update(k * DT, DT, 5.4, ego_holding=True)
        self.assertIsNone(sc.release_s)
        self.assertGreater(sc.ego_waits, 0)
        k = 90
        while sc.release_s is None and k < 600:
            sc.update(k * DT, DT, 5.4 - (k - 90) * DT)
            k += 1
        self.assertIsNotNone(sc.release_s)

    def test_ego_holding_after_launch_stops_bike_hidden(self):
        sc = scene(6)
        sc.request(0., False)
        k = 1
        while sc.release_s is None:
            sc.update(k * DT, DT, 5.4 - k * DT)
            k += 1
        t_hold = k * DT
        for j in range(k, k + 300):                                # 출발 직후 우리 차가 10초 서 있음
            sc.update(j * DT, DT, 5.4 - t_hold, ego_holding=True)
            self.assertLess(sc.start_c + sc.s, sc.hold_c)
        self.assertLess(sc.v, .05)
        self.assertIsNone(sc.reveal)

    def test_requests_waiting_and_after_center_line(self):
        sc = scene(1)
        self.assertIsNone(sc.request(1.2, False))
        self.assertEqual(sc.request(1.3, False), '이미 출발 대기 중입니다')
        self.assertEqual(sc.update(1.4, DT, 30., ego_holding=True), 'wait_ego')          # 예약은 유지, 우리 차 정지 동안 대기
        self.assertIsNone(sc.update(1.4 + DT, DT, 30., ego_holding=True))              # 같은 대기는 한 번만 알림
        self.assertIsNone(sc.release_s)
        # 기다리는 중 우리 차가 중앙선을 넘으면(서 있으려 해도) 바로 출발
        self.assertEqual(sc.update(1.5, DT, None, ego_holding=True), 'launch')
        self.assertEqual(sc.plan['case'], '늦음')
        self.assertTrue(sc.plan['after_center_line'])
        self.assertEqual(sc.request(1.6, False), '오토바이가 이미 출발했습니다')
        # 중앙선을 넘은 뒤 누른 Space 도 받아서 바로 출발
        sc2 = scene(2)
        self.assertIsNone(sc2.request(2., True))
        self.assertTrue(sc2.requests[-1]['after_center_line'])
        self.assertEqual(sc2.update(2. + DT, DT, None), 'launch')
        self.assertEqual(sc2.plan['a'], sc2.a_max)

    def test_yields_to_walker_on_its_lane(self):
        sc = scene(9)
        walker_y = 12.6                                                     # 남쪽 횡단보도 위 보행자(오토바이 차로)
        drive(sc, d0=14., v0=2.6, walker=walker_y, T=25.)
        self.assertGreater(sc.walker_holds, 0)
        self.assertLessEqual(sc.front_y(), walker_y - 1.5)
        self.assertLess(sc.v, .05)

    def test_route_position_is_continuous(self):
        route = left_turn_route(); arc = route_arc(route)
        for s in (3.1, 3.3, 7.77, 20.2):
            i = next(k for k, a in enumerate(arc) if a > s) - 1
            u = (s - arc[i]) / (arc[i + 1] - arc[i])
            x = route[i]['x'] + u * (route[i + 1]['x'] - route[i]['x'])
            y = route[i]['y'] + u * (route[i + 1]['y'] - route[i]['y'])
            self.assertAlmostEqual(route_position(route, arc, x, y, i), s, delta=1e-6)

    def test_ego_time_with_cap(self):
        self.assertAlmostEqual(ego_time_to_center(10., 2.6, 1.2, 2.6), 10. / 2.6)
        self.assertAlmostEqual(ego_time_to_center(10., 1.05, 1.2, 2.6, 1.05, 4.), 4. / 1.05 + time_to_cover(6., 1.05, 1.2, 2.6))
        self.assertAlmostEqual(ego_time_to_center(3., 1.05, 1.2, 2.6, 1.05, 4.), 3. / 1.05)
        self.assertAlmostEqual(ego_time_to_center(10., 1.05, 1.2, 2.6, 1.05, 0.), time_to_cover(10., 1.05, 1.2, 2.6))

    def test_center_line_position_on_left_turn_route(self):
        # 북쪽으로 오다가 반지름 12 m 로 서쪽으로 도는 가상 경로, 차체 반폭 1.08 · 반길이 2.4
        pts = [dict(x=1.65, y=y, yaw=-90.) for y in [20. - .5 * k for k in range(19)]]
        cx, cy, r = 1.65 - 12., 10.6, 12.
        for i in range(1, 41):
            a = math.radians(i / 40 * 90)
            pts.append(dict(x=cx + r * math.cos(a), y=cy - r * math.sin(a), yaw=-90. - i / 40 * 90))

        def body(p):
            yaw = math.radians(p['yaw']); c, s = math.cos(yaw), math.sin(yaw)
            return [(p['x'] + dx * c - dy * s, p['y'] + dx * s + dy * c) for dx, dy in
                    ((-2.4, -1.08), (2.4, -1.08), (2.4, 1.08), (-2.4, 1.08))]
        arc = route_arc(pts)
        s = center_line_s(pts, arc, body)
        self.assertIsNotNone(s)
        i = next(k for k, a in enumerate(arc) if a >= s)                    # 보간 위치는 넘기 직전 점과 넘은 점 사이
        self.assertLessEqual(min(x for x, _ in body(pts[i])), 0.)
        self.assertGreater(min(x for x, _ in body(pts[i - 1])), 0.)
        self.assertGreater(s, arc[i - 1])



def left_turn_route():
    """실제 A 경로와 비슷한 가상 경로: 남쪽에서 북쪽으로(y 감소) 오다가 교차로(y 10.6)에서 반지름 12 m 로 서쪽."""
    pts = [dict(x=1.65, y=y, yaw=-90.) for y in [26. - .5 * k for k in range(31)]]
    cx, cy, r = 1.65 - 12., 10.6, 12.
    for i in range(1, 61):
        a = math.radians(i / 60 * 90)
        pts.append(dict(x=cx + r * math.cos(a), y=cy - r * math.sin(a), yaw=-90. - i / 60 * 90))
    x = cx
    while x > -30.:
        x -= .5
        pts.append(dict(x=x, y=cy - r, yaw=180.))
    return pts


def ego_body(p):
    yaw = math.radians(p['yaw']); c, s = math.cos(yaw), math.sin(yaw)
    return [(p['x'] + dx * c - dy * s, p['y'] + dx * s + dy * c) for dx, dy in
            ((-2.4, -1.08), (2.4, -1.08), (2.4, 1.08), (-2.4, 1.08))]


def walker_box(x, y):
    return [(x - .2, y - .2), (x + .2, y - .2), (x + .2, y + .2), (x - .2, y + .2)]


def pose_at(route, arc, s):
    i = max(0, min(len(arc) - 2, next((k for k, a in enumerate(arc) if a > s), len(arc) - 1) - 1))
    u = 0. if arc[i + 1] == arc[i] else max(0., min(1., (s - arc[i]) / (arc[i + 1] - arc[i])))
    p, q = route[i], route[i + 1]
    return dict(x=p['x'] + u * (q['x'] - p['x']), y=p['y'] + u * (q['y'] - p['y']), yaw=p['yaw'] + u * (q['yaw'] - p['yaw']))


def run_demo(seed, space_at, walker_fn=lambda t: (7.2, 12.55), free_speed=2.6, a=1.2, T=30., cap=None,
             hold=lambda t, sc: False):
    """시연 반복문을 흉내: 우리 차는 경로를 따라 a 로 free_speed 까지(예측 모델과 같게), 보행자는 walker_fn(t).
    cap=(속도, 경로 위치): 그 위치 전까지는 속도 상한(횡단보도 저속 접근)을 걸고 prev 로 알려 줌.
    hold(t, 장면) 이 참이면 그 칸 우리 차는 서 있음(목표 속도 0, 보행자 앞 정지 흉내)."""
    route = left_turn_route(); arc = route_arc(route); s_center = center_line_s(route, arc, ego_body)
    sc = scene(seed)
    s_ego, v = 0., 0.
    idx = 0
    p0 = route[0]
    prev = dict(ego=dict(x=p0['x'], y=p0['y'], speed=0.), ego_poly=ego_body(p0), walker_poly=walker_box(*walker_fn(0.)))
    log = dict(messages=[], t_line=None, t_center=None, launch=None)
    for k in range(1, int(T / DT)):
        now = k * DT
        space = any(abs(now - t) < DT / 2 for t in space_at)
        st = truck_step(sc, now, DT, space, prev, route, arc, s_center, idx, free_speed)
        log['messages'].extend((round(now, 2), m) for m in st['messages'])
        if st['event'] == 'launch':
            log['launch'] = now
        limit = cap[0] if cap is not None and s_ego < cap[1] else free_speed
        holding = hold(now, sc)
        v = 0. if holding else min(limit, v + a * DT); s_ego += v * DT
        while idx + 1 < len(arc) and arc[idx + 1] <= s_ego:
            idx += 1
        p = pose_at(route, arc, s_ego)
        poly = ego_body(p)
        prev = dict(ego=dict(x=p['x'], y=p['y'], speed=v), ego_poly=poly, walker_poly=walker_box(*walker_fn(now)),
                    ego_target=0. if holding else limit)
        if cap is not None and s_ego < cap[1]:
            prev.update(cap_speed=cap[0], cap_until_s=cap[1])
        if log['t_center'] is None and min(x for x, _ in poly) <= 0.:
            log['t_center'] = now
        if log['t_line'] is None and sc.front_y() >= STOP_Y:
            log['t_line'] = now
    return sc, log


class TruckStepTest(unittest.TestCase):
    def test_space_without_crossing_meets_center_line_timing(self):
        for seed in range(25):
            sc, log = run_demo(seed, space_at=(.5,))
            self.assertIsNotNone(log['launch'], seed)
            if sc.plan['case'] == '늦음':
                continue
            self.assertAlmostEqual(log['t_line'] - log['t_center'], sc.p['line_offset_s'], delta=.1, msg=seed)

    def test_crawl_cap_passed_through_step_inputs(self):
        for seed in range(15):
            sc, log = run_demo(seed, space_at=(.5,), cap=(1.05, 9.))
            if sc.plan is None or sc.plan['case'] == '늦음':
                continue
            self.assertAlmostEqual(log['t_line'] - log['t_center'], sc.p['line_offset_s'], delta=.12, msg=seed)

    def test_walker_position_alone_does_not_delay_bike(self):
        # 보행자가 교차로 모퉁이 보도나 다른 차도 위에 서 있어도 우리 차가 서지 않으면 오토바이는 제때 나옴
        for walker in ((-7.5, 8.5), (1.0, 12.55), (-1.65, -30.)):
            sc, log = run_demo(3, space_at=(.5,), walker_fn=lambda t, w=walker: w)
            self.assertIn('출발 예약 · 우리 차가 중앙선에 들어가는 때에 맞춰 출발', [m for _, m in log['messages']])
            self.assertEqual(sc.ego_waits, 0)
            self.assertFalse(sc.plan['after_center_line'])
            self.assertAlmostEqual(log['t_line'] - log['t_center'], sc.p['line_offset_s'], delta=.1, msg=walker)

    def test_space_while_ego_stopped_for_walker_waits_then_meets(self):
        # 우리 차가 보행자 앞에서 4초 서 있는 동안 Space → 기다렸다가(대기 지점으로 다가감) 다시 움직이면 맞춰 출발
        sc, log = run_demo(4, space_at=(1.5, 4.5), hold=lambda t, sc: t < 4.)
        messages = [m for _, m in log['messages']]
        self.assertIn('출발 예약 · 우리 차가 다시 움직이면 맞춰 출발', messages)
        self.assertIn('오토바이 대기 · 우리 차가 다시 움직이면 출발 시각 계산', messages)
        self.assertGreaterEqual(log['launch'], 4. - DT)
        self.assertIsNotNone(sc.preroll_s)
        self.assertIn(sc.requests[1]['block_reason'], ('오토바이가 이미 출발했습니다', '이미 출발 대기 중입니다'))
        self.assertAlmostEqual(log['t_line'] - log['t_center'], sc.p['line_offset_s'], delta=.15)

    def test_ego_stops_after_launch_bike_waits_hidden_then_meets(self):
        # 오토바이 출발 0.3초 뒤부터 우리 차가 2.5초 섬(아직 트럭 뒤에 가려진 동안)
        hold = lambda t, sc: sc.release_s is not None and sc.release_s + .3 <= t < sc.release_s + 2.8
        for seed in (5, 9, 14):
            sc, log = run_demo(seed, space_at=(.5,), hold=hold)
            self.assertGreater(sc.hidden_waits, 0, seed)
            self.assertFalse(sc.plan['after_center_line'])
            self.assertAlmostEqual(log['t_line'] - log['t_center'], sc.p['line_offset_s'], delta=.15, msg=seed)

    def test_space_after_center_line_launches_at_once(self):
        sc, log = run_demo(6, space_at=(14.,))
        self.assertIsNotNone(log['t_center'])
        self.assertLess(log['t_center'], 14.)
        self.assertTrue(sc.requests[0]['accepted'])
        self.assertTrue(sc.requests[0]['after_center_line'])
        self.assertIn('출발 · 우리 차가 이미 중앙선을 넘어 바로 출발', [m for _, m in log['messages']])
        self.assertAlmostEqual(log['launch'], 14., delta=2 * DT)
        self.assertEqual(sc.plan['case'], '늦음')
        self.assertIsNotNone(log['t_line'])                                       # 오토바이가 실제로 정지선을 지나감



# ---- 12월 3일~4일: 빠른 자율차, 트럭 우회전, Space 순간 출발 ----
REAL_TRUCK_LEN, REAL_TRUCK_HALF_W = 7.9357, 2.8911 / 2       # european_hgv 실측(팀 기록)
REAL_TRUCK_FRONT_Y = STOP_Y - .25


def ego_box_at(x, y, yaw_deg, half_len=2.4, half_w=1.08):
    yaw = math.radians(yaw_deg); c, s = math.cos(yaw), math.sin(yaw)
    return [(x + dx * c - dy * s, y + dx * s + dy * c) for dx, dy in
            ((-half_len, -half_w), (half_len, -half_w), (half_len, half_w), (-half_len, half_w))]


def poly_gap(a, b):
    """두 볼록 사각형 사이 최소 거리(겹치면 0) — 시험용 간단 계산."""
    def seg(p, q, r):
        dx, dy = r[0] - q[0], r[1] - q[1]
        l2 = dx * dx + dy * dy
        u = 0. if l2 == 0 else max(0., min(1., ((p[0] - q[0]) * dx + (p[1] - q[1]) * dy) / l2))
        return math.hypot(p[0] - q[0] - u * dx, p[1] - q[1] - u * dy)

    def inside(p, poly):
        sign = None
        for i in range(len(poly)):
            q, r = poly[i], poly[(i + 1) % len(poly)]
            cross = (r[0] - q[0]) * (p[1] - q[1]) - (r[1] - q[1]) * (p[0] - q[0])
            if abs(cross) < 1e-12:
                continue
            if sign is None:
                sign = cross > 0
            elif sign != (cross > 0):
                return False
        return True
    if any(inside(p, b) for p in a) or any(inside(p, a) for p in b):
        return 0.
    return min(min(seg(p, b[i], b[(i + 1) % 4]) for i in range(4) for p in a),
               min(seg(p, a[i], a[(i + 1) % 4]) for i in range(4) for p in b))


def drive_turn(turn, ego_x0=-8.5, ego_v=4.2, stop_x=-28., bike_clear_at=0., T=40.):
    """우리 차가 서쪽 안쪽 차로(y=-1.65)를 ego_v 로 달리다 stop_x 에서 섬. 트럭을 매 칸 갱신하고 최소 간격을 잼."""
    x, gaps, gaps_x = ego_x0, [], []
    for k in range(int(T / DT)):
        now = k * DT
        ego = ego_box_at(x, -1.65, 180.)
        bike_rear = REAL_TRUCK_FRONT_Y + (5. if now >= bike_clear_at else -30.)
        turn.update(now, DT, bike_rear, ego)
        if turn.start_s is not None:
            gaps.append(poly_gap(turn.polygon(), ego))
            gaps_x.append(min(px for px, _ in turn.polygon()) - max(px for px, _ in ego))
        v = ego_v if x - stop_x > .5 else 0.
        x -= v * DT
    return gaps, gaps_x


class TruckTurnTest(unittest.TestCase):
    def turn(self):
        return TruckTurn(REAL_TRUCK_FRONT_Y, REAL_TRUCK_LEN, REAL_TRUCK_HALF_W)

    def test_starts_where_the_truck_stands(self):
        t = self.turn()
        x, y, yaw = t.center_yaw()
        self.assertAlmostEqual(x, -1.65, places=6)
        self.assertAlmostEqual(y, REAL_TRUCK_FRONT_Y - REAL_TRUCK_LEN / 2, places=6)   # TruckBikeScene.truck_center_y 와 같음
        self.assertAlmostEqual(yaw, 90., places=6)
        xs = [px for px, _ in t.polygon()]
        self.assertAlmostEqual(min(xs), -1.65 - REAL_TRUCK_HALF_W, places=6)

    def test_turn_stays_on_road_and_ends_in_outer_lane(self):
        t = self.turn()
        self.assertLessEqual(t.check['sidewalk_intrusion_m'], .05)
        worst_edge = 0.
        while t.s < t.s_stop:
            t._advance(.2)
            for px, py in t.polygon():
                if px < -10.3:
                    worst_edge = max(worst_edge, -6.6 - py)          # 서쪽 도로 북쪽 끝(보도) 넘음
                if py < -10.6:
                    worst_edge = max(worst_edge, px - 3.3, -3.3 - px)  # 북쪽 도로 밖
        self.assertLessEqual(worst_edge, .05)
        x, y, yaw = t.center_yaw()
        self.assertAlmostEqual(y, -4.95, delta=.15)                  # 서쪽 도로 바깥 차로
        self.assertAlmostEqual(abs(yaw), 180., delta=2.)

    def test_sidewalk_depth_marks_corner_only(self):
        self.assertEqual(sidewalk_depth(-1.65, -20.), 0.)            # 북쪽 도로
        self.assertEqual(sidewalk_depth(-20., -4.95), 0.)            # 서쪽 도로 바깥 차로
        self.assertGreater(sidewalk_depth(-5., -8.5), 0.)            # 모서리 보도 원호 안
        self.assertGreater(sidewalk_depth(-5., -14.), 0.)            # 북쪽 도로 서쪽 보도
        self.assertGreater(sidewalk_depth(-15., -7.), 0.)            # 서쪽 도로 북쪽 보도

    def test_waits_for_bike_then_for_ego(self):
        t = self.turn()
        near_ego = ego_box_at(-2., 2., -135.)                        # 우리 차가 아직 교차로 안
        for k in range(30):
            self.assertEqual(t.update(k * DT, DT, REAL_TRUCK_FRONT_Y - 10., near_ego), 'wait')   # 오토바이 아직 트럭 뒤
        self.assertIsNone(t.bike_cleared_s)
        for k in range(30, 60):
            self.assertEqual(t.update(k * DT, DT, REAL_TRUCK_FRONT_Y + 5., near_ego), 'wait')    # 오토바이는 갔지만 우리 차가 가까움
        self.assertIsNotNone(t.bike_cleared_s)
        self.assertEqual(t.s, 0.)
        far_ego = ego_box_at(-12., -1.65, 180.)
        self.assertEqual(t.update(2., DT, REAL_TRUCK_FRONT_Y + 5., far_ego), 'start')
        self.assertGreater(t.wait_ego_frames, 0)

    def test_follows_ego_without_coming_alongside(self):
        t = self.turn()
        gaps, gaps_x = drive_turn(t)
        self.assertIsNotNone(t.turned_s)                             # 트럭이 서쪽 도로에 다 들어감
        self.assertGreaterEqual(min(gaps_x), t.gap_x - .05)           # 늘 우리 차보다 3 m 이상 뒤(동쪽)
        self.assertGreaterEqual(min(gaps), 2.9)
        self.assertLessEqual(t.max_speed, t.v_straight + 1e-9)

    def test_holds_when_ego_stops_early(self):
        t = self.turn()
        gaps, gaps_x = drive_turn(t, ego_x0=-12., ego_v=0., stop_x=-12.)   # 우리 차가 출구 바로 앞에서 서 있음
        self.assertIsNotNone(t.start_s)
        self.assertGreaterEqual(min(gaps_x), t.gap_x - .05)
        self.assertGreater(t.follow_frames, 0)
        self.assertIsNone(t.turned_s)                                # 우리 차를 지나쳐 들어가지 않음
        self.assertLess(t.v, .05)


def demo_start_route():
    """실제 시연 출발점(y=19.6)에서 시작하는 가상 좌회전 경로(중앙선까지 약 11 m, 실제 경로 11.05 m)."""
    return [p for p in left_turn_route() if p['y'] <= 19.6 + 1e-9]


class ManualLaunchTest(unittest.TestCase):
    """12월 4일(--bike-now): Space 를 누른 순간 트럭 뒤 오토바이가 바로 최대 가속으로 출발. 우리 차 시각에 맞추지 않음."""

    def run_manual(self, seed, space_at, ego_target=3.5, T=14.):
        route = demo_start_route(); arc = route_arc(route); s_center = center_line_s(route, arc, ego_body)
        sc = TruckBikeScene(seed, STOP_Y, REAL_TRUCK_LEN, REAL_TRUCK_HALF_W, MOTO_LEN, MOTO_HALF_W, manual=True)
        p0 = route[0]
        prev = dict(ego=dict(x=p0['x'], y=p0['y'], speed=0.), ego_poly=ego_body(p0), walker_poly=None,
                    ego_target=ego_target)
        s_ego, v, idx = 0., 0., 0
        log = dict(messages=[], launch=None, t_line=None, v_line=None)
        for k in range(1, int(T / DT)):
            now = k * DT
            st = truck_step(sc, now, DT, any(abs(now - t) < DT / 2 for t in space_at), prev, route, arc, s_center, idx, 3.5)
            log['messages'].extend(st['messages'])
            if st['event'] == 'launch':
                log['launch'] = now
            v = min(ego_target, v + sc.a_pred * DT); s_ego += v * DT
            while idx + 1 < len(arc) and arc[idx + 1] <= s_ego:
                idx += 1
            p = pose_at(route, arc, s_ego)
            prev.update(ego=dict(x=p['x'], y=p['y'], speed=v), ego_poly=ego_body(p))
            if log['t_line'] is None and sc.front_y() >= STOP_Y:
                log['t_line'], log['v_line'] = now, sc.v
        return sc, log

    def test_step_inputs_without_walker(self):
        route = left_turn_route(); arc = route_arc(route); s_center = center_line_s(route, arc, ego_body)
        sc = scene(3, manual=True)
        p0 = route[0]
        prev = dict(ego=dict(x=p0['x'], y=p0['y'], speed=0.), ego_poly=ego_body(p0), walker_poly=None, ego_target=3.5)
        crossed, t_ego, walker, holding = step_inputs(sc, prev, route, arc, s_center, 0, 3.5)
        self.assertFalse(crossed); self.assertIsNotNone(t_ego); self.assertIsNone(walker); self.assertFalse(holding)

    def test_space_launches_in_the_same_frame_at_full_accel(self):
        for seed in range(25):
            for space in (.5, 1.2, 3.):
                sc, log = self.run_manual(seed, (space,))
                self.assertAlmostEqual(log['launch'], space, delta=DT / 2, msg=(seed, space))
                self.assertEqual(sc.plan['case'], '수동')
                self.assertEqual(sc.a_run, sc.a_max)
                self.assertEqual((sc.replans, sc.hidden_waits, sc.ego_waits), (0, 0, 0))   # 다시 계획·숨어서 기다림 없음
                self.assertIn('Space · 트럭 뒤 오토바이 바로 출발', log['messages'])
                self.assertIsNotNone(log['t_line'])
                self.assertAlmostEqual(log['t_line'], sc.plan['planned_line_s'], delta=2 * DT, msg=(seed, space))
                self.assertAlmostEqual(log['v_line'] * 3.6, sc.p['kmh'], delta=.5, msg=(seed, space))  # 정지선 전에 목표 속도
                self.assertIsNone(sc.reveal['target_line_s'])                # 맞출 목표 시각 없음

    def test_launches_even_while_ego_stands(self):
        sc, log = self.run_manual(4, (1.,), ego_target=0.)
        self.assertAlmostEqual(log['launch'], 1., delta=DT / 2)
        self.assertEqual(sc.ego_waits, 0)

    def test_second_space_is_refused(self):
        sc, log = self.run_manual(5, (1., 2.))
        self.assertTrue(sc.requests[0]['accepted'])
        self.assertFalse(sc.requests[1]['accepted'])
        self.assertIn('출발 보류 · 오토바이가 이미 출발했습니다', log['messages'])

    def test_no_space_no_bike(self):
        sc, log = self.run_manual(6, ())
        self.assertIsNone(log['launch'])
        self.assertIsNone(sc.release_s)
        self.assertEqual(sc.s, 0.)


VAN_LEN = 5.91                                   # vehicle.mercedes.sprinter 길이(대략, 실행 때는 실제 차체에서 읽음)
VAN_STOP_FRONT_X = ww.VAN_CENTER_X + VAN_LEN / 2. + 3.


class TruckTurnVanTest(unittest.TestCase):
    """12월 4일: 서쪽 바깥 차로 밴 3 m 뒤에서 멈춤, 진행 길 위 보행자에게는 clear_m 앞에서 양보."""

    def turn(self):
        return TruckTurn(REAL_TRUCK_FRONT_Y, REAL_TRUCK_LEN, REAL_TRUCK_HALF_W, stop_front_x=VAN_STOP_FRONT_X)

    def test_stops_three_metres_behind_van(self):
        t = self.turn()
        self.assertLessEqual(t.check['sidewalk_intrusion_m'], .05)
        drive_turn(t, stop_x=-44.)
        self.assertIsNotNone(t.turned_s)
        self.assertIsNotNone(t.stopped_s)
        front_x = min(x for x, _ in t.polygon())
        self.assertAlmostEqual(front_x, VAN_STOP_FRONT_X, delta=.15)
        self.assertGreaterEqual(front_x - (ww.VAN_CENTER_X + VAN_LEN / 2.), 2.85)      # 밴 뒤끝과 3 m
        x, y, yaw = t.center_yaw()
        self.assertAlmostEqual(y, ww.LANE_Y, delta=.15)
        self.assertEqual(t.other_hold_frames, 0)

    def test_walker_at_van_front_does_not_hold_truck(self):
        t = self.turn()
        spot = ww.walker_spot(ww.VAN_CENTER_X, VAN_LEN)
        far_ego = ego_box_at(-40., -1.65, 180.)
        for k in range(int(25 / DT)):
            t.update(k * DT, DT, REAL_TRUCK_FRONT_Y + 5., far_ego, (walker_box(*spot),))
        self.assertIsNotNone(t.stopped_s)
        self.assertEqual(t.other_hold_frames, 0)
        self.assertGreater(convex_gap(t.polygon(), walker_box(*spot)), 9.)

    def test_holds_for_walker_on_its_path_then_goes(self):
        t = self.turn()
        walker = walker_box(-14., ww.LANE_Y)                         # 보행자가 트럭 진행 길(바깥 차로)까지 나옴
        far_ego = ego_box_at(-40., -1.65, 180.)
        gaps = []
        for k in range(int(30 / DT)):
            now = k * DT
            near = now < 15.
            t.update(now, DT, REAL_TRUCK_FRONT_Y + 5., far_ego, (walker,) if near else ())
            if near:
                gaps.append(convex_gap(t.polygon(), walker))
        self.assertGreater(t.other_hold_frames, 0)
        self.assertGreaterEqual(min(gaps), t.clear_m - .1)
        self.assertLess(gaps[-1], t.clear_m + .5)                    # 보행자 앞에서 서 있었음
        self.assertIsNotNone(t.stopped_s)                             # 보행자가 비킨 뒤 밴 뒤까지 감


if __name__ == '__main__':
    unittest.main()
