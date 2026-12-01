"""CARLA 없이: 시험 오토바이 사람 운전자 모델(yongam_motorcycle_driver) 검사.

2D 운동학(뒤 차축 자전거 모델)과 팀 RouteFollower 로 M 을 직접 움직이고, A 는 미리 정한 움직임으로 둔다.
A 가 반응하지 않는 조건이라 실제 주행보다 엄격하다. CARLA 물리(타이어·제동)는 근사다.
"""
import json
import math
from pathlib import Path

import yongam_motorcycle_driver as md
from turn_route_follower import RouteFollower

REAR_X, WB = -0.7275, 1.3865
A_HALF, M_HALF = (2.4, 1.08), (1.0, 0.4)
DT = 1 / 30.0


def rectangle(cx, cy, yaw, extent):
    """팀 yongam_routes.rectangle 과 같은 꼭짓점 순서."""
    a = math.radians(yaw)
    c, s = math.cos(a), math.sin(a)
    ex, ey = extent
    return [(cx + x * c - y * s, cy + x * s + y * c) for x, y in [(-ex, -ey), (ex, -ey), (ex, ey), (-ex, ey)]]


def simulate(level, seed, a_motion, c_clear_at=1.0, t_end=30.0, m_start_y=45.0):
    """a_motion(t) -> (x, y, yaw, speed). 반환: 최소 간격, 최대 경로 오차, 운전자 기록."""
    p = md.sample_personality(level, md.new_rng(seed))
    drv = md.MotorcycleDriver(p, REAR_X, M_HALF)
    mx, my, myaw, mv = 1.65, m_start_y, -90.0, 6.0
    approach = [dict(x=1.65, y=m_start_y + 1 - 0.5 * i, yaw=-90.0) for i in range(int((m_start_y + 76) / 0.5))]
    fol = RouteFollower(approach, WB, REAR_X, 60.0, lookahead=3.5)
    t, launched, min_gap, max_err, max_lat = 0.0, False, 1e9, 0.0, 0.0
    modes = []
    while t < t_end and my > -60:
        ax, ay, ayaw, av = a_motion(t)
        A = rectangle(ax, ay, ayaw, A_HALF)
        M = rectangle(mx, my, myaw, M_HALF)
        drv.sense(t, A, av, ayaw, t >= c_clear_at)
        steer, info = fol.update(mx, my, math.radians(myaw), t)
        max_err = max(max_err, info['rear_path_error_m'])
        out = drv.step(t, dict(x=mx, y=my, yaw=myaw), mv, M)
        if not modes or modes[-1] != out['mode']:
            modes.append(out['mode'])
        if out['route'] is not None:
            old = fol
            fol = RouteFollower(out['route'], WB, REAR_X, 60.0, lookahead=drv.lookahead(mv), steer_limit=.85, steer_rate=1.2)
            fol.last_steer, fol.last_time = old.last_steer, old.last_time
            launched = True
        if launched:
            fol.lookahead = drv.lookahead(mv)
        desired = min(out['desired_m_s'], max(.45, .7 * info['remaining_m']))
        if desired <= 0:
            acc = -8.0
        elif mv > desired + .15:
            acc = -12.0 * min(.35, max(.08, .22 * (mv - desired)))
        else:
            acc = 5.5 * max(.06, min(p['throttle'], .45 * (desired - mv))) - 0.015 * mv * mv
        mv = max(0.0, mv + acc * DT)
        h = math.radians(myaw)
        rx, ry = mx + REAR_X * math.cos(h), my + REAR_X * math.sin(h)
        yr = mv * math.tan(steer * math.radians(60.0)) / WB
        rx, ry, h = rx + mv * math.cos(h) * DT, ry + mv * math.sin(h) * DT, h + yr * DT
        myaw = math.degrees(h)
        mx, my = rx - REAR_X * math.cos(h), ry - REAR_X * math.sin(h)
        max_lat = max(max_lat, abs(mv * yr))
        min_gap = min(min_gap, md.poly_distance(rectangle(mx, my, myaw, M_HALF), A))
        t += DT
    return dict(min_gap=min_gap, max_err=max_err, finished=my <= -60, launched=launched, log=drv.log, modes=modes, max_lat=max_lat, p=p)


def stopped_at(y):
    return lambda t: (1.65, y, -90.0, 0.0)


def left_turn_after(t0, y_stop=19.56):
    """t0 까지 정지선에 서 있다가 회전 위험 확인 없이 4 m/s 로 좌회전 (반지름 10 m, y 9.5 부터)."""
    def f(t):
        if t < t0:
            return 1.65, y_stop, -90.0, 0.0
        d = min(4.0 * (t - t0), 60.0)
        straight = y_stop - 9.5
        if d <= straight:
            return 1.65, y_stop - d, -90.0, 4.0
        a = min(math.pi / 2, (d - straight) / 10.0)
        if a < math.pi / 2:
            cx, cy = 1.65 - 10.0, 9.5
            return cx + 10.0 * math.cos(a), cy - 10.0 * math.sin(a), -90.0 - math.degrees(a), 4.0
        return 1.65 - 10.0 - (d - straight - 10.0 * math.pi / 2), -0.5, 180.0, 4.0
    return f


def main():
    # 1) 성격: 같은 시드 = 같은 성격, 단계가 오를수록 반응이 빠르고 받아들이는 간격이 작음
    a = md.sample_personality(2, md.new_rng(7))
    assert a == md.sample_personality(2, md.new_rng(7))
    p1 = [md.sample_personality(1, md.new_rng(s)) for s in range(30)]
    p3 = [md.sample_personality(3, md.new_rng(s)) for s in range(30)]
    assert max(q['reaction_s'] for q in p3) <= min(q['reaction_s'] for q in p1)
    assert max(q['accept_clearance_m'] for q in p3) <= min(q['accept_clearance_m'] for q in p1)
    assert all(q['suspect_turn'] for q in p1) and not any(q['suspect_turn'] for q in p3)
    assert all(q['keep_clearance_m'] >= md.HARD_MIN_M for q in p1 + p3)
    flow = json.loads((Path(__file__).resolve().parents[1] / 'configs/yongam/complete-signal-v29-flow.json').read_text())
    used = md.apply_driver(flow, a, 7)
    assert 'M_random' not in used and used['flow_turn'] == flow['flow_turn'] and used['vehicles']['A'] == flow['vehicles']['A']
    assert used['M_driver']['seed'] == 7 and used['M_surprise']['throttle'] == a['throttle']

    # 2) 경로: 지금 위치에서 시작, 비켜나는 폭까지 갔다가 A 차로(x 1.65)로 복귀, 계획 횡가속도는 한도 안
    pose = dict(x=1.65, y=35.5, yaw=-90.0)
    L = max(md.MIN_SHIFT_M, md.shift_length(10.0, -1.2 - 1.65, 5.0))
    r = md.make_route(pose, REAR_X, -1.2, L, 7.0, 21.0)
    assert abs(r[0]['x'] - 1.65) < 0.01 and abs(r[0]['y'] - 35.5) < 0.01
    assert abs(min(q['x'] for q in r) + 1.2) < 0.05 and abs(r[-1]['x'] - 1.65) < 0.01
    shift_part = [q for q in r if q['rear'][1] > 7.0]
    assert max(abs(q['curv']) for q in shift_part) * 10.0 ** 2 <= 5.0 * 1.02
    # 기울어진 채로 다시 계획해도 경로가 지금 진행 방향에서 매끄럽게 시작
    r2 = md.make_route(dict(x=0.5, y=25.0, yaw=-100.0), REAR_X, -1.4, 14.0, 7.0, 21.0)
    assert abs(r2[0]['yaw'] - (-100.0)) < 1.0, r2[0]['yaw']

    # 3) 반응 지연: 늦게 본 A 위치 = 반응 시간 전 위치
    drv = md.MotorcycleDriver(md.sample_personality(1, md.new_rng(1)), REAR_X, M_HALF)
    for k in range(60):
        t = k * 0.05
        drv.sense(t, rectangle(1.65, 20.0 - 4.0 * t, -90.0, A_HALF), 4.0, -90.0, True)
    seen = drv.perceived(2.95)
    assert abs(seen['cy'] - (20.0 - 4.0 * seen['t'])) < 1e-6 and 2.95 - seen['t'] >= drv.p['reaction_s'] - 0.051

    # 4) A 가 회전 위험 정지 위치(v29 기록 y 14.76)에 서 있음: 모든 성격이 부딪히지 않고 지나감
    worst = 1e9
    for lv in (1, 2, 3):
        for sd in range(4):
            res = simulate(lv, sd, stopped_at(14.76))
            assert res['launched'] and res['finished'], (lv, sd, res['modes'])
            assert res['min_gap'] >= 0.5 + 0.2 and res['max_err'] < 0.5, (lv, sd, res['min_gap'], res['max_err'])
            worst = min(worst, res['min_gap'])
    # 5) 맞은편 차가 안 지나가면 추월하지 않음
    res = simulate(3, 0, stopped_at(14.76), c_clear_at=1e9, t_end=12.0)
    assert not res['launched'] and res['min_gap'] >= 0.5, res
    # 6) A 가 확인 없이 좌회전: 좌회전을 의심하는 보통 성격은 기다리거나 급제동해서 닿지 않음
    for sd in range(4):
        res = simulate(1, sd, left_turn_after(3.0))
        assert res['min_gap'] >= 0.5 and res['finished'] and res['max_err'] < 0.5, (sd, res['min_gap'], res['modes'])
    # 7) 매우 공격적 성격은 좌회전을 의심하지 않으므로 A 가 아무 반응 없이 돌면 닿을 수 있음(A 판단을 시험하는 장면)
    hit = [simulate(3, sd, left_turn_after(3.0))['min_gap'] < 0.5 for sd in range(4)]
    print('운전자 모델 검사 통과: 성격·경로·반응 지연, 서 있는 A 12회 최소 간격 %.2f m, 좌회전 A 에 보통 성격 4회 무접촉, '
          '매우 공격적 성격은 A 가 반응하지 않으면 %d/4회 접촉(실제 주행에서는 A 회전 위험 판단이 막아야 하는 장면)' % (worst, sum(hit)))


if __name__ == '__main__':
    main()
