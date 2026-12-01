"""CARLA 없이: 실제 자율차형 교차로 판단(yongam_flow_guard) 검사. 가상 좌회전 경로와 가짜 라이다 후보 사용."""
import math

from yongam_flow_guard import FlowEntryGuard, FlowTurnGuard, conflict_window


def left_turn_route():
    pts = []
    y = 40.0
    while y > 12.0:                                   # 북쪽(y 감소)으로 직진
        pts.append(dict(x=1.65, y=y, yaw=-90.0, road_id=1, s=y - 12.0))
        y -= 0.5
    cx, cy, r = 1.65 - 10.0, 12.0, 10.0               # 반지름 10 m 좌회전 (북 -> 서)
    for i in range(0, 32):
        a = math.radians(i / 31 * 90)
        pts.append(dict(x=cx + r * math.cos(a), y=cy - r * math.sin(a), yaw=-90.0 - i / 31 * 90, road_id=102, s=i))
    x = cx
    while x > -40:
        x -= 0.5
        pts.append(dict(x=x, y=2.0, yaw=180.0, road_id=4, s=-x))
    return pts


def track(tid, cx, cy, vx, vy, half=(1.08, 2.4), hits=10, confirmed=True):
    return dict(id=tid, observed=True, hits=hits, vx=vx, vy=vy, age_s=0.0, velocity_confirmed=confirmed,
                lo=[cx - half[0], cy - half[1]], hi=[cx + half[0], cy + half[1]], xy=[cx, cy])


def left_rear_m(ego, gap_m, vy, tid='M', x=-1.2, confirmed=True):
    """A 왼쪽 뒤(반대 차로 x -1.2) 오토바이. gap_m = A 차체(여유 0.1 m 포함)와의 실제 상자 거리."""
    lat = (1.65 - 1.18) - (x + 0.4)                    # A 왼쪽 면과 M 오른쪽 면 사이 가로 거리
    lon = math.sqrt(max(0.0, gap_m ** 2 - lat ** 2))   # 세로 거리
    return track(tid, x, ego['y'] + 2.5 + lon + 1.0, 0.0, vy, half=(0.4, 1.0), confirmed=confirmed)


def nearest(route, x, y):
    return min(range(len(route)), key=lambda i: math.dist((route[i]['x'], route[i]['y']), (x, y)))


def entry_case(oncoming, ego_y=21.5, speed=3.5, sight=200.0):
    route = left_turn_route()
    g = FlowEntryGuard(dict(turn_m_s=4.0, entry_sight_range_m=sight, entry_sight_north_y=-500.0))
    g.stop_front_y = 17.3
    g.route = route
    g.route_index = nearest(route, 1.65, ego_y)
    ego = dict(x=1.65, y=ego_y, speed=speed)
    return g.update(1.0, ego, oncoming, 6.5)


def main():
    route = left_turn_route()
    win = conflict_window(route, nearest(route, 1.65, 21.5), dict(x=1.65, y=21.5), 3.0)
    assert win and win['t_in'] < win['t_out'], win
    # 1) 맞은편 차가 멀리(교차 구간 북쪽 45 m, 7.7 m/s) -> 정지하지 않고 진입
    far = entry_case([track('C', -1.65, win['y_min'] - 45 + 2.4, 0.0, 7.7)])
    assert far['allowed'] and '간격 수용' in far['reason'], far
    # 1-1) 같은 상황이라도 라이다 45 m 로는 '간격 충분'을 확인할 수 없음 -> 양보 (11-09 실패 원인)
    blind = entry_case([], sight=45.0)
    assert not blind['allowed'] and '센서 시야 부족' in blind['reason'], blind
    # 2) 맞은편 차가 가까이(교차 구간 북쪽 8 m, 4 m/s: 내가 들어갈 때 아직 교차 구간에 있음) -> 양보(정지선 감속)
    near = entry_case([track('C', -1.65, win['y_min'] - 8 + 2.4, 0.0, 4.0)])
    assert not near['allowed'] and near['target_m_s'] < 3.5, near
    # 3) 속도가 아직 확인 안 된 후보(관측 3회) -> 들어가지 않음
    unk = entry_case([track('C', -1.65, win['y_min'] - 30, 0.0, 0.0, hits=3)])
    assert not unk['allowed'] and '속도 미확인' in unk['reason'], unk
    # 4) 교차 구간 안에 멈춘 후보 -> 들어가지 않음
    stop = entry_case([track('C', -1.65, (win['y_min'] + win['y_max']) / 2, 0.0, 0.0)])
    assert not stop['allowed'] and '정지 후보' in stop['reason'], stop
    # 5) 이미 지나간 후보만 있음 -> 진입
    gone = entry_case([track('C', -1.65, win['y_max'] + 6, 0.0, 7.7)])
    assert gone['allowed'], gone
    # 6) 라이다 상한(10 m/s)에 걸린 후보: 1배로는 충분해도 2.2배 가정으로 부족하면 양보
    d = 26.0
    sat = entry_case([track('C', -1.65, win['y_min'] - d + 2.4, 0.0, 9.8)])
    slow = entry_case([track('C', -1.65, win['y_min'] - d + 2.4, 0.0, 6.0)])
    assert not sat['allowed'], ('상한 후보는 더 보수적으로', sat)
    # 7) 너무 멀리(정지선 20 m 전)에서는 아직 결정하지 않음
    early = entry_case([], ego_y=17.3 + 2.4 + 20)
    assert not early['allowed']

    # 좌회전 중 판단: A 가 회전 시작점 근처(y 13), 회전 속도 4 m/s
    i0 = nearest(route, 1.65, 13.0)
    ego = dict(x=1.65, y=13.0, speed=4.0)
    tg = FlowTurnGuard(dict(turn_speeds_m_s=[3.0, 2.0, 1.2, 0.7]))
    free = tg.update(0.0, ego, [], route, i0, 4.0)
    assert free['target_m_s'] == 4.0 and not free['stop'] and tg.stop_at is None
    # 8) 뒤에서 아주 가깝게 빠르게 오는 오토바이(바로 옆) -> 정지
    m_close = track('M', 0.2, 16.5, 0.0, -9.0, half=(0.4, 1.0))
    close = tg.update(0.1, ego, [m_close], route, i0, 4.0)
    assert close['stop'] and tg.full_stop_at is not None, close
    # 9) 감속만으로 충분한 경우가 실제로 있는지: 거리·속도를 바꿔 가며 찾음 (정지 없이 감속 단계 존재)
    found_slow = None
    for dist in range(10, 40, 2):
        for vy in (-4.0, -6.0, -8.0):
            g2 = FlowTurnGuard(dict(turn_speeds_m_s=[3.0, 2.0, 1.2, 0.7]))
            r = g2.update(0.0, ego, [track('M', -1.2, 13.0 + dist, 0.0, vy, half=(0.4, 1.0))], route, i0, 4.0)
            if 0 < r['target_m_s'] < 4.0:
                found_slow = (dist, vy, r['target_m_s'])
                break
        if found_slow:
            break
    assert found_slow, '감속만으로 피하는 조건이 하나도 없음'
    # 10) 위협이 앞으로 빠져나가면 0.3 초 뒤 회전 속도로 복귀
    g3 = FlowTurnGuard(dict(turn_speeds_m_s=[3.0, 2.0, 1.2, 0.7]))
    g3.update(0.0, ego, [m_close], route, i0, 4.0)
    passed = track('M', -1.2, -8.0, 0.0, -9.0, half=(0.4, 1.0))
    r1 = g3.update(0.1, dict(ego, speed=0.0), [passed], route, i0, 4.0)
    r2 = g3.update(0.45, dict(ego, speed=0.0), [passed], route, i0, 4.0)
    assert r1['target_m_s'] < 4.0 and r2['target_m_s'] == 4.0 and g3.resume_at is not None, (r1, r2)
    # 11) 서 있는 A 뒤 같은 차로로 다가오는 오토바이(영상 상황): 서도 피할 수 없으니 정지하지 않고 진행
    ego0 = dict(x=1.65, y=19.6, speed=0.0)
    i1 = nearest(route, 1.65, 19.6)
    g4 = FlowTurnGuard(dict(turn_speeds_m_s=[3.0, 2.0, 1.2, 0.7]))
    r4 = g4.update(0.0, ego0, [track('M', 1.65, 19.6 + 12.0, 0.0, -8.0, half=(0.4, 1.0))], route, i1, 4.0)
    assert not r4['stop'] and r4['target_m_s'] > 0 and '진행 유지' in r4['reason'], r4
    # 12) 같은 오토바이가 왼쪽(반대 차로 쪽)으로 나와 옆에 붙으면 정지
    g5 = FlowTurnGuard(dict(turn_speeds_m_s=[3.0, 2.0, 1.2, 0.7]))
    r5 = g5.update(0.0, ego, [track('M', -0.3, 14.0, 0.0, -9.0, half=(0.4, 1.0))], route, i0, 4.0)
    assert r5['stop'], r5
    # 13) 출발 구간 커브를 돌아오는 먼 뒤차(왼쪽 뒤 42 m, 3.9 m/s) + 길가 기둥(경로에서 0.3 m) -> 정지하지 않음
    pole = track('P', 1.65 - 10.0 + 12.0 * math.cos(math.radians(45)), 12.0 - 12.0 * math.sin(math.radians(45)), 0.0, 0.0, half=(0.1, 0.1))   # 회전 바깥쪽 2.0 m (v29 재출발 검사 0.5 m 는 통과, 예측 여유 포함 0.4 m)
    curve_m = track('M', -0.97, 13.0 + 42.0, 2.5, -3.0, half=(0.4, 1.0))
    g6 = FlowTurnGuard(dict(turn_speeds_m_s=[3.0, 2.0, 1.2, 0.7]))
    r6 = g6.update(0.0, ego, [curve_m, pole], route, i0, 4.0)
    assert not r6['stop'] and r6['target_m_s'] == 4.0, r6
    # 14~18) 급정거 거리 = max(8 m, 속도 x 1 초), 라이다 속도 상한(9.5 m/s 이상)이면 22 m/s 가정 -> 22 m
    cfg = dict(turn_speeds_m_s=[3.0, 2.0, 1.2, 0.7])

    def emergency(gap_m, vy):
        g = FlowTurnGuard(cfg)
        r = g.update(0.0, ego, [left_rear_m(ego, gap_m, vy)], route, i0, 4.0)
        return r, g.last_emergency

    r, e = emergency(7.0, -5.0)                           # 느린 오토바이 7 m -> 급정거 (8 m 안)
    assert r['stop'] and r['emergency'] and abs(e['d_stop_m'] - 8.0) < 1e-6 and abs(e['d_m'] - 7.0) < 0.05, (r, e)
    r, e = emergency(8.6, -5.0)                           # 느린 오토바이 8.6 m -> 급정거 아님
    assert not r['emergency'], r
    r, e = emergency(8.6, -9.0)                           # 9 m/s 오토바이 8.6 m -> 급정거 거리 9 m 안
    assert r['stop'] and r['emergency'] and abs(e['d_stop_m'] - 9.0) < 1e-6, (r, e)
    r, e = emergency(20.0, -9.8)                          # 상한에 걸린 후보 20 m -> 72 km/h 이상 가정, 22 m 안
    assert r['stop'] and r['emergency'] and e['saturated'] and abs(e['d_stop_m'] - 22.0) < 1e-6, (r, e)
    r, e = emergency(25.0, -9.8)                          # 상한 후보라도 25 m 면 급정거 아님
    assert not r['emergency'], r
    # 19) 같은 차로 바로 뒤 오토바이는 3 m 라도 급정거하지 않음 (서도 피할 수 없음, 11 번과 같은 이유)
    g7 = FlowTurnGuard(cfg)
    r7 = g7.update(0.0, ego0, [track('M', 1.65, 19.6 + 2.5 + 3.0 + 1.0, 0.0, -8.0, half=(0.4, 1.0))], route, i1, 4.0)
    assert not r7.get('emergency') and not r7['stop'], r7
    # 20) 위험 기억: 위협이 잠깐 안 보여도 마지막 속도로 움직였다고 보고 급정거 (11-09 flow-225247 실패 원인)
    g8 = FlowTurnGuard(cfg)
    a = g8.update(0.0, ego, [left_rear_m(ego, 10.0, -9.0)], route, i0, 4.0)
    assert not a['emergency'], a
    b = g8.update(0.3, ego, [], route, i0, 4.0)           # 안 보임: 기억 위치는 2.7 m 다가옴
    assert b['stop'] and b['emergency'] and g8.last_emergency['ghost'] and '기억' in b['reason'], b
    # 21) 기억한 위협이 A 앞범퍼보다 2.9 m 앞으로 빠져나간 것으로 계산되면 해제 -> 0.3 초 뒤 회전 속도 복귀
    t_free = None
    for k in range(1, 50):
        now = 0.3 + 0.1 * k
        r = g8.update(now, dict(ego, speed=0.0), [], route, i0, 4.0)
        if r['target_m_s'] == 4.0:
            t_free = now
            break
    assert t_free is not None and t_free <= 3.3 + 0.35 and g8.resume_at is not None, t_free
    # 22) 같은 자리에서 다른 번호로 다시 잡힘(속도 아직 0): 기억 속도를 이어받아 계속 위협으로 봄
    g9 = FlowTurnGuard(cfg)
    m0 = left_rear_m(ego, 10.0, -9.0)
    g9.update(0.0, ego, [m0], route, i0, 4.0)
    cy = (m0['lo'][1] + m0['hi'][1]) / 2 - 9.0 * 0.3
    n = track('N', -1.2, cy, 0.0, 0.0, half=(0.4, 1.0), hits=3, confirmed=False)
    rn = g9.update(0.3, ego, [n], route, i0, 4.0)
    assert rn['stop'] and rn['emergency'] and g9.last_emergency['id'] == 'N', rn
    # 23) 3 초 넘게 안 보이면(빠져나간 것도 확인 못 함) 기억 삭제
    g10 = FlowTurnGuard(cfg)
    slow_far = left_rear_m(ego, 30.0, -0.8)
    g10.update(0.0, ego, [slow_far], route, i0, 4.0)
    assert 'M' in g10.memory
    g10.update(3.2, ego, [], route, i0, 4.0)
    assert 'M' not in g10.memory
    print('실제 자율차형 판단 검사 통과: 초입 7 경우, 좌회전 중 정지·감속(%s)·복귀, 급정거 거리 5 경우, 위험 기억·번호 바뀜·기억 만료' % (found_slow,))


if __name__ == '__main__':
    main()
