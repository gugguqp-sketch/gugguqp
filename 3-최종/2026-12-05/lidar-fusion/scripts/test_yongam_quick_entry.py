"""CARLA 없이: 맞은편 직진 차가 내 좌회전 경로를 지나가는 즉시 출발(QuickPassEntryGuard) 검사."""
from yongam_entry_guard import EntryGuard
from yongam_quick_entry import QuickPassEntryGuard
from yongam_flow_guard import conflict_window
from test_yongam_flow_guard import left_turn_route, track, nearest


def run(guard, frames, route, ego):
    guard.stop_front_y = ego['y'] - 2.4 - 0.1
    if hasattr(guard, 'route'):
        guard.route, guard.route_index = route, nearest(route, ego['x'], ego['y'])
    for t, tracks in frames:
        r = guard.update(t, ego, tracks, 6.5)
        if r['allowed']:
            return t, r['reason']
    return None, r['reason']


def main():
    route = left_turn_route()
    ego = dict(x=1.65, y=19.6, speed=0.0)                    # 정지선에 선 A
    win = conflict_window(route, nearest(route, 1.65, 19.6), ego, 2.0)
    # 맞은편 직진 차 C: 북쪽(y<0)에서 7.7 m/s 로 남쪽으로 직진
    def c_at(t, y0=-20.0, v=7.7, tid='C'):
        cy = y0 + v * t
        return track(tid, -1.65, cy, 0.0, v)
    frames = [(round(0.1 * k, 1), [c_at(0.1 * k)]) for k in range(1, 80)]
    t_v29, _ = run(EntryGuard(), frames, route, ego)
    t_q, why = run(QuickPassEntryGuard(), frames, route, ego)
    assert t_v29 is not None and t_q is not None and t_q < t_v29, (t_q, t_v29)
    assert '바로 출발' in why
    # 출발 시점에 C 의 북쪽 끝은 내 교차 구간을 지나 있어야 함
    c_lo = c_at(t_q)['lo'][1]
    assert c_lo > win['y_max'], (c_lo, win)
    # 뒤따르는 직진 차 D 가 아직 오는 중이면 계속 양보
    frames2 = [(t, tr + [c_at(t, y0=-45.0, tid='D')]) for t, tr in frames]
    t_q2, _ = run(QuickPassEntryGuard(), frames2, route, ego)
    assert t_q2 is None or t_q2 > t_q + 2.0, (t_q2, t_q)
    # 뒤따르는 차가 내 구간에 닿기 전에 서쪽으로 꺾음(우회전) -> 기다리지 않음
    def b_turn(t):
        # 1.5 초부터 서쪽으로 꺾음: 남쪽 속도는 줄고 서쪽 속도가 생기며, 앞 끝은 내 구간 북쪽에 머묾
        if t <= 1.5:
            return track('B', -1.65, -14.0 + 3.0 * t, 0.0, 3.0)
        cy = min(win['y_min'] - 2.4 - 1.0, -9.5 + 0.8 * (t - 1.5))
        return track('B', -1.65 - 2.5 * (t - 1.5), cy, -2.5, 0.8)
    frames3 = [(t, tr + [b_turn(t)]) for t, tr in frames]
    t_q3, _ = run(QuickPassEntryGuard(), frames3, route, ego)
    assert t_q3 is not None and abs(t_q3 - t_q) < 0.31, (t_q3, t_q)
    print('맞은편 직진 차 통과 즉시 출발 검사 통과: v29 %.1f초 → %.1f초, 뒤따르는 직진 차 양보, 우회전 차는 기다리지 않음' % (t_v29, t_q))


if __name__ == '__main__':
    main()
