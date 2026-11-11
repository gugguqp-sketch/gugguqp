"""모니터 표시 전용 보조 계산. 제어기는 읽지 않는다 (A 판단 입력·결과를 바꾸지 않음).

- 추적 후보 속도가 라이다 추적기의 속도 상한에 걸렸는지 표시
- 회전 위험: A 예정 차체와 위험 후보의 예상 위치를 1 초 간격으로 계산 (v29 predicted_gap 과 같은 가정)
- 초입: 맞은편 후보 도착 시간과 내 좌회전 통과 시간 요약
"""
import math

from yongam_routes import rectangle

A_EXT = (2.4, 1.08)


def annotate_tracks(tracks, speed_cap):
    """표시용 사본. 속도는 성분마다 ±speed_cap 으로 잘리므로 한 성분이라도 상한이면 '상한 이상 가능'."""
    out = []
    for t in tracks:
        sat = speed_cap is not None and max(abs(t.get('vx', 0.0)), abs(t.get('vy', 0.0))) >= speed_cap - 1e-3
        out.append(dict(t, speed_cap=speed_cap, saturated=bool(sat)))
    return out


def prediction_series(ego, track, route, index, plan_speed, times=(0.0, 1.0, 2.0, 3.0, 4.0)):
    """predicted_gap 과 같은 방식: A 는 예정 경로를 plan_speed 로, 후보는 지금 속도 그대로."""
    if track is None or not route:
        return []
    plan_speed = max(0.3, plan_speed)
    pts, dist, last = [], 0.0, (ego['x'], ego['y'])
    for p in route[max(0, index - 1):]:
        q = (p['x'], p['y'])
        dist += math.dist(last, q)
        last = q
        pts.append((dist / plan_speed, p))
        if dist > plan_speed * max(times) + 1:
            break
    series = []
    for t in times:
        cand = min(pts, key=lambda tp: abs(tp[0] - t)) if pts else None
        if cand is None:
            continue
        body = rectangle(cand[1], A_EXT, margin=.15)
        lo = [track['lo'][k] + track[('vx', 'vy')[k]] * t for k in range(2)]
        hi = [track['hi'][k] + track[('vx', 'vy')[k]] * t for k in range(2)]
        series.append(dict(t=t, body=[list(p) for p in body], box=[[lo[0], lo[1]], [hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]]]))
    return series


def entry_summary(route, index, ego, tracks, turn_m_s=4.0):
    """표시용 요약 문장. 판단은 하지 않는다."""
    try:
        from yongam_flow_guard import conflict_window, OPP_LANE
    except ImportError:
        return None
    v_plan = max(1.5, min(turn_m_s, (ego['speed'] + turn_m_s) / 2))
    win = conflict_window(route, index, ego, v_plan)
    if win is None:
        return None
    best = None
    for t in tracks:
        cx = (t['lo'][0] + t['hi'][0]) / 2
        if not OPP_LANE[0] < cx < OPP_LANE[1] or t.get('hits', 0) < 3 or t['lo'][1] > win['y_max']:
            continue
        if t['vy'] > 0.5:
            arrive = max(0.0, (win['y_min'] - t['hi'][1]) / t['vy'])
            if best is None or arrive < best[0]:
                best = (arrive, t['id'], t.get('saturated', False))
    mine = '내 좌회전 통과 약 %.1f초' % win['t_out']
    if best is None:
        return '맞은편 접근 후보 없음 · ' + mine
    return '맞은편 후보 %s 교차 구간 도착 약 %.1f초%s · %s' % (best[1], best[0], '(속도 상한, 더 빠를 수 있음)' if best[2] else '', mine)
