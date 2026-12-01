"""CARLA 없이: 무작위 M 조건 뽑기·경로 연속성·설정 적용·거동 측정 검사."""
import csv
import json
import math
import tempfile
from pathlib import Path

import yongam_random_motorcycle as rm

ROOT = Path(__file__).resolve().parents[1]


def check_route(route, label):
    steps = [math.dist((a['x'], a['y']), (b['x'], b['y'])) for a, b in zip(route, route[1:])]
    assert max(steps) < 0.4, '%s 경로가 튐: %.3f m' % (label, max(steps))
    turns = [abs((b['yaw'] - a['yaw'] + 180) % 360 - 180) for a, b in zip(route, route[1:])]
    assert max(turns) < 6.0, '%s 경로 방향이 튐: %.2f deg' % (label, max(turns))
    xs = [p['x'] for p in route]
    assert -1.75 <= min(xs) and max(xs) <= 1.75, '%s 가 포장 폭 밖: %s' % (label, (min(xs), max(xs)))


def main():
    cfg = json.loads((ROOT / 'configs/yongam/complete-signal-v29.json').read_text())
    base = rm.baseline_params(cfg)
    sev = rm.severity(base, cfg, base)
    assert abs(sev['ratio'] - 1.0) < 1e-9
    r0, l0 = rm.route_for(base, cfg=cfg)
    assert l0 == 28.0
    check_route(r0, 'v29 기준')
    n = 0
    for level in (1, 2, 3):
        lo, hi = rm.LEVELS[level]['severity']
        for seed in range(60):
            p = rm.sample(cfg, level, rm.new_rng(seed))
            q = rm.sample(cfg, level, rm.new_rng(seed))
            assert p == q, '같은 시드인데 다른 조건'
            assert lo <= p['planned']['ratio'] <= hi
            assert p['pass_x'] <= -1.2 + 1e-9 and p['return_start_y'] <= 7.5 + 1e-9, 'v29 보다 A 에 붙는 조건'
            assert p['post_pass_cruise_m_s'] <= rm.SPEED_LIMIT_M_S
            used = rm.apply(cfg, p, seed)
            assert used['M_random']['seed'] == seed and used['random_used'] is True
            for k in ('vehicles', 'walker', 'parked_vehicles', 't_signal', 'intro'):
                if k == 'vehicles':
                    assert {n_: v for n_, v in used[k].items() if n_ != 'M'} == {n_: v for n_, v in cfg[k].items() if n_ != 'M'}
                else:
                    assert used[k] == cfg[k], k + ' 가 바뀜'
            # 실제 출발 위치가 v29 보다 남쪽/북쪽이어도 경로가 이어지는지
            for start_y in (24.0, 28.0, 35.5, 42.0, 50.0):
                route, length, ret = rm.runtime_overtake(dict(x=1.65, y=start_y, yaw=-90.0), used, rm.REAR_X)
                check_route(route, '단계%d 시드%d 출발y%.0f' % (level, seed, start_y))
                assert length >= rm.MIN_SHIFT_M
                n += 1
    # 출발 계획: v29 기록처럼 A 가 정지선 뒤(19.56)에 서 있을 때, M 이 다가오면 1.2 m 를 못 지키기 전에 hold 가 먼저 켜지는지
    from yongam_routes import rectangle
    a_poly = rectangle(dict(x=1.65, y=19.56, yaw=-90.0), (2.4, 1.08))
    mb = ((1.0, 0.4), (0.0, 0.0))
    for level in (1, 2, 3):
        for seed in range(8):
            used = rm.apply(cfg, rm.sample(cfg, level, rm.new_rng(seed)), seed)
            cache, hold_y, fail_y = {}, None, None
            for i, my in enumerate([50.0 - 0.5 * k for k in range(50)]):
                d = rm.launch_decision(i * 0.1, dict(x=1.65, y=my, yaw=-90.0), 8.0, a_poly, 0.0, -90.0, used, rm.REAR_X, mb, cache)
                if d['plan']['ok']:
                    assert d['plan']['clearance_m'] >= rm.LAUNCH_CLEARANCE_M
                    check_route(d['plan']['route'], '계획 단계%d 시드%d y%.1f' % (level, seed, my))
                if d['hold'] and hold_y is None:
                    hold_y = my
                if not d['plan']['ok'] and fail_y is None:
                    fail_y = my
            assert hold_y is not None and (fail_y is None or hold_y > fail_y), (level, seed, hold_y, fail_y)
    # 측정: 등속 직진 후 왼쪽으로 비켜나는 가짜 기록
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / 'vehicles.csv'
        with path.open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=['vehicle', 'sim_s', 'x', 'y', 'yaw', 'speed_m_s', 'M_launched', 'gap_AM_m', 'turn_guard_stop'])
            w.writeheader()
            for i in range(300):
                t = i / 30
                v = min(20.0, 2.0 + 4.0 * t)
                yaw = -90.0 - (8.0 * math.sin(math.pi * (t - 3) / 2) if 3 <= t <= 5 else 0.0)
                x = 1.65 - (2.8 * (t - 3) / 2 if 3 <= t <= 5 else (2.8 if t > 5 else 0.0))
                if t > 6:
                    x = 1.65
                w.writerow(dict(vehicle='M', sim_s=t, x=x, y=40 - 10 * t, yaw=yaw, speed_m_s=v, M_launched=str(t > 2.5)))
                w.writerow(dict(vehicle='A', sim_s=t, x=1.65, y=20, yaw=-90, speed_m_s=0, M_launched='', gap_AM_m=3.0 + abs(t - 4), turn_guard_stop=str(3.5 < t < 5)))
        res = rm.measure(path)
        assert 70 < res['peak_speed_km_h'] < 73, res['peak_speed_km_h']
        assert 3.0 < res['max_long_acc_m_s2'] < 4.5, res['max_long_acc_m_s2']
        assert 3.0 < res['max_yaw_rate_deg_s'] < 15.0, res['max_yaw_rate_deg_s']
        assert abs(res['min_A_M_body_gap_m'] - 3.0) < 0.05 and res['A_turn_guard_stopped']
        assert 'cut_back_y' in res
    print('무작위 M 검사 통과: 단계별 60 시드, 실행 중 출발 위치 5 곳, 경로 %d 개, 출발 계획(정지한 A, 단계별 8 시드), 측정 계산' % n)


if __name__ == '__main__':
    main()
