"""교차 차량 인식 사후 평가(판단 코드와 무관, 정답은 평가에만 사용).

실행: .venv-carla/bin/python -B scripts/evaluate_cross_tracker.py ../검증_앞차없음_물체추적
물체별 추적 인식 평가: 정답(market_vehicles) 교차 차량이 우리 경로 띠를 지나기 전에 보류 근거 물체로 잡혔는지,
출발 허용 시각, 경로를 지난 차와의 시간 여유(PET)."""
import csv
import gzip
import json
import math
import sys
from pathlib import Path


def rows(path):
    with gzip.open(path, 'rt', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def corners(cx, cy, yaw, hl, hw):
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return [(cx+c*a-s*b, cy+s*a+c*b) for a, b in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]


def main(root):
    root = Path(root)
    total = dict(cars=0, timely=0, detected=0)
    for d in sorted((root/'회차별').iterdir()):
        p = json.loads((d/'parking_summary.json').read_text())
        mt, ms = p['market_traffic'], p['market_signal']
        eb, y0 = mt['ego_box'], mt['ego_lane_y']
        band = eb['half_wid'] + .3
        green = mt['events']['ego_green_s']
        ev = ms['events']
        release = ev.get('release')
        ticks = rows(d/'market_ticks.csv.gz')
        cars = rows(d/'market_vehicles.csv.gz')
        tracks = rows(d/'cross_tracks.csv.gz') if (d/'cross_tracks.csv.gz').exists() else None
        ego = {round(float(t['time_s']), 2): (float(t['ego_x']), float(t['ego_speed']), float(t['signal_gap_m'] or 99))
               for t in ticks}
        times = sorted(ego)
        # 판단 구간: 정지선 30 m 안 ~ 앞범퍼가 교차로 진입(yield_x) 전
        yx = (ms.get('cross_tracker') or {}).get('yield_x', -116.0)
        front = {t: ego[t][0] + eb['offset_x'] - eb['half_len'] for t in times}
        t_dec0 = next((t for t in times if ego[t][2] <= 30), None)
        t_dec1 = next((t for t in times if front[t] < yx - .3), times[-1])
        occ = {}
        for v in cars:
            t = round(float(v['time_s']), 2)
            poly = corners(float(v['x']), float(v['y']), float(v['yaw_deg']), float(v['half_len']), float(v['half_wid']))
            xs, ys = [q[0] for q in poly], [q[1] for q in poly]
            if min(ys) <= y0+band and max(ys) >= y0-band and max(xs) < -98 and min(xs) > -135:
                o = occ.setdefault(v['id'], dict(move=v['move'], t_in=t, t_out=t, xmax=max(xs), runner=v['runner']))
                o['t_out'] = t
                o['xmax'] = max(o['xmax'], max(xs))
        holds = {}
        if tracks:
            for r in tracks:
                if r['reason']:
                    holds.setdefault(round(float(r['time_s']), 2), []).append(
                        (float(r['x0']), float(r['x1']), float(r['y0']), float(r['y1'])))
        bycar = {}
        for v in cars:
            bycar.setdefault(v['id'], []).append(v)
        rel_s = '-' if release is None else '%+.2fs' % (release - green)
        print('== %s: 녹색 %.2fs, 출발 허용 %s, 정지선 통과 %+.2fs, 양보 정지 %s' % (
            d.name, green, rel_s, ev.get('crossed', 0) - green, (ms.get('cross_tracker') or {}).get('yield', [])))
        for cid, o in sorted(occ.items(), key=lambda kv: kv[1]['t_in']):
            if t_dec0 is None or o['t_out'] < t_dec0 or o['t_in'] > t_dec1:
                continue      # 우리 차가 판단하지 않는 시간에 지난 차
            reach = next((t for t in times if front[t] <= o['xmax']), None)
            pet = None if reach is None else reach - o['t_out']
            first = None
            if tracks:
                for v in bycar[cid]:
                    t = round(float(v['time_s']), 2)
                    if t > o['t_in'] or t < o['t_in'] - 4:
                        continue
                    poly = corners(float(v['x']), float(v['y']), float(v['yaw_deg']), float(v['half_len']), float(v['half_wid']))
                    xs, ys = [q[0] for q in poly], [q[1] for q in poly]
                    for key in (t, round(t-.05, 2)):
                        for (a0, a1, b0, b1) in holds.get(key, []):
                            if a0 < max(xs)+1. and a1 > min(xs)-1. and b0 < max(ys)+1.5 and b1 > min(ys)-1.5:
                                first = t if first is None else min(first, t)
            total['cars'] += 1
            if first is not None:
                total['detected'] += 1
                total['timely'] += 1
            lead_s = '-' if first is None else '%.2fs 전' % (o['t_in'] - first)
            pet_s = '-' if pet is None else '%.2fs' % pet
            print('   %s %-5s 위반%s 경로띠 %+.2f~%+.2fs 보류근거로 감지 %s  PET %s' % (
                cid, o['move'], o['runner'], o['t_in']-green, o['t_out']-green, lead_s, pet_s))
    if any(not (d/'cross_tracks.csv.gz').exists() for d in (root/'회차별').iterdir()):
        print('(cross_tracks.csv 가 없는 회차는 기존 판단(TrafficFlow)이라 "보류근거로 감지" 열을 계산하지 않음. 감지는 분석/요약.md 참고)')
    else:
        print('경로를 지난 교차 차량 %d대 중 지나기 전에 보류 근거로 감지 %d대' % (total['cars'], total['timely']))


if __name__ == '__main__':
    main(sys.argv[1])
