"""스윕 결과 표: table.py 결과폴더... (Space 순으로 정렬해 마크다운 표 출력)"""
import csv, json, sys
from pathlib import Path
ROOT = Path('<경로>/gugguqp/3-최종/2026-12-15_오토바이늦은출발/lidar-fusion/results')
rows = []
for name in sys.argv[1:]:
    d = ROOT / name
    s = json.loads((d / 'summary.json').read_text())
    iv = [float(r['interval_ms']) for r in csv.DictReader(open(d / 'frame_times.csv')) if r['interval_ms']]
    ys = s.get('yield_stats') or {}
    ev = s.get('yield_events') or []
    modes = []
    for e in ev:
        m = e['mode'] + ('(조기)' if e.get('early') else '')
        if not modes or modes[-1][0] != m:
            modes.append((m, e['sim_s']))
    names = dict(crawl='서행', stop='정지', both='정지(모두 겹침)', go='빠져나감', keep='유지', cleared='해제')
    seq = ' → '.join(f"{names.get(m.split('(')[0], m)}{'(조기)' if '(조기)' in m else ''} {t:.2f}" for m, t in modes[:6])
    gap = s.get('motorcycle_min_gap_after_enter_m')
    rows.append((s.get('enter_s') if s.get('enter_s') is not None else 99,
                 f"| {'없음' if s.get('enter_s') is None else f'{s.get(chr(101)+chr(110)+chr(116)+chr(101)+chr(114)+chr(95)+chr(115)):.2f}초'} "
                 f"| {'**충돌**' if s['outcome'] == 'collision' else '완료'} | {'–' if gap is None else f'{gap:.2f} m'} "
                 f"| {(s.get('motorcycle_observed') or {}).get('sim_s', '–')} | {ys.get('first_early_s') or '–'} | {ys.get('first_confirmed_s') or '–'} "
                 f"| {seq or '–'} | {s.get('stopped_seconds', 0):.2f}초 | {sum(x > 55 for x in iv)} / {sum(x > 75 for x in iv)} "
                 f"| {s['duration_s'] / s['driving_wall_s']:.3f} | {name} |"))
print('| Space | 결과 | 최소 간격 | 처음 관측 | 조기 위협 | 속도 확정 | 판단 순서(초) | 정지 시간 | 55/75 ms 초과 틱 | 실시간 배율 | 결과 폴더 |')
print('|---|---|---|---|---|---|---|---|---|---|---|')
for _, line in sorted(rows):
    print(line)
