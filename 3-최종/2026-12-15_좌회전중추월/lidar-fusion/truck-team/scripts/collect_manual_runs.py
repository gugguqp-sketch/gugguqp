"""수동(스페이스 출발·직접 조작) 오토바이 실행 결과 모으기: results/team-manual-*/summary.json → manual_runs.csv + 화면 표.
유효, 속도 미달, 불성립, 실행 오류를 집계한다. 무충돌은 유효 판에서만 계산한다.

  python3 scripts/collect_manual_runs.py results
"""
import csv
import json
import sys
from collections import defaultdict
from pathlib import Path

root = Path(sys.argv[1] if len(sys.argv) > 1 else 'results')
rows = []
for p in sorted(root.glob('team-manual-*/summary.json')):
    r = json.loads(p.read_text())
    sr = dict(r.get('sweep_row') or {})
    control = sr.get('control') or r.get('control')
    if control not in ('manual', 'trigger'):
        continue
    sr.update(control=control, folder=p.parent.name)
    for key in ('moto_type', 'algorithm', 'lidar_range_m'):
        sr.setdefault(key, r.get(key))
    sr.setdefault('manual_result', '오류' if r.get('status') == '오류' else '불성립')
    rows.append(sr)
if not rows:
    raise SystemExit('수동 실행 결과가 없습니다: %s/team-manual-*' % root)
keys = list(dict.fromkeys(k for r in rows for k in r))
out = root / 'manual_runs.csv'
with out.open('w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
name = {'cutin': 'A 칼치기', 'truck_yield': 'C 트럭 양보 옆'}
g = defaultdict(list)
for r in rows:
    g[({'trigger': '스페이스 출발', 'manual': '직접 조작'}.get(r['control'], r['control']), name.get(r['moto_type'], r['moto_type']),
       r['algorithm'], r['lidar_range_m'])].append(r)
print('방식 | 상황 | 알고리즘 | LiDAR(m) | 유효 | 무충돌 | 충돌 | 속도 미달 | 불성립 | 오류')
for k, v in sorted(g.items(), key=str):
    ok = [r for r in v if r['manual_result'] == '유효']
    col = sum(1 for r in ok if str(r['collision']).lower() == 'true')
    slow = sum(1 for r in v if r['manual_result'] == '속도 미달')
    invalid = sum(1 for r in v if r['manual_result'] == '불성립')
    errors = sum(1 for r in v if r['manual_result'] == '오류')
    print(' | '.join(str(value) for value in (*k, len(ok), len(ok) - col, col, slow, invalid, errors)))
print('유효 회차의 무충돌 수와 전체 회차 CSV →', out)
