"""수동 오토바이 실행 결과 모으기: results/team-manual-*/summary.json → manual_runs.csv + 화면 표.
'불성립' 판은 처음부터 기록되지 않으므로 여기 없음. 성공률은 '유효' 판만으로 계산.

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
    if sr.get('control') != 'manual':
        continue
    sr['folder'] = p.parent.name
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
    g[(name.get(r['moto_type'], r['moto_type']), r['algorithm'], r['lidar_range_m'])].append(r)
print('%-14s %-10s %6s | %4s %4s %4s | %8s' % ('상황', '알고리즘', 'LiDAR', '유효', '성공', '충돌', '속도 미달'))
for k, v in sorted(g.items(), key=str):
    ok = [r for r in v if r['manual_result'] == '유효']
    col = sum(1 for r in ok if str(r['collision']).lower() == 'true')
    slow = sum(1 for r in v if r['manual_result'] == '속도 미달')
    print('%-14s %-10s %6s | %4d %4d %4d | %8d' % (k[0], k[1], k[2], len(ok), len(ok) - col, col, slow))
print('(성공 = 유효 판 중 우리 차가 부딪히지 않음) →', out)
