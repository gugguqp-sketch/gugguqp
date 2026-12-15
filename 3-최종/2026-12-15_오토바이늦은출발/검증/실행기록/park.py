"""늦은 출발 비교 실행기. 사용: late.py 이름 space_frame [KEY=VAL ...]"""
import json, os, subprocess, sys, time
from pathlib import Path
ROOT = Path('<경로>/gugguqp/3-최종/2026-12-15_오토바이늦은출발/lidar-fusion')
OUT = Path('<작업폴더>/density')
PY = os.path.expanduser('<경로>/다운로드/team-final/autonomous-driving-sim/.venv-carla/bin/python')
name, frame = sys.argv[1], int(sys.argv[2])
extra = dict(kv.split('=', 1) for kv in sys.argv[3:])
env = dict(os.environ, CARLA_ROOT='<경로>/carla', DISPLAY=':0', DEMO_SIM_HZ='20', VALIDATION_PYTHON=PY, REAR_BIKE='0', DECK_LAYOUT='narrow',
           DEMO_PYTHON=str(OUT / extra.pop('WRAP', 'record_python.sh')),
           VALIDATION_CASE=json.dumps({'space_frame': frame, 'run': False, 'walker_x_trigger': None}), **extra)
before = set((ROOT / 'results').glob('demo-cross-truck-parking-2*'))
start = time.time()
with (OUT / f'park_{name}.log').open('w') as log:
    proc = subprocess.run(['bash', 'run_deck.sh', 'demo-cross-truck-parking', 'hybrid', '72', '7'], cwd=ROOT, env=env,
                          stdout=log, stderr=subprocess.STDOUT, timeout=900)
new = sorted(set((ROOT / 'results').glob('demo-cross-truck-parking-2*')) - before)
folder = new[-1] if new else None
s = json.loads((folder / 'summary.json').read_text()) if folder and (folder / 'summary.json').exists() else {}
r = json.loads((folder / 'reaction-timeline.json').read_text()) if folder and (folder / 'reaction-timeline.json').exists() else []
brake = next((e.get('brake_at') for e in r if isinstance(e, dict)), None) if isinstance(r, list) else None
row = dict(name=name, space=s.get('enter_s'), outcome=s.get('outcome'), inter=s.get('intersection_outcome'),
           collisions=[c.get('other') for c in s.get('collisions', [])], near=s.get('near_miss'),
           min_gap=round(s['min_body_gap_m'], 3) if s.get('min_body_gap_m') is not None else None,
           park=(s.get('parking') or {}).get('verified'), total=s.get('total_duration_s'), brake=brake, obs=(s.get('motorcycle_observed') or {}).get('sim_s'), folder=folder.name if folder else None,
           exit=proc.returncode, wall=round(time.time() - start, 1))
with (OUT / 'park_runs.jsonl').open('a') as f:
    print(json.dumps(row, ensure_ascii=False), file=f)
print(json.dumps(row, ensure_ascii=False), flush=True)
