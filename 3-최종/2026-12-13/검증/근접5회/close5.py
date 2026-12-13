"""근접 조건 5회 실행 스크립트. 2026-12-13/lidar-fusion 에서 DEMO_PYTHON 으로 실행한다."""
import json, os, subprocess, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2] / "lidar-fusion"  # 2026-12-13/lidar-fusion
os.chdir(ROOT)
out = Path('results/close5-1213'); out.mkdir(parents=True, exist_ok=False)
# (Space 프레임, 보행자 시작 x): 오토바이는 점점 늦게, 보행자는 점점 늦게 출발
plan = [(80,-27.0),(84,-28.5),(88,-30.0),(90,-31.5),(92,-33.0)]
cases = [dict(case_id=f'C{i:02d}', scope='full', space_frame=f, walker_x_trigger=x, run=False, bike_seed=7, snow_seed=72)
         for i,(f,x) in enumerate(plan,1)]
(out/'plan.json').write_text(json.dumps(cases, indent=2))
env = dict(os.environ, DEMO_SIM_HZ='20', VALIDATION_PYTHON=sys.executable,
           DEMO_PYTHON=str(ROOT/'scripts/validation_python.sh'), EGO_SPEED='2.45')
for case in cases:
    before = set(Path('results').glob('demo-cross-truck-parking-*'))
    env['VALIDATION_CASE'] = json.dumps(case)
    print(case, flush=True)
    with (out/(case['case_id']+'.log')).open('w') as log:
        proc = subprocess.run(['bash','run_demo.sh','demo-cross-truck-parking','hybrid','72','7'], env=env, stdout=log, stderr=subprocess.STDOUT)
    new = set(Path('results').glob('demo-cross-truck-parking-*')) - before
    folder = new.pop() if len(new) == 1 else None
    outcome = 'error'
    if folder and (folder/'summary.json').exists():
        outcome = json.loads((folder/'summary.json').read_text())['outcome']
    rec = dict(case, folder=folder.name if folder else None, exit_code=proc.returncode, outcome=outcome, extra_folders=len(new))
    with (out/'runs.jsonl').open('a') as fh: print(json.dumps(rec), file=fh)
    print(rec['folder'], outcome, flush=True)
