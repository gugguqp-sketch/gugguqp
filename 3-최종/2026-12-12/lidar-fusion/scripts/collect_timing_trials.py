"""별도 결과 폴더 하나에 실행 계획과 실제 CARLA 결과 경로를 남긴다."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def plan():
    rows = []
    def add(kind, frame, x, run=False, seed=7):
        rows.append(dict(case_id=f'T{len(rows)+1:02}', scope=kind, space_frame=frame,
                         walker_x_trigger=x, run=run, bike_seed=seed, snow_seed=72))
    add('full', 34, -21)
    add('full', 65, -24)
    for frame in (0, 20, 34, 52, 65, 78, 84, 92, 100):
        add('segment', frame, None)
    for x in (-18, -21, -24, -26):
        add('segment', 0, x)
        add('segment', 34, x, True)
    add('segment', 52, -23, False, 17)
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('batch', help='results 아래 새 폴더 이름')
    ap.add_argument('--cases', nargs='+', help='실행할 번호 예: T01 T02')
    ap.add_argument('--prepared', action='store_true', help='부분 시험 전용 용암 맵이 이미 준비됨')
    args = ap.parse_args()
    if Path(args.batch).name != args.batch or args.batch in ('', '.', '..'):
        ap.error('폴더 이름 확인')
    os.chdir(ROOT)
    out = Path('results') / args.batch
    out.mkdir(parents=True, exist_ok=False)
    cases = [c for c in plan() if not args.cases or c['case_id'] in args.cases]
    if not cases or (args.cases and len(cases) != len(set(args.cases))):
        ap.error('시험 번호 확인')
    (out/'plan.json').write_text(json.dumps(cases, indent=2))
    env = dict(os.environ, DEMO_SIM_HZ='20', VALIDATION_PYTHON=sys.executable,
               DEMO_PYTHON=str(ROOT/'scripts/validation_python.sh'), EGO_SPEED='2.45')
    if args.prepared and any(c['scope']=='full' for c in cases):
        ap.error('--prepared는 교차로 부분 시험에서만 사용합니다')
    prepared = args.prepared
    for case in cases:
        full = case['scope'] == 'full'
        if not full and not prepared:
            with (out/'prepare.log').open('w') as log:
                subprocess.run(['bash','run_demo.sh','prepare-signal'], env=env, stdout=log,
                               stderr=subprocess.STDOUT, check=True)
            prepared = True
        action = 'demo-cross-truck-parking' if full else 'demo-cross-truck'
        before = set(Path('results').glob(action+'-*'))
        env['VALIDATION_CASE'] = json.dumps(case)
        print(case, flush=True)
        with (out/(case['case_id']+'.log')).open('w') as log:
            proc = subprocess.run(['bash','run_demo.sh',action,'hybrid',str(case['snow_seed']),
                                   str(case['bike_seed'])], env=env, stdout=log, stderr=subprocess.STDOUT)
        new = set(Path('results').glob(action+'-*')) - before
        if len(new) != 1:
            raise RuntimeError(f'결과 경로 확인 필요 {new}')
        folder = new.pop()
        report = folder/'summary.json'
        outcome = json.loads(report.read_text())['outcome'] if report.exists() else 'error'
        record = dict(case, folder=folder.name, exit_code=proc.returncode, outcome=outcome)
        with (out/'runs.jsonl').open('a') as log:
            print(json.dumps(record), file=log)
        print(folder, outcome, flush=True)
        if not report.exists() or (proc.returncode and outcome not in ('near','collision','timeout')):
            raise RuntimeError(f'실행 오류 {folder}')


if __name__ == '__main__':
    main()
