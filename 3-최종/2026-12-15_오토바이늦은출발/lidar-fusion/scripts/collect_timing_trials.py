"""별도 결과 폴더 하나에 실행 계획과 실제 CARLA 결과 경로를 남긴다."""
import argparse
import json
import os
from pathlib import Path
import random
import secrets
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
    # 12/13 추가 비교군. 트럭 뒤 오토바이 입력을 달리기 시험과 동일하게 둔다.
    for x in (-18, -21, -24, -26):
        add('segment', 34, x)
    for frame in (87, 89):
        add('segment', frame, None)
    # 통합주행 T27~30. T01·02 반복 후 입력 시점을 변경한다.
    for frame, x in ((34, -21), (65, -24), (20, -18), (52, -23)):
        add('full', frame, x)
    return rows


def random_full(count, seed):
    """두 입력의 구간을 독립적으로 섞어 이른 시점과 늦은 시점을 모두 시험한다."""
    rng = random.Random(seed)
    def sample(lo, hi):
        span = hi-lo+1
        values = [rng.randrange(lo+i*span//count, lo+(i+1)*span//count) for i in range(count)]
        rng.shuffle(values)
        return values

    frames = sample(1, 100)
    triggers = sample(180, 260)
    return [dict(case_id=f'R{seed:016x}-{i:02}', scope='full', space_frame=f,
                 walker_x_trigger=-x/10, run=False, bike_seed=7, snow_seed=72)
            for i,(f,x) in enumerate(zip(frames,triggers),1)]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('batch', help='results 아래 새 폴더 이름')
    ap.add_argument('--cases', nargs='+', help='실행할 번호 예: T01 T02')
    ap.add_argument('--prepared', action='store_true', help='부분 시험 전용 용암 맵이 이미 준비됨')
    ap.add_argument('--random-full',type=int,help='무작위 통합주행 횟수 (1~81)')
    ap.add_argument('--seed', type=int, help='같은 입력 계획 재현용 난수 시드')
    ap.add_argument('--only-random', type=int, help='같은 시드와 횟수로 만든 계획 중 한 회차만 재현 (1부터)')
    args = ap.parse_args()
    if args.only_random is not None and (args.seed is None or not args.random_full or not 1 <= args.only_random <= args.random_full):
        ap.error('--only-random은 --seed 및 --random-full 범위 안의 번호가 필요합니다')
    if args.random_full is not None:
        if args.cases or args.prepared or not 1 <= args.random_full <= 81:
            ap.error('--random-full은 1~81회, --cases 및 --prepared와 함께 사용 불가')
    elif args.seed is not None:
        ap.error('--seed는 --random-full 전용')
    if Path(args.batch).name != args.batch or args.batch in ('', '.', '..'):
        ap.error('폴더 이름 확인')
    os.chdir(ROOT)
    out = Path('results') / args.batch
    out.mkdir(parents=True, exist_ok=False)
    cases = [c for c in plan() if not args.cases or c['case_id'] in args.cases]
    if args.random_full:
        seed = secrets.randbits(64) if args.seed is None else args.seed
        cases = random_full(args.random_full,seed)
        if args.only_random:
            cases = [cases[args.only_random-1]]
        (out/'seed.txt').write_text(str(seed)+'\n')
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
