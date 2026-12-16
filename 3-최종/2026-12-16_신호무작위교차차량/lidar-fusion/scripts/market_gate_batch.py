"""마트 T자 교차로 신호 구간 ~ 차단봉 통과까지만(주차 생략) 반복 실행. 앞차 없음(MARKET_NO_LEAD=1).

실행(lidar-fusion 폴더):
  CARLA_ROOT=~/carla/CARLA_0.9.15 .venv-carla/bin/python -B scripts/market_gate_batch.py --out ../검증_앞차없음_물체추적 --track 1 --real-time
  --track 0 이면 기존 교차 차량 판단(TrafficFlow), 1 이면 물체별 추적(market_cross_tracker.py)
기본 시드 1·2·3·15(2·3은 신호 위반 차량 포함): 앞차가 있을 때 녹색 뒤에도 교차 차량이 우리 경로를 지났던 회차.
평가: .venv-carla/bin/python -B scripts/evaluate_cross_tracker.py ../검증_앞차없음_물체추적
      .venv-carla/bin/python -B scripts/analyze_market_traffic.py ../검증_앞차없음_물체추적
"""
import argparse
import gzip
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'scripts'))
import market_traffic_batch as mb  # noqa: E402



def run(seed, runner, log_path, track, real_time):
    env = dict(os.environ, OPENBLAS_NUM_THREADS='1', DECK_LAYOUT='narrow', PYTHONPATH=f'{HERE}/scripts:{HERE}/truck-team/scripts',
               MARKET_NO_LEAD='1', MARKET_CROSS_TRACK=str(track), MARKET_STOP_AFTER_GATE='1',
               MARKET_TRAFFIC_SEED=str(seed), MARKET_TRAFFIC_RUNNER='1' if runner else '0')
    result_dir = f'gate-{time.strftime("%H%M%S")}-{seed:02d}'
    start = time.monotonic()
    with log_path.open('w') as log:
        process = subprocess.Popen([str(HERE / '.venv-carla/bin/python'), '-B', '-u', 'scripts/market_signal_trial.py',
                                    '--output', f'results/{result_dir}'] + (['--real-time'] if real_time else []),
                                   cwd=HERE, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            code = process.wait(timeout=300)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            code = 'timeout'
    return code, round(time.monotonic() - start, 1), result_dir


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--track', type=int, choices=(0, 1), default=1)
    parser.add_argument('--seeds', default='1,2,3,15')
    parser.add_argument('--runner-seeds', default='2,3')
    parser.add_argument('--real-time', action='store_true')
    args = parser.parse_args()
    OUT = args.out.resolve()
    runners = {int(s) for s in args.runner_seeds.split(',') if s}
    (OUT / '실행기록').mkdir(parents=True, exist_ok=True)
    rows = []
    for seed in [int(s) for s in args.seeds.split(',')]:
        runner = seed in runners
        for attempt in (1, 2):
            ok, note = mb.server_ready()
            if not ok:
                print(f'시드 {seed}: 서버 다시 켬 ({note})', flush=True)
                mb.restart_server(OUT / '실행기록', note)
            code, wall, result_dir = run(seed, runner, OUT / '실행기록' / f'{seed:02d}_시도{attempt}.log', args.track, args.real_time)
            summary_path = HERE / 'results' / result_dir / 'summary.json'
            outcome = json.loads(summary_path.read_text()).get('outcome') if summary_path.exists() else None
            auto = HERE / 'results' / result_dir / 'parking' / 'auto'
            finished = (auto / 'summary.json').exists()
            rows.append(dict(label=seed, seed=seed, runner=runner, attempt=attempt, exit_code=code, wall_s=wall,
                             result_dir=result_dir, outcome=outcome if outcome != 'error' or not finished else 'gate_passed?',
                             server_crashed=not mb.port_open()))
            print(json.dumps(rows[-1], ensure_ascii=False), flush=True)
            target = OUT / '회차별' / f'{seed:02d}_시드{seed}'
            mb.keep(result_dir, target)
            if (auto / 'cross_tracks.csv').exists():
                mb.gzip_copy(auto / 'cross_tracks.csv', target / 'cross_tracks.csv.gz')
            (OUT / 'batch.json').write_text(json.dumps(dict(
                purpose=f'앞차 없음, 교차 차량 판단 {"물체별 추적(MARKET_CROSS_TRACK=1)" if args.track else "기존 TrafficFlow"}, '
                        f'마트 T자 교차로 신호 구간~차단봉 통과까지(주차 생략), 시드 {args.seeds}',
                command=f'MARKET_NO_LEAD=1 MARKET_CROSS_TRACK={args.track} MARKET_STOP_AFTER_GATE=1 MARKET_TRAFFIC_SEED=<시드> '
                        'MARKET_TRAFFIC_RUNNER=<0/1> DECK_LAYOUT=narrow .venv-carla/bin/python -B -u '
                        'scripts/market_signal_trial.py --output results/<폴더>' + (' --real-time' if args.real_time else ''),
                trials=rows), ensure_ascii=False, indent=2))
            if finished and not rows[-1]['server_crashed']:
                break
    print('끝', flush=True)


if __name__ == '__main__':
    main()
