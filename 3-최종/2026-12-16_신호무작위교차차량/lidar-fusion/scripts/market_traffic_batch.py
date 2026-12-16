"""마트 T자 교차로부터 시작하는 반복 검증 실행기(무작위 교차 차량 15회 + 기본값 비교 1회).

실행(lidar-fusion 폴더): CARLA_ROOT=~/carla/CARLA_0.9.15 .venv-carla/bin/python -B scripts/market_traffic_batch.py --out ../검증
- 각 회차는 scripts/market_signal_trial.py(교차로·보행자 구간 생략, 마트 신호 구간부터 지하 주차까지)를 실행한다.
- 신호 위반 차량은 15회 중 6회(고정 시드 'market-batch-20261216'으로 고른 회차)에 넣는다.
- 마지막 '기본값' 회차는 무작위 차량 없이 기존 고정 교차 차량 1대로 실행한다(비교·회귀 확인).
- CARLA 서버가 꺼지면 다시 켜고(prepare-signal 포함) 그 회차를 한 번 더 실행한다.
"""
import argparse
import gzip
import json
import os
import random
import shutil
import signal
import socket
import subprocess
import time
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
NVIDIA = dict(__NV_PRIME_RENDER_OFFLOAD='1', __VK_LAYER_NV_optimus='NVIDIA_only',
              VK_ICD_FILENAMES='/usr/share/vulkan/icd.d/nvidia_icd.json')


def port_open():
    with socket.socket() as s:
        s.settimeout(1.)
        return s.connect_ex(('127.0.0.1', 2000)) == 0


def server_ready():
    if not port_open():
        return False, '포트 닫힘'
    try:
        import carla
        client = carla.Client('127.0.0.1', 2000)
        client.set_timeout(8.)
        world = client.get_world()
        busy = [a.type_id for a in world.get_actors() if a.type_id.startswith(('vehicle.', 'walker.', 'sensor.'))]
        if world.get_settings().synchronous_mode or busy:
            return False, f'이전 판 잔류(동기 모드 {world.get_settings().synchronous_mode}, 객체 {len(busy)})'
        return True, 'ok'
    except Exception as error:
        return False, f'응답 없음: {error}'


def restart_server(log_dir, note):
    log = (log_dir / f'carla_server_{time.strftime("%H%M%S")}.log').open('w')
    log.write(f'다시 켜는 이유: {note}\n')
    log.flush()
    subprocess.run(['pkill', '-f', 'CarlaUE4-Linux-Shipping'], check=False)
    for _ in range(30):
        if not port_open():
            break
        time.sleep(1)
    time.sleep(3)
    subprocess.Popen(['bash', 'run_deck.sh', 'server'], cwd=HERE, env=dict(os.environ, **NVIDIA),
                     stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    for _ in range(90):
        time.sleep(2)
        if port_open():
            break
    time.sleep(10)
    prep = subprocess.run(['bash', 'run_deck.sh', 'prepare-signal'], cwd=HERE, env=os.environ.copy(),
                          stdout=log, stderr=subprocess.STDOUT, timeout=600)
    log.write(f'\nprepare-signal 종료 코드 {prep.returncode}\n')
    log.close()
    return prep.returncode == 0


def run_one(name, seed, runner, log_path, timeout_s):
    env = dict(os.environ, OPENBLAS_NUM_THREADS='1', DECK_LAYOUT='narrow',
               PYTHONPATH=f'{HERE}/scripts:{HERE}/truck-team/scripts')
    env.pop('MARKET_TRAFFIC_SEED', None)
    env.pop('MARKET_TRAFFIC_RUNNER', None)
    if seed is not None:
        env.update(MARKET_TRAFFIC_SEED=str(seed), MARKET_TRAFFIC_RUNNER='1' if runner else '0')
    result_dir = f'market-{time.strftime("%H%M%S")}-{name}'
    start = time.monotonic()
    with log_path.open('w') as log:
        process = subprocess.Popen([str(HERE / '.venv-carla/bin/python'), '-B', '-u', 'scripts/market_signal_trial.py',
                                    '--output', f'results/{result_dir}'],
                                   cwd=HERE, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            code = process.wait(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            code = 'timeout'
    return code, round(time.monotonic() - start, 1), result_dir


def gzip_copy(source, target):
    with source.open('rb') as src, gzip.open(target, 'wb') as dst:
        shutil.copyfileobj(src, dst)


def keep(result_dir, target):
    target.mkdir(parents=True, exist_ok=True)
    root = HERE / 'results' / result_dir
    if (root / 'summary.json').exists():
        shutil.copy2(root / 'summary.json', target / 'summary.json')
    auto = root / 'parking' / 'auto'
    if (auto / 'summary.json').exists():
        shutil.copy2(auto / 'summary.json', target / 'parking_summary.json')
    for name in ('market_ticks.csv', 'market_vehicles.csv', 'frames.csv'):
        if (auto / name).exists():
            gzip_copy(auto / name, target / (('parking_' if name == 'frames.csv' else '') + name + '.gz'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--trials', type=int, default=15)
    parser.add_argument('--first', type=int, default=1)
    parser.add_argument('--no-baseline', action='store_true')
    parser.add_argument('--timeout', type=int, default=420)
    args = parser.parse_args()
    out = args.out.resolve()
    (out / '실행기록').mkdir(parents=True, exist_ok=True)
    (out / '회차별').mkdir(parents=True, exist_ok=True)
    runners = sorted(random.Random('market-batch-20261216').sample(range(1, args.trials + 1), round(args.trials*.4)))
    index_path = out / 'batch.json'
    index = json.loads(index_path.read_text()) if index_path.exists() else dict(
        purpose='마트 신호 대기~지하 주차 구간 반복 검증(마트 T자 교차로부터 시작): 교차 도로 양쪽 무작위 차량 15회 + 기본값 1회',
        code='3-최종/2026-12-15_통합장면/lidar-fusion(12/16 13:38 커밋 9d590ad) + 교차 도로 무작위 차량 선택 옵션',
        command='MARKET_TRAFFIC_SEED=<시드> MARKET_TRAFFIC_RUNNER=<0/1> DECK_LAYOUT=narrow '
                '.venv-carla/bin/python -B -u scripts/market_signal_trial.py --output results/<폴더>',
        runner_trials=runners, trials=[], server_restarts=[])
    plan = [(k, k, k in runners) for k in range(args.first, args.trials + 1)]
    if not args.no_baseline:
        plan.append(('기본값', None, False))
    for label, seed, runner in plan:
        name = f'{label:02d}' if isinstance(label, int) else label
        for attempt in (1, 2):
            ok, why = server_ready()
            if not ok:
                print(f'[{label}] 서버 다시 켜기: {why}', flush=True)
                restarted = restart_server(out / '실행기록', why)
                index['server_restarts'].append(dict(before=label, attempt=attempt, reason=why, ok=restarted,
                                                     time=time.strftime('%H:%M:%S')))
                index_path.write_text(json.dumps(index, ensure_ascii=False, indent=2))
            print(f'[{label}] 시드 {seed} 신호 위반 차량 {runner} 시도 {attempt} 시작 {time.strftime("%H:%M:%S")}', flush=True)
            code, wall, result_dir = run_one(name, seed, runner, out / '실행기록' / f'{name}_시도{attempt}.log', args.timeout)
            summary_path = HERE / 'results' / result_dir / 'summary.json'
            outcome = json.loads(summary_path.read_text()).get('outcome') if summary_path.exists() else None
            if outcome == 'error':
                outcome = None
            record = dict(label=label, seed=seed, runner=runner, attempt=attempt, exit_code=code, wall_s=wall,
                          result_dir=result_dir, outcome=outcome, finished=time.strftime('%H:%M:%S'),
                          server_crashed_during_run=code != 0 and not port_open())
            index['trials'].append(record)
            index_path.write_text(json.dumps(index, ensure_ascii=False, indent=2))
            print(f'[{label}] 종료 코드 {code} 결과 {outcome} {wall}초 {result_dir}', flush=True)
            if outcome is not None:
                keep(result_dir, out / '회차별' / (f'{name}_시드{seed}' if seed is not None else name))
                break
    print('전체 완료', flush=True)


if __name__ == '__main__':
    main()
