"""같은 용암 교차로에서 속도·출발 시점·LiDAR 회전수를 바꿔 부분 주행을 기록한다."""
import argparse
import csv
from itertools import product
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def collected(batch):
    for path in sorted(batch.glob('*/result.json')):
        yield json.loads(path.read_text())


def save_csv(batch):
    rows = list(collected(batch))
    if rows:
        with (batch/'trials.csv').open('w', newline='', encoding='utf-8-sig') as out:
            writer = csv.DictWriter(out, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


def attempt(case, destination, environment):
    before = set(Path('results').glob('demo-cross-truck-*'))
    timed_env = dict(environment, TRUCK_BIKE_KMH=str(case['target_kmh']),
                     TRUCK_LIDAR_HZ=str(case['rotation_hz']),
                     LIDAR_PPS=str(case['points_per_second']),
                     TRUCK_LIDAR_SCAN_OFFSET=str(case.get('scan_offset_deg',0)),
                     VALIDATION_CASE=json.dumps(case))
    with (destination/'carla.log').open('w') as log:
        process = subprocess.run(['bash', 'run_demo.sh', 'demo-cross-truck', case.get('weather', 'hybrid'), '72', '7'],
                                 stdout=log, stderr=subprocess.STDOUT, env=timed_env)
    created = set(Path('results').glob('demo-cross-truck-*')) - before
    if len(created) > 1:
        raise RuntimeError('같은 시간에 다른 CARLA 장면이 실행됐습니다')
    folder = next(iter(created), None)
    path = folder/'summary.json' if folder else None
    data = json.loads(path.read_text()) if path and path.exists() else {}
    if data.get('outcome') not in (None, 'error'):
        assert data['simulation_hz'] == 30
        assert data['lidar']['rotation_hz'] == case['rotation_hz']
        assert data['lidar']['points_per_second'] == case['points_per_second']
        if case.get('scan_offset_deg') is not None:
            assert data['lidar']['scan_offset_deg'] == case['scan_offset_deg']
        assert data['motorcycle_target_kmh'] == case['target_kmh']
    seen = data.get('motorcycle_observed_after_enter_s')
    launch = data.get('motorcycle_launch_s')
    brake = data.get('motorcycle_brake_s')
    result = dict(case, requested_s=round(case['space_frame']/30, 3), outcome=data.get('outcome', 'error'),
                  actual_peak_kmh=data.get('motorcycle_peak_kmh'), launch_s=launch, first_match_s=seen,
                  first_match_from_launch_s=round(seen-launch, 3) if seen is not None and launch is not None else None,
                  risk_s=data.get('motorcycle_risk_after_enter_s'), brake_s=brake,
                  seen_to_brake_s=round(brake-seen, 3) if brake is not None and seen is not None else None,
                  min_gap_m=data.get('motorcycle_min_gap_after_enter_m'), collision_count=len(data['collisions']) if data else None,
                  folder=folder.name if folder else None, exit_code=process.returncode)
    (destination/'result.json').write_text(json.dumps(result, indent=2)+'\n')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    parser.add_argument('--prepared', action='store_true', help='용암 교차로 맵이 현재 준비됨')
    parser.add_argument('--phase-speed', type=int, choices=(50,65,80),
                        help='합성 눈 없이 해당 속도에서 10 Hz 스캔 시작 방향 3가지 비교')
    args = parser.parse_args()
    os.chdir(ROOT)
    batch = args.batch.resolve()
    batch.mkdir(parents=True, exist_ok=True)
    environment = dict(os.environ, DEMO_SIM_HZ='30', PRESENTATION_TUNING='1', BIKE_CLOSE_START='1',
                       EGO_SPEED='2.45', LIDAR_CHANNELS='64',
                       VALIDATION_PYTHON=sys.executable, DEMO_PYTHON=str(ROOT/'scripts/validation_python.sh'))
    plan = [dict(case_id=f'v{speed}-t{frame}-hz{hz}', target_kmh=speed, rotation_hz=hz,
                 points_per_second=22_000*hz, space_frame=frame, walker_x_trigger=None, run=False,
                 bike_seed=7, snow_seed=72)
            for speed, frame, hz in product((50, 65, 80), (97, 123), (10, 15))]
    if args.phase_speed is not None:
        plan = [dict(case_id=f'phase-{angle:03}', target_kmh=args.phase_speed, rotation_hz=10,
                     points_per_second=220_000, space_frame=123, walker_x_trigger=None,
                     run=False, bike_seed=7, snow_seed=72, weather='clear', scan_offset_deg=angle)
                for angle in (0, 120, 240)]
    (batch/'plan.json').write_text(json.dumps(plan, indent=2)+'\n')
    if not args.prepared:
        with (batch/'prepare.log').open('w') as log:
            subprocess.run(['bash', 'run_demo.sh', 'prepare-signal'], env=environment,
                           stdout=log, stderr=subprocess.STDOUT, check=True)
    done = {row['case_id'] for row in collected(batch) if row['outcome'] != 'error' and row['exit_code'] == 0}
    for case in plan:
        if case['case_id'] in done:
            continue
        number = 1
        while (batch/f"{case['case_id']}-{number:02d}").exists():
            number += 1
        destination = batch/f"{case['case_id']}-{number:02d}"
        destination.mkdir()
        print(case['case_id'], flush=True)
        result = attempt(case, destination, environment)
        save_csv(batch)
        print(result['outcome'], result['min_gap_m'], result['folder'], flush=True)
        if result['outcome'] == 'error' or result['exit_code']:
            raise SystemExit(f'실행 오류 · {destination}/carla.log')


if __name__ == '__main__':
    main()
