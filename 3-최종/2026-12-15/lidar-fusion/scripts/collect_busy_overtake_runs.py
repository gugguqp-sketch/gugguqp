"""Enter 추월 결과와 출발 요청을 그래프용 CSV로 정리한다."""
import argparse
import csv
import fcntl
import json
from pathlib import Path
import sys
from tempfile import NamedTemporaryFile


RUN_FIELDS = {
    'outcome': 'outcome',
    'input_source': 'input_source',
    'seed': 'motorcycle_pass_seed',
    'enter_s': 'enter_s',
    'planned_launch_s': 'planned_launch_s',
    'launch_s': 'motorcycle_launch_s',
    'observed_s': 'motorcycle_observed_after_enter_s',
    'risk_s': 'motorcycle_risk_after_enter_s',
    'bike_risk_during_brake_s': 'motorcycle_brake_s',
    'pass_s': 'bike_pass_ego_s',
    'initial_kmh': 'motorcycle_initial_kmh',
    'target_kmh': 'motorcycle_target_kmh',
    'peak_kmh': 'motorcycle_peak_kmh',
    'target_side_gap_m': 'motorcycle_target_gap_m',
    'gap_at_pass_m': 'motorcycle_gap_at_pass_m',
    'minimum_bike_ego_gap_m': 'motorcycle_min_gap_after_enter_m',
    'minimum_ego_gap_m': 'min_body_gap_m',
    'minimum_background_gap_m': 'minimum_background_gap_m',
    'duration_s': 'duration_s',
}
EXTRA_FIELDS = ('launch_delay_s', 'launch_to_observation_s', 'collision_events', 'request_count',
                'blocked_request_count', 'cancelled_request_count', 'summary_path')
REQUEST_FIELDS = ('run_id', 'request_number', 'enter_s', 'status', 'accepted',
                  'planned_launch_s', 'actual_launch_s', 'reason', 'run_outcome')


def time_between(later, earlier):
    if later is None or earlier is None:
        return None
    return round(later - earlier, 6)


def write_csv(path, fields, rows):
    output = NamedTemporaryFile(mode='w', newline='', encoding='utf-8-sig',
                                dir=path.parent, prefix='.' + path.name + '-', delete=False)
    temporary_path = Path(output.name)
    try:
        with output:
            writer = csv.DictWriter(output, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
        temporary_path.replace(path)
    finally:
        temporary_path.unlink(missing_ok=True)


def collect(results_dir):
    results_dir = Path(results_dir)
    results_dir.mkdir(parents=True, exist_ok=True)
    with (results_dir / '.overtake-csv.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        runs, requests = [], []
        for path in sorted(results_dir.glob('*/summary.json')):
            try:
                data = json.loads(path.read_text(encoding='utf-8'))
            except (OSError, ValueError) as error:
                print(f'읽지 못한 회차 {path}: {error}', file=sys.stderr)
                continue
            if not isinstance(data, dict) or data.get('snow'):
                continue
            if not data.get('enter_overtake') and not path.parent.name.startswith('demo-busy-enter-'):
                continue
            attempts = data.get('launch_requests') or []
            run_id = path.parent.name
            row = {name: data.get(key) for name, key in RUN_FIELDS.items()}
            row.update(
                run_id=run_id,
                launch_delay_s=time_between(row['launch_s'], row['enter_s']),
                launch_to_observation_s=time_between(row['observed_s'], row['launch_s']),
                collision_events=len(data.get('collisions', [])),
                request_count=len(attempts) if 'launch_requests' in data else None,
                blocked_request_count=sum(not attempt['accepted'] for attempt in attempts)
                if 'launch_requests' in data else None,
                cancelled_request_count=sum(bool(attempt.get('cancel_reason')) for attempt in attempts)
                if 'launch_requests' in data else None,
                summary_path=str(path.relative_to(results_dir)),
            )
            runs.append(row)
            for number, attempt in enumerate(attempts, 1):
                accepted = attempt['accepted']
                current = accepted and number == len(attempts) and attempt['enter_s'] == row['enter_s']
                cancelled = attempt.get('cancel_reason')
                launch = row['launch_s'] if current and not cancelled else None
                status = ('blocked' if not accepted else 'cancelled' if cancelled else
                          'launched' if launch is not None else 'scheduled')
                requests.append(dict(
                    run_id=run_id, request_number=number, enter_s=attempt['enter_s'], accepted=accepted,
                    status=status, planned_launch_s=attempt.get('planned_launch_s',
                                                                 row['planned_launch_s'] if current else None),
                    actual_launch_s=launch, reason=cancelled or attempt.get('block_reason'),
                    run_outcome=row['outcome'],
                ))

        write_csv(results_dir / 'overtake_runs.csv', ('run_id', *RUN_FIELDS, *EXTRA_FIELDS), runs)
        write_csv(results_dir / 'overtake_launch_requests.csv', REQUEST_FIELDS, requests)
    return len(runs), len(requests)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results', type=Path, nargs='?', default=Path('results'))
    args = parser.parse_args()
    runs, requests = collect(args.results)
    print(f'Enter 추월 회차 {runs}개 · 출발 요청 {requests}개 → {args.results}')
