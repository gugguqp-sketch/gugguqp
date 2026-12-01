#!/usr/bin/env python3
"""3회 절차 점검의 CSV 검증·비교. CARLA 서버에 연결하지 않는다."""
import argparse
import csv
import json
import math
from pathlib import Path


def measure(rows, summary):
    if len(rows) != summary['sample_count'] or not rows:
        raise ValueError('CSV 행 수 불일치/누락')
    numeric = ['sim_time_s', 'trial_sim_s', 'wall_elapsed_s', 'x_m', 'y_m', 'z_m',
               'speed_m_s', 'distance_from_start_m', 'throttle', 'brake', 'steer']
    if not all(math.isfinite(float(row[k])) for row in rows for k in numeric):
        raise ValueError('유효하지 않은 숫자')
    for key in ['frame', 'sim_time_s', 'trial_sim_s', 'wall_elapsed_s']:
        if not all(float(b[key]) > float(a[key]) for a, b in zip(rows, rows[1:])):
            raise ValueError('시간/프레임 증가 오류: '+key)
    if not all(float(row['speed_m_s']) >= 0 and 0 <= float(row['throttle']) <= 1
               and 0 <= float(row['brake']) <= 1 and -1 <= float(row['steer']) <= 1 for row in rows):
        raise ValueError('속도 또는 제어값 범위 오류')
    indices = {}
    for event in ['drive_command', 'brake_command', 'stop_confirmed']:
        hits = [i for i, row in enumerate(rows) if row['event'] == event]
        if len(hits) != 1:
            raise ValueError('이벤트 누락/중복: '+event)
        indices[event] = hits[0]
    drive, brake, stop = (indices[k] for k in ['drive_command', 'brake_command', 'stop_confirmed'])
    if not drive < brake < stop or stop != len(rows)-1:
        raise ValueError('이벤트 순서 오류')
    start = stop
    limit = summary['config']['stopped_speed_m_s']
    if float(rows[stop]['speed_m_s']) > limit:
        raise ValueError('정지 판정 속도 초과')
    while start > brake and float(rows[start-1]['speed_m_s']) <= limit:
        start -= 1
    hold = float(rows[stop]['sim_time_s']) - float(rows[start]['sim_time_s'])
    if hold < summary['config']['stopped_hold_sim_s']:
        raise ValueError('정지 유지 1초 미달')
    if not math.isclose(hold, summary['stopped_hold_sim_s'], abs_tol=1e-8):
        raise ValueError('정지 시간 요약 불일치')
    for field, column in [('max_speed_m_s', 'speed_m_s'), ('max_distance_from_start_m', 'distance_from_start_m')]:
        if not math.isclose(max(float(row[column]) for row in rows), summary[field], abs_tol=1e-8):
            raise ValueError('요약 불일치: '+field)
    distance = sum(math.hypot(float(b['x_m'])-float(a['x_m']), float(b['y_m'])-float(a['y_m']))
                   for a, b in zip(rows[brake:start], rows[brake+1:start+1]))
    return dict(samples=len(rows), trial_sim_s=summary['trial_sim_duration_s'],
                trial_wall_s=summary['trial_wall_duration_s'],
                program_wall_s=summary['program_wall_duration_s'],
                brake_to_low_speed_sim_s=float(rows[start]['sim_time_s'])-float(rows[brake]['sim_time_s']),
                brake_to_low_speed_wall_s=float(rows[start]['wall_elapsed_s'])-float(rows[brake]['wall_elapsed_s']),
                brake_to_confirmed_stop_sim_s=float(rows[stop]['sim_time_s'])-float(rows[brake]['sim_time_s']),
                sampled_stopping_distance_xy_m=distance, stopped_hold_sim_s=hold,
                brake_speed_m_s=float(rows[brake]['speed_m_s']),
                max_speed_m_s=summary['max_speed_m_s'],
                max_distance_from_start_m=summary['max_distance_from_start_m'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batch', type=Path, required=True)
    args = parser.parse_args()
    outputs = [args.batch/name for name in ['comparison.json', 'comparison.csv', 'comparison.md']]
    if any(p.exists() for p in outputs):
        raise FileExistsError('비교 결과가 이미 있어 덮어쓰지 않음')
    summaries, conditions, results = [], [], []
    for number in range(1, 4):
        folder = args.batch / f'run-{number:02d}'
        summary = json.loads((folder/'summary.json').read_text())
        condition = json.loads((folder/'conditions.json').read_text())
        with (folder/'telemetry.csv').open() as f:
            rows = list(csv.DictReader(f))
        exit_code = int((args.batch/f'run-{number:02d}.exit-code.txt').read_text().strip())
        if summary['errors'] or exit_code != 0 or summary['status'] != '성공':
            raise ValueError(f'{folder.name} 실패: 원본 로그 확인 필요')
        if not all(summary[k] for k in ['vehicle_destroy_return', 'vehicle_absent_after_cleanup',
                    'world_settings_unchanged', 'baseline_actors_preserved', 'spectator_restored']):
            raise ValueError(f'{folder.name} 정리/설정 확인 오류')
        if summary['vehicles_after']:
            raise ValueError('시험 차량 잔존')
        if summary['cleanup_checked_frame'] <= summary['cleanup_before_frame']:
            raise ValueError('새 상태로 정리 확인하지 못함')
        item = dict(run=folder.name, completed=True, exit_code=exit_code,
                    errors=len(summary['errors']), cleanup_status=summary['cleanup_status'])
        item.update(measure(rows, summary))
        results.append(item); summaries.append(summary); conditions.append(condition)
    equality = dict(configured_conditions_match=all(c == conditions[0] for c in conditions),
                    vehicle_attributes_match=all(s['vehicle_attributes'] == summaries[0]['vehicle_attributes'] for s in summaries),
                    recorded_physics_scalars_match=all(s['vehicle_physics_scalars'] == summaries[0]['vehicle_physics_scalars']
                        and s['wheel_physics_scalars'] == summaries[0]['wheel_physics_scalars'] for s in summaries),
                    weather_unchanged=all(s['weather_after'] == c['weather'] for s, c in zip(summaries, conditions)),
                    baseline_actor_ids_match=all(s['actor_ids_before'] == summaries[0]['actor_ids_before'] for s in summaries),
                    all_initial_speeds_below_limit=all(s['drive_initial_speed_m_s'] <= s['config']['stopped_speed_m_s'] for s in summaries))
    if not all(equality.values()):
        raise ValueError('조건 비교 실패: '+json.dumps(equality, ensure_ascii=False))
    initial_deltas = [{k:s['drive_initial_pose'][k]-summaries[0]['drive_initial_pose'][k]
                       for k in s['drive_initial_pose']} for s in summaries]
    report = dict(purpose='3회 실행 절차 확인; 통계적 성능/완전한 결정성 증명 아님',
                  equality=equality, drive_initial_pose_delta_from_run_01=initial_deltas,
                  initial_speeds_m_s=[s['drive_initial_speed_m_s'] for s in summaries],
                  results=results, collision='미측정', fps='미측정',
                  server_shutdown='시험하지 않음; 기존 Vulkan 종료 SIGSEGV 미해결')
    with outputs[0].open('x', encoding='utf-8') as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    with outputs[1].open('x', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=list(results[0]))
        writer.writeheader(); writer.writerows(results)
    with outputs[2].open('x', encoding='utf-8') as f:
        f.write('# 차량 1대 3회 실행 절차 점검\n\n')
        f.write('완전한 결정성이나 통계적 성능을 증명하는 시험이 아닙니다.\n\n')
        f.write('|회차|완료|측정 시뮬레이션 s|측정 실제 s|제동→저속 s(시뮬레이션)|표본 기반 정지 거리 m|오류|\n|---|---|---:|---:|---:|---:|---:|\n')
        for r in results:
            f.write(f"|{r['run']}|성공|{r['trial_sim_s']:.4f}|{r['trial_wall_s']:.4f}|{r['brake_to_low_speed_sim_s']:.4f}|{r['sampled_stopping_distance_xy_m']:.4f}|{r['errors']}|\n")
        f.write('\n정지 거리는 제동 행부터 지속 저속 구간(0.1m/s 이하)의 시작까지 CSV의 XY 좌표 간 거리를 합한 값입니다. 표본 사이 움직임과 명령 전달 지연이 포함된 측정 한계가 있습니다.\n\n')
        f.write('정지 판정에는 저속 상태 1초 유지가 추가로 필요합니다. 실제 시간과 시뮬레이션 시간, 프로그램 전체 시간은 CSV에서 별도 열입니다.\n\n')
        f.write('비동기/가변 시간 간격을 유지했습니다. 설정된 조건의 일치와 전체 물리 상태의 동일성은 다릅니다. 서버 절대 시간·신호등 상태는 초기화하지 않았습니다.\n\n')
        f.write('충돌/FPS 미측정. 서버 종료를 시험하지 않았고 기존 Vulkan 종료 오류는 미해결입니다.\n\n')
        f.write('```json\n'+json.dumps(report, ensure_ascii=False, indent=2)+'\n```\n')
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
