"""v29 전체 주행을 그대로 돌리되, 시험 오토바이 M 의 끼어들기만 시드마다 무작위로 바꾼다.

  bash run_demo.sh prepare-signal 을 먼저 한 상태에서 (프로젝트 폴더):
  .venv-carla/bin/python -B scripts/yongam_random_m_trial.py                    단계도 시드도 무작위로 1회
  .venv-carla/bin/python -B scripts/yongam_random_m_trial.py --level 3          매우 공격적 단계, 시드 무작위
  .venv-carla/bin/python -B scripts/yongam_random_m_trial.py --seed 7 --level 2 같은 조건 다시 재현
  .venv-carla/bin/python -B scripts/yongam_random_m_trial.py --runs 5           5회 연속 (매번 새 시드)
  .venv-carla/bin/python -B scripts/yongam_random_m_trial.py --dry-run --runs 5 CARLA 없이 뽑힌 조건만 보기

결과: results/team-signal-randomM-<시각>-L<단계>-s<시드>/ (기존 v29 결과 파일 + scenario-config.json + M_random_report.json)
      results/random-m-summary-v2.csv 에 1줄씩 추가 (11-07 판은 random-m-summary.csv)
A 판단 코드·입력은 바꾸지 않는다. 바뀌는 것은 M 의 대기 거리·추가 대기·비켜나는 거리·폭·복귀 위치·속도·가속 페달뿐이다.
"""
import argparse
import csv
import json
import time
from pathlib import Path

import yongam_random_child as rc

import yongam_random_motorcycle as rm

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / 'configs/yongam/complete-signal-v29.json'


def pick(cfg, level_arg, seed):
    rng = rm.new_rng(seed)
    level = rng.choice([1, 2, 3]) if level_arg == 'random' else int(level_arg)
    params = rm.sample(cfg, level, rng)
    return params, rm.apply(cfg, params, seed)


def describe(params):
    p = params
    return ('단계 %d(%s) | 출발 전 대기거리 %.1f m, 추가 대기 %.2f s | 비켜나기 %.1f m, 폭 x=%.2f | 복귀 y %.1f -> %.1f | '
            '순항 %.1f m/s(%.0f km/h), 비켜날 때 %.1f m/s, 페달 %.2f | 계획 횡가속도 v29 대비 %.2f배') % (
        p['level'], p['level_name'], p['standoff_m'], p['launch_delay_s'], p['shift_length_m'], p['pass_x'],
        p['return_start_y'], p['return_start_y'] - p['return_span_m'], p['cruise_m_s'], p['cruise_m_s'] * 3.6,
        p['shift_m_s'], p['throttle'], p['planned']['ratio'])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--level', default='random', choices=('1', '2', '3', 'random'))
    ap.add_argument('--seed', type=int, default=None, help='같은 시드 + 같은 단계 = 같은 M 조건')
    ap.add_argument('--runs', type=int, default=1)
    ap.add_argument('--config', type=Path, default=BASE)
    ap.add_argument('--dry-run', action='store_true', help='CARLA 를 쓰지 않고 뽑힌 조건만 출력')
    ap.add_argument('--crash-only', action='store_true', help='부딪혔을 때만 실패. 0.5 m 간격·경로 오차·완주 뒤 확인 같은 다른 기준은 기록만')
    rc.add_args(ap)
    args = ap.parse_args()
    cfg = json.loads(args.config.read_text())
    seed0 = args.seed if args.seed is not None else int(time.time()) % 100000
    fails = 0
    for k in range(args.runs):
        seed = seed0 + k
        params, cfg_used = pick(cfg, args.level, seed)
        cfg_used['crash_only'] = bool(args.crash_only)
        cfg_used = rc.maybe_apply(cfg_used, args, seed)
        print('== %d/%d 시드 %d: %s' % (k + 1, args.runs, seed, describe(params)), flush=True)
        if args.dry_run:
            continue
        from yongam_complete_trial import run
        tag = time.strftime('%Y%m%d-%H%M%S')
        out = ROOT / 'results' / ('team-signal-randomM-%s-L%d-s%d' % (tag, params['level'], seed))
        cfg_dir = ROOT / 'results' / 'random-m-configs'
        cfg_dir.mkdir(parents=True, exist_ok=True)
        cfg_path = cfg_dir / (out.name + '.json')
        cfg_path.write_text(json.dumps(cfg_used, ensure_ascii=False, indent=2))
        code = run(out, cfg_path)
        status = '실패' if code else '성공'
        try:
            summary = json.loads((out / 'summary.json').read_text())
            status = summary.get('status', status)
        except Exception:
            summary = {}
        measured = {}
        try:
            measured = rm.measure(out / 'vehicles.csv')
            measured['runtime'] = summary.get('M_random_runtime')
        except Exception as e:
            measured = dict(error=repr(e))
        rm.write_report(out, cfg_used, measured, status)
        line = dict(result=out.name, status=status, seed=seed, level=params['level'], standoff_m=round(params['standoff_m'], 2),
                    launch_delay_s=round(params['launch_delay_s'], 2), shift_length_m=round(params['shift_length_m'], 2),
                    pass_x=round(params['pass_x'], 2), return_start_y=round(params['return_start_y'], 2),
                    return_end_y=round(params['return_start_y'] - params['return_span_m'], 2), cruise_m_s=round(params['cruise_m_s'], 2),
                    throttle=round(params['throttle'], 2), planned_ratio=round(params['planned']['ratio'], 3))
        rt = summary.get('M_random_runtime') or {}
        wr_ = cfg_used.get('walker_random') or {}
        if wr_:   # 무작위 어린이를 쓴 주행만 어린이 칸 추가 (기존 요약 파일 칸 수 유지)
            line.update(child_seed=wr_.get('seed'), child_hide_car=wr_.get('hide_car'), child_trigger_gap_m=wr_.get('trigger_gap_m'), child_skipped=summary.get('walker_random_skipped_s') is not None)
        line['planned_clearance_m'] = round(rt['planned_clearance_m'], 3) if 'planned_clearance_m' in rt else None
        line['clearance_ok'] = rt.get('clearance_ok')
        line['plan_adjusted'] = rt.get('adjusted')
        line['M_blocked_wait'] = 'M_random_blocked_s' in summary
        # 실패 구분: 출발 계획 간격 부족·추월 공간 막힘이면 '시험 연출' 쪽 원인일 가능성이 큼
        line['note'] = ('M 연출 문제 가능(계획 간격 부족)' if status == '실패' and (rt.get('clearance_ok') is False or line['M_blocked_wait'])
                        else 'A 판단 확인 필요' if status == '실패' else '')
        for key in ('peak_speed_km_h', 'max_long_acc_m_s2', 'max_yaw_rate_deg_s', 'max_lat_acc_m_s2', 'max_jerk_m_s3',
                    'cut_back_y', 'min_A_M_body_gap_m', 'A_turn_guard_stopped'):
            v = measured.get(key)
            line[key] = round(v, 3) if isinstance(v, float) else v
        summary_csv = ROOT / 'results' / 'random-m-summary-v2.csv'   # 11-09 칸 추가로 새 파일
        if wr_:
            summary_csv = summary_csv.with_name(summary_csv.stem + '-child.csv')
        new = not summary_csv.exists()
        with summary_csv.open('a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(line))
            if new:
                w.writeheader()
            w.writerow(line)
        print('== 결과: %s | 최고 %.0f km/h, 최대 횡가속도 %.1f m/s2, 요레이트 %.0f deg/s, A-M 최소 간격 %s m, A 회전 정지 %s' % (
            status, measured.get('peak_speed_km_h', float('nan')), measured.get('max_lat_acc_m_s2', float('nan')),
            measured.get('max_yaw_rate_deg_s', float('nan')),
            '%.2f' % measured['min_A_M_body_gap_m'] if 'min_A_M_body_gap_m' in measured else '-',
            measured.get('A_turn_guard_stopped')), flush=True)
        if status == '실패':
            fails += 1
        if k + 1 < args.runs:
            time.sleep(3)
    return 1 if fails else 0


if __name__ == '__main__':
    raise SystemExit(main())
