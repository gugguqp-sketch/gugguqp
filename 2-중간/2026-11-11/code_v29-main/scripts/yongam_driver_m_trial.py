"""시험 오토바이 M 을 '사람 운전자 모델'로 움직여 v29 전체 주행을 돌린다 (선택 실행).

  bash run_demo.sh prepare-signal 을 먼저 한 상태에서 (프로젝트 폴더):
  .venv-carla/bin/python -B scripts/yongam_driver_m_trial.py                     성격 단계·시드 모두 무작위로 1회
  .venv-carla/bin/python -B scripts/yongam_driver_m_trial.py --level 3           매우 공격적 성격, 시드 무작위
  .venv-carla/bin/python -B scripts/yongam_driver_m_trial.py --seed 7 --level 2  같은 조건 다시 재현
  .venv-carla/bin/python -B scripts/yongam_driver_m_trial.py --runs 5            5회 연속 (매번 새 시드)
  .venv-carla/bin/python -B scripts/yongam_driver_m_trial.py --dry-run --runs 5  CARLA 없이 뽑힌 성격만 보기
  A 를 실제 자율차형(flow)으로:  --config configs/yongam/complete-signal-v29-flow.json

결과: results/team-signal-driverM-<시각>-L<단계>-s<시드>/ (기존 결과 파일 + scenario-config.json + M_driver_report.json)
      results/driver-m-summary.csv 에 1줄씩 추가
A 판단 코드·입력은 바꾸지 않는다. M 만 스스로 보고(반응 지연) 따라가기·추월·급제동을 정한다.
"""
import argparse
import csv
import json
import time
from pathlib import Path

import yongam_random_child as rc

import yongam_motorcycle_driver as md

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / 'configs/yongam/complete-signal-v29.json'
KEYS = ('reaction_s', 'cruise_m_s', 'approach_m_s', 'accept_clearance_m', 'return_gap_m', 'wait_gap_m', 'lat_accel_m_s2',
        'pass_x', 'patience_s', 'suspect_turn', 'throttle')


def describe(p):
    return ('단계 %d(%s) | 반응 %.2f s, 원하는 속도 %.1f m/s(%.0f km/h), 접근 %.1f m/s | 받아들이는 최소 간격 %.2f m, '
            '복귀 여유 %.1f m, 대기 거리 %.1f m | 진로변경 횡가속도 한도 %.1f m/s2, 비켜나는 폭 x=%.2f | 인내 %.1f s, '
            '좌회전 의심 %s, 페달 %.2f') % (
        p['level'], p['level_name'], p['reaction_s'], p['cruise_m_s'], p['cruise_m_s'] * 3.6, p['approach_m_s'],
        p['accept_clearance_m'], p['return_gap_m'], p['wait_gap_m'], p['lat_accel_m_s2'], p['pass_x'], p['patience_s'],
        '예' if p['suspect_turn'] else '아니오', p['throttle'])


def contact_detail(csv_path):
    """A-M 최소 차체 간격 순간: 그때 A 가 서 있었는지(M 원인 가능) 움직였는지(A 판단 확인)."""
    best = None
    rows = {}
    with open(csv_path, newline='') as f:
        for r in csv.DictReader(f):
            rows.setdefault(r['frame'], {})[r['vehicle']] = r
    for fr in rows.values():
        if 'A' not in fr or 'M' not in fr or not fr['A'].get('gap_AM_m'):
            continue
        g = float(fr['A']['gap_AM_m'])
        if best is None or g < best['gap_m']:
            best = dict(gap_m=g, sim_s=float(fr['A']['sim_s']), A_speed_m_s=float(fr['A']['speed_m_s']), M_speed_m_s=float(fr['M']['speed_m_s']),
                        M_state=fr['M'].get('state'), A_state=fr['A'].get('state'))
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--level', default='random', choices=('1', '2', '3', 'random'))
    ap.add_argument('--seed', type=int, default=None, help='같은 시드 + 같은 단계 = 같은 성격')
    ap.add_argument('--runs', type=int, default=1)
    ap.add_argument('--config', type=Path, default=BASE)
    ap.add_argument('--dry-run', action='store_true', help='CARLA 를 쓰지 않고 뽑힌 성격만 출력')
    ap.add_argument('--crash-only', action='store_true', help='부딪혔을 때만 실패. 0.5 m 간격·경로 오차·완주 뒤 확인 같은 다른 기준은 기록만')
    rc.add_args(ap)
    args = ap.parse_args()
    cfg = json.loads(args.config.read_text())
    seed0 = args.seed if args.seed is not None else int(time.time()) % 100000
    fails = 0
    for k in range(args.runs):
        seed = seed0 + k
        rng = md.new_rng(seed)
        level = rng.choice([1, 2, 3]) if args.level == 'random' else int(args.level)
        person = md.sample_personality(level, rng)
        cfg_used = md.apply_driver(cfg, person, seed)
        cfg_used['crash_only'] = bool(args.crash_only)
        cfg_used = rc.maybe_apply(cfg_used, args, seed)
        print('== %d/%d 시드 %d: %s' % (k + 1, args.runs, seed, describe(person)), flush=True)
        if args.dry_run:
            continue
        from yongam_complete_trial import run
        from yongam_random_motorcycle import measure
        tag = time.strftime('%Y%m%d-%H%M%S')
        out = ROOT / 'results' / ('team-signal-driverM-%s-L%d-s%d' % (tag, level, seed))
        cfg_dir = ROOT / 'results' / 'driver-m-configs'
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
        try:
            measured = measure(out / 'vehicles.csv')
        except Exception as e:
            measured = dict(error=repr(e))
        try:
            contact = contact_detail(out / 'vehicles.csv')
        except Exception as e:
            contact = dict(error=repr(e))
        rt = summary.get('M_driver_runtime') or {}
        note = ''
        if status == '실패' and isinstance(contact, dict) and contact.get('gap_m') is not None and contact['gap_m'] < 0.6:
            note = ('M 판단 확인 필요(서 있는 A 에 접근)' if contact['A_speed_m_s'] < 0.3 else 'A 판단 확인 필요(A 가 움직이며 접근)')
        elif status == '실패':
            note = '오토바이 간격 외 원인: summary.json errors 확인'
        report = dict(status=status, personality=person, runtime=rt, measured=measured, closest_A_M=contact, note=note,
                      reference='김동범 외(2023) 평가 항목(급가속·급회전)을 성격 값으로, IDM 앞차 추종. 단계는 v29 M 대비 상대 강도')
        (out / 'M_driver_report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2))
        line = dict(result=out.name, status=status, seed=seed, level=level, config=args.config.name)
        wr_ = cfg_used.get('walker_random') or {}
        if wr_:   # 무작위 어린이를 쓴 주행만 어린이 칸 추가 (기존 요약 파일 칸 수 유지)
            line.update(child_seed=wr_.get('seed'), child_hide_car=wr_.get('hide_car'), child_trigger_gap_m=wr_.get('trigger_gap_m'), child_skipped=summary.get('walker_random_skipped_s') is not None)
        for key in KEYS:
            line[key] = person[key]
        line.update(launched_at_s=rt.get('launched_at'), waits=rt.get('waits'), brakes=rt.get('brakes'), replans=rt.get('replans'),
                    min_planned_clearance_m=rt.get('min_planned_clearance_m'))
        for key in ('peak_speed_km_h', 'max_long_acc_m_s2', 'max_yaw_rate_deg_s', 'max_lat_acc_m_s2', 'max_jerk_m_s3', 'min_A_M_body_gap_m', 'A_turn_guard_stopped'):
            v = measured.get(key) if isinstance(measured, dict) else None
            line[key] = round(v, 3) if isinstance(v, float) else v
        if isinstance(contact, dict) and contact.get('gap_m') is not None:
            line.update(closest_sim_s=round(contact['sim_s'], 2), closest_A_speed_m_s=round(contact['A_speed_m_s'], 2))
        line['note'] = note
        summary_csv = ROOT / 'results' / 'driver-m-summary.csv'
        if wr_:
            summary_csv = summary_csv.with_name(summary_csv.stem + '-child.csv')
        new = not summary_csv.exists()
        with summary_csv.open('a', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(line))
            if new:
                w.writeheader()
            w.writerow(line)
        print('== 결과: %s | M 추월 시작 %s s, 보류 %s, 급제동 %s, 경로 수정 %s | 최고 %.0f km/h, A-M 최소 간격 %s m %s' % (
            status, '-' if rt.get('launched_at') is None else '%.1f' % rt['launched_at'], rt.get('waits'), rt.get('brakes'), rt.get('replans'),
            measured.get('peak_speed_km_h', float('nan')) if isinstance(measured, dict) else float('nan'),
            '%.2f' % measured['min_A_M_body_gap_m'] if isinstance(measured, dict) and 'min_A_M_body_gap_m' in measured else '-', note), flush=True)
        if status == '실패':
            fails += 1
        if k + 1 < args.runs:
            time.sleep(3)
    return 1 if fails else 0


if __name__ == '__main__':
    raise SystemExit(main())
