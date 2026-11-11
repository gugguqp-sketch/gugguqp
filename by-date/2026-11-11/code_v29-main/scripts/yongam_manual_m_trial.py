"""시험 오토바이 M 을 사람이 키보드로 직접 운전하면서 v29 전체 주행을 돌린다 (선택 실행).

  준비: CARLA 서버 켜기 -> bash run_demo.sh prepare-signal -> (처음 한 번) pygame 설치
  .venv-carla/bin/python -B scripts/yongam_manual_m_trial.py
  .venv-carla/bin/python -B scripts/yongam_manual_m_trial.py --config configs/yongam/complete-signal-v29-flow.json   A 를 실제 자율차형으로
  .venv-carla/bin/python -B scripts/yongam_manual_m_trial.py --window 960x540                                     창 크기

조작: 창을 한 번 클릭한 뒤 W/↑ 가속, S/↓ 브레이크, A/← · D/→ 조향, Space 핸드브레이크, Esc 끝내기.
교차로 북쪽(y −40)을 지나면 오토바이는 자동으로 섭니다. 나머지 차(A·B·C)와 보행자는 지금처럼 자동으로 움직입니다.
결과: results/team-signal-manualM-<시각>/ (기존 결과 파일 + M_manual_report.json), results/manual-m-summary.csv 에 1줄
"""
import argparse
import copy
import csv
import json
import os
import time
from pathlib import Path

import yongam_random_child as rc

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / 'configs/yongam/complete-signal-v29.json'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', type=Path, default=BASE)
    ap.add_argument('--window', default='640x360', help='창 크기 (노트북 부담을 줄이려면 작게)')
    ap.add_argument('--lat-accel', type=float, default=5.0, help='조향 최대 횡가속도 m/s² (작을수록 고속에서 핸들이 둔함)')
    ap.add_argument('--max-throttle', type=float, default=0.8)
    ap.add_argument('--crash-only', action='store_true', help='부딪혔을 때만 실패. 0.5 m 간격·경로 오차·완주 뒤 확인 같은 다른 기준은 기록만')
    rc.add_args(ap)
    args = ap.parse_args()
    try:
        import pygame  # noqa: F401
    except ImportError:
        print('pygame 이 없습니다. 아래 한 줄로 설치한 뒤 다시 실행하세요 (프로젝트 폴더에서):\n'
              '  .venv-carla/bin/python -m pip install pygame', flush=True)
        return 2
    if not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):
        print('화면(DISPLAY)이 없습니다. 원격 접속이 아니라 노트북 화면의 터미널에서 실행하세요.', flush=True)
        return 2
    w, h = (int(x) for x in args.window.lower().split('x'))
    cfg = json.loads(args.config.read_text())
    used = copy.deepcopy(cfg)
    used.pop('M_random', None)
    used.pop('M_driver', None)
    used['version'] = str(cfg.get('version', 'v29')) + '-manualM'
    used['description'] = cfg.get('description', '') + ' + 시험 오토바이 M 사람 키보드 운전'
    used['crash_only'] = bool(args.crash_only)
    used = rc.maybe_apply(used, args)
    used['M_manual'] = dict(window=[w, h], lat_accel_m_s2=args.lat_accel, max_throttle=args.max_throttle, finish_y=-40.0, countdown_s=3.0)
    from yongam_complete_trial import run
    tag = time.strftime('%Y%m%d-%H%M%S')
    out = ROOT / 'results' / ('team-signal-manualM-%s' % tag)
    cfg_dir = ROOT / 'results' / 'manual-m-configs'
    cfg_dir.mkdir(parents=True, exist_ok=True)
    cfg_path = cfg_dir / (out.name + '.json')
    cfg_path.write_text(json.dumps(used, ensure_ascii=False, indent=2))
    code = run(out, cfg_path)
    status = '실패' if code else '성공'
    summary = {}
    try:
        summary = json.loads((out / 'summary.json').read_text())
        status = summary.get('status', status)
    except Exception:
        pass
    measured, contact = {}, None
    try:
        from yongam_random_motorcycle import measure
        measured = measure(out / 'vehicles.csv')
    except Exception as e:
        measured = dict(error=repr(e))
    try:
        from yongam_driver_m_trial import contact_detail
        contact = contact_detail(out / 'vehicles.csv')
    except Exception as e:
        contact = dict(error=repr(e))
    errors = summary.get('errors') or []
    ended_by_user = any('Esc 로 끝냄' in e for e in errors)
    tg = summary.get('turn_guard') or {}
    report = dict(status=status, ended_by_user=ended_by_user, A_turn_guard=tg, flow_turn=summary.get('flow_turn'),
                  manual=summary.get('M_manual_runtime'), manual_note=summary.get('manual_note'), measured=measured, closest_A_M=contact)
    (out / 'M_manual_report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2))
    line = dict(result=out.name, status=status, config=args.config.name, ended_by_user=ended_by_user,
                A_turn_stop_s=tg.get('stop_at'), A_turn_resume_s=tg.get('resume_at'))
    wr_ = used.get('walker_random') or {}
    if wr_:   # 무작위 어린이를 쓴 주행만 어린이 칸 추가 (기존 요약 파일 칸 수 유지)
        line.update(child_seed=wr_.get('seed'), child_hide_car=wr_.get('hide_car'), child_trigger_gap_m=wr_.get('trigger_gap_m'), child_skipped=summary.get('walker_random_skipped_s') is not None)
    for key in ('peak_speed_km_h', 'max_long_acc_m_s2', 'max_yaw_rate_deg_s', 'max_lat_acc_m_s2', 'min_A_M_body_gap_m'):
        v = measured.get(key) if isinstance(measured, dict) else None
        line[key] = round(v, 3) if isinstance(v, float) else v
    if isinstance(contact, dict) and contact.get('gap_m') is not None:
        line.update(closest_sim_s=round(contact['sim_s'], 2), closest_A_speed_m_s=round(contact['A_speed_m_s'], 2))
    summary_csv = ROOT / 'results' / 'manual-m-summary.csv'
    if wr_:
        summary_csv = summary_csv.with_name(summary_csv.stem + '-child.csv')
    new = not summary_csv.exists()
    with summary_csv.open('a', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=list(line))
        if new:
            wr.writeheader()
        wr.writerow(line)
    print('== 결과: %s%s | 오토바이 최고 %s km/h | A-오토바이 최소 간격 %s m | A 회전 위험 정지 %s → 재개 %s' % (
        status, ' (Esc 로 끝냄)' if ended_by_user else '',
        '%.0f' % measured['peak_speed_km_h'] if isinstance(measured, dict) and 'peak_speed_km_h' in measured else '-',
        '%.2f' % measured['min_A_M_body_gap_m'] if isinstance(measured, dict) and 'min_A_M_body_gap_m' in measured else '-',
        '-' if tg.get('stop_at') is None else '%.1f s' % tg['stop_at'], '-' if tg.get('resume_at') is None else '%.1f s' % tg['resume_at']), flush=True)
    return 0 if status != '실패' else 1


if __name__ == '__main__':
    raise SystemExit(main())
