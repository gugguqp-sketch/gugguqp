"""교차로 혼합 교통 시험(yongam_truck_trial.py: 트럭·오토바이·배경 차)을 시드 × 알고리즘 × LiDAR 거리 × 가정 속도로 자동 반복.

한 번 실행 = CARLA 한 주행(별도 프로세스). 결과는 results/sweep-<이름>-<시각>/ 아래
  <알고리즘>-r<거리>-v<가정속도>-s<시드>/summary.json ...   (주행별 폴더)
  runs.csv                                                  (주행마다 한 줄, 그래프용)
  sweep.json                                                (실행 조건)

예) 시드 0~29, 지금 알고리즘 vs 가림 확인, LiDAR 45/100 m:
  .venv-carla/bin/python -B scripts/run_truck_sweep.py --seeds 0-29 --algorithms current,occlusion --ranges 45,100
  --dry-run 을 붙이면 실행할 목록만 보여준다.
같은 시드는 같은 오토바이 속도·간격·경로를 만든다(알고리즘끼리 같은 조건으로 비교).
"""
import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]


def seeds_of(text):
    out = []
    for part in text.split(','):
        if '-' in part:
            a, b = part.split('-')
            out += list(range(int(a), int(b) + 1))
        elif part:
            out.append(int(part))
    return out


def plan(seeds, algorithms, ranges, assumed):
    jobs = []
    for s in seeds:                       # 시드 바깥 고리: 중간에 멈춰도 같은 시드의 비교 쌍이 남게
        for r in ranges:
            for a in algorithms:
                for v in (assumed if a.startswith('occlusion') else assumed[:1]):
                    jobs.append(dict(seed=s, algorithm=a, lidar_range=r, assumed_kmh=v,
                                     name='%s-r%g-v%g-s%d' % (a, r, v, s)))
    return jobs


def collect(sweep_dir):
    rows = []
    for f in sorted(sweep_dir.glob('*/summary.json')):
        try:
            d = json.loads(f.read_text())
        except Exception:
            continue
        r = dict(d.get('sweep_row') or dict(seed=d.get('seed'), algorithm=d.get('algorithm'),
                                             lidar_range_m=d.get('lidar_range_m'), status=d.get('status')))
        r['run'] = f.parent.name
        r['errors'] = len(d.get('errors', []))
        rows.append(r)
    if rows:
        keys = []
        for r in rows:
            keys += [k for k in r if k not in keys]
        with (sweep_dir / 'runs.csv').open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader(); w.writerows(rows)
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', type=Path, default=ROOT / 'configs/yongam/truck-occlusion-v1.json')
    ap.add_argument('--seeds', default='0-19')
    ap.add_argument('--algorithms', default='current,occlusion')
    ap.add_argument('--ranges', default='45,100')
    ap.add_argument('--assumed-kmh', default='60', help='가림 확인에서 안 보이는 곳 차량 가정 속도들(쉼표)')
    ap.add_argument('--moto-type', choices=['random', 'occlusion', 'cutin'], default='random',
                    help='오토바이 유형(기본: 시드마다 무작위 = 트럭 뒤 튀어나옴 또는 우리 뒤 칼치기)')
    ap.add_argument('--name', default='truck')
    ap.add_argument('--output', type=Path, help='이어서 돌릴 기존 sweep 폴더(이미 있는 주행은 건너뜀)')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--pause-s', type=float, default=2.0, help='주행 사이 대기(서버 정리 여유)')
    ap.add_argument('--stop-on-error', action='store_true')
    a = ap.parse_args()
    jobs = plan(seeds_of(a.seeds), [x for x in a.algorithms.split(',') if x],
                [float(x) for x in a.ranges.split(',')], [float(x) for x in a.assumed_kmh.split(',')])
    out = a.output or ROOT / 'results' / ('sweep-%s-%s' % (a.name, time.strftime('%Y%m%d-%H%M%S')))
    print('주행 %d회 → %s' % (len(jobs), out))
    if a.dry_run:
        for j in jobs:
            print(' ', j['name'])
        return 0
    out.mkdir(parents=True, exist_ok=True)
    (out / 'sweep.json').write_text(json.dumps(dict(config=str(a.config), jobs=jobs, argv=sys.argv,
                                                    config_body=json.loads(a.config.read_text())),
                                               ensure_ascii=False, indent=2))
    t0 = time.monotonic()
    for i, j in enumerate(jobs, 1):
        run_dir = out / j['name']
        if (run_dir / 'summary.json').exists():
            print('[%d/%d] 이미 있음: %s' % (i, len(jobs), j['name'])); continue
        if run_dir.exists():                         # 중간에 끊긴 폴더: 지우지 않고 옆으로 옮김
            run_dir.rename(out / ('_끊김-%s-%d' % (j['name'], int(time.time()))))
        cmd = [sys.executable, '-B', str(ROOT / 'scripts/yongam_truck_trial.py'), '--config', str(a.config),
               '--output', str(run_dir), '--seed', str(j['seed']), '--algorithm', j['algorithm'],
               '--lidar-range', str(j['lidar_range']), '--assumed-kmh', str(j['assumed_kmh']), '--moto-type', a.moto_type]
        t = time.monotonic()
        code = subprocess.call(cmd, cwd=str(ROOT))
        print('[%d/%d] %s → 종료코드 %d (%.0f초, 누적 %.0f분)' % (i, len(jobs), j['name'], code,
                                                         time.monotonic() - t, (time.monotonic() - t0) / 60), flush=True)
        collect(out)
        if code != 0 and a.stop_on_error:
            print('오류로 중단. 서버 상태 확인 후 --output %s 로 이어서 실행' % out); return 1
        time.sleep(a.pause_s)
    rows = collect(out)
    print('완료: %d개 → %s' % (len(rows), out / 'runs.csv'))
    print('그래프: .venv-carla/bin/python -B scripts/plot_truck_sweep.py %s' % out)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
