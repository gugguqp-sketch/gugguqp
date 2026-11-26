"""CARLA 없이 트럭 시험 스크립트 흐름만 확인(가짜 carla + 단순 직선·원호 경로).
판단 성능 검증이 아님: 물리·LiDAR가 매우 단순하다. 이름 오류·기록 파일 생성·채점 계산 확인용.

  python3 tools/smoke_truck_trial.py . /tmp/smoke-1 3 occlusion 45
  (인자: 프로젝트 폴더, 결과 폴더, 시드, 알고리즘, [LiDAR 거리])
"""
import math
import sys
from pathlib import Path

ROOT = Path(sys.argv[1]); out = Path(sys.argv[2]); seed = int(sys.argv[3]); algo = sys.argv[4]
rng = float(sys.argv[5]) if len(sys.argv) > 5 else None
sys.path[:0] = [str(Path(__file__).resolve().parent / 'fake_carla'), str(ROOT / 'scripts')]
import carla
carla._STATE['opendrive'] = (ROOT / 'maps/yongam-parking-v3/yongam_compact_center_v1.xodr').read_text()
import yongam_truck_trial as T


def straight(x, y0, y1, step=.5):
    n = int(abs(y1 - y0) / step)
    sgn = 1 if y1 > y0 else -1
    return [dict(x=x, y=y0 + sgn * step * i, z=0., yaw=90. if sgn > 0 else -90., pitch=0., roll=0.) for i in range(n + 1)]


def arc(cx, cy, r, a0, a1, step=.5):
    n = max(2, int(abs(a1 - a0) * r / step)); pts = []
    for i in range(n + 1):
        a = a0 + (a1 - a0) * i / n
        x, y = cx + r * math.cos(a), cy + r * math.sin(a)
        tang = a + (math.pi / 2 if a1 > a0 else -math.pi / 2)
        pts.append(dict(x=x, y=y, z=0., yaw=math.degrees(tang), pitch=0., roll=0.))
    return pts


def fake_route(m, name, start_s=20., step=.5, end_s_override=None):
    if name == 'A':      # 북쪽으로 올라가다 서쪽으로 좌회전
        a = straight(1.65, 10.6 + start_s, 8.85)
        b = arc(-8.85, 8.85, 10.5, 0., -math.pi / 2)[1:]          # 실제 연결로 102 길이 16.5 m ≈ 반지름 10.5 m 사분원
        c = [dict(x=-8.85 - .5 * i, y=-1.65, z=0., yaw=180., pitch=0., roll=0.) for i in range(1, 60)]
        return a + b + c
    if name == 'C':
        return straight(-1.65, -10.6 - start_s, 10.6 + end_s_override)
    if name == 'B':
        a = straight(-1.65, -10.6 - start_s, -6.0)
        b = arc(-6.3, -6.0, 4.65, 0., math.pi / 2)[1:]
        c = [dict(x=-6.3 - .5 * i, y=-1.35, z=0., yaw=180., pitch=0., roll=0.) for i in range(1, 60)]
        return a + b + c


T.build_route = fake_route
T.steering_geometry = lambda pc, tr, bb: dict(wheelbase_m=2.9, rear_x_m=-1.4, max_angle_deg=70.)
T.cleanup_owned = lambda client, world, owned, original, path: dict(fake=True)
kw = dict(seed=seed, algorithm=algo)
if rng:
    kw['lidar_range'] = rng
raise SystemExit(T.run(out, ROOT / 'configs/yongam/truck-occlusion-v1.json', **kw))
