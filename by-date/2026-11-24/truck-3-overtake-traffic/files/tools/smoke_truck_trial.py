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


def with_yaw(pts):
    out = []
    for i, (x, y) in enumerate(pts):
        a, b = (pts[i], pts[i + 1]) if i + 1 < len(pts) else (pts[i - 1], pts[i])
        out.append(dict(x=x, y=y, z=0., yaw=math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])), pitch=0., roll=0.))
    return out


def line(x0, y0, x1, y1, step=.5):
    n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
    return [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)]


def arc(cx, cy, r, a0, a1, step=.5):
    n = max(2, int(abs(a1 - a0) * r / step))
    return [(cx + r * math.cos(a0 + (a1 - a0) * i / n), cy + r * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]


def fake_route(m, name, start_s=20., step=.5, end_s_override=None):
    e = end_s_override or 40.
    if name == 'A':      # 북쪽으로 올라가다 서쪽으로 좌회전(실제 연결로 102 ≈ 반지름 10.5 m)
        return with_yaw(line(1.65, 10.6 + start_s, 1.65, 8.85)[:-1] + arc(-8.85, 8.85, 10.5, 0., -math.pi / 2)
                        + line(-8.85, -1.65, -8.85 - e, -1.65)[1:])
    north = line(-1.65, -10.6 - start_s, -1.65, -10.6)[:-1]
    if name == 'C':
        return with_yaw(north + line(-1.65, -10.6, -1.65, 10.6 + e))
    if name == 'B':      # 우회전 → 서쪽 도로 바깥 차로
        return with_yaw(north + arc(-6.65, -9.95, 5., 0., math.pi / 2) + line(-6.65, -4.95, -6.65 - e, -4.95)[1:])
    if name == 'C_left': # 좌회전 → 동쪽 도로 차로 -1
        return with_yaw(north + arc(10.6, -10.6, 12.25, math.pi, math.pi / 2) + line(10.6, 1.65, 10.6 + e, 1.65)[1:])
    raise KeyError(name)


T.build_route = fake_route
T.steering_geometry = lambda pc, tr, bb: dict(wheelbase_m=2.9, rear_x_m=-1.4, max_angle_deg=70.)
T.cleanup_owned = lambda client, world, owned, original, path: dict(fake=True)
kw = dict(seed=seed, algorithm=algo)
if rng:
    kw['lidar_range'] = rng
raise SystemExit(T.run(out, ROOT / 'configs/yongam/truck-occlusion-v1.json', **kw))
