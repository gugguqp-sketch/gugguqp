"""CARLA 없이 트럭 시험 스크립트 흐름만 확인(가짜 carla + 단순 직선·원호 경로).
판단 성능 검증이 아님: 물리·LiDAR가 매우 단순하다. 이름 오류·기록 파일 생성·채점 계산 확인용.

  python3 tools/smoke_truck_trial.py . /tmp/smoke-1 3 occlusion 45
  (인자: 프로젝트 폴더, 결과 폴더, 시드, 알고리즘, [LiDAR 거리], [오토바이 유형 occlusion|cutin])
"""
import math
import sys
from pathlib import Path

ROOT = Path(sys.argv[1]); out = Path(sys.argv[2]); seed = int(sys.argv[3]); algo = sys.argv[4]
rng = float(sys.argv[5]) if len(sys.argv) > 5 else None
sys.path[:0] = [str(Path(__file__).resolve().parent / 'fake_carla'), str(Path(__file__).resolve().parents[1] / 'scripts'), str(ROOT / 'scripts')]
import carla
carla._STATE['opendrive'] = (ROOT / 'maps/yongam-parking-v3/yongam_compact_center_v1.xodr').read_text()
import yongam_truck_trial as T


def road3_z(y):
    """FAKE_ELEV=1 일 때 실제 지도처럼 북쪽 도로(도로 3) 높이: 교차로(s=0) 0 m → s=84 m 에서 −3 m(3차 곡선), 그 뒤 −3 m."""
    import os
    if not os.environ.get('FAKE_ELEV'):
        return 0.
    s = -10.6 - y
    if s <= 0:
        return 0.
    if s >= 84.06:
        return -3.
    return -0.00136967809317 * s * s + 1.12645864068e-05 * s ** 3


def with_yaw(pts):
    out = []
    for i, (x, y) in enumerate(pts):
        a, b = (pts[i], pts[i + 1]) if i + 1 < len(pts) else (pts[i - 1], pts[i])
        out.append(dict(x=x, y=y, z=road3_z(y), yaw=math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])), pitch=0., roll=0.))
    return out


def line(x0, y0, x1, y1, step=.5):
    n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
    return [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)]


def arc(cx, cy, r, a0, a1, step=.5):
    n = max(2, int(abs(a1 - a0) * r / step))
    return [(cx + r * math.cos(a0 + (a1 - a0) * i / n), cy + r * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]


def lane_point(road, lane, s):
    """가짜 지도 차로 중심(교차로 중심 (0,0), 북=-y). fake_carla 의 get_waypoint_xodr 와 같은 배치."""
    off = 1.65 + 3.3 * (abs(lane) - 1)
    if road == 3:
        return (-off if lane > 0 else off), -10.6 - s
    if road == 1:
        return (off if lane > 0 else -off), 10.6 + s
    if road == 2:
        return 10.3 + s, (-off if lane > 0 else off)
    if road == 4:
        return -10.3 - s, (off if lane > 0 else -off)
    raise KeyError(road)


def bezier(p0, p1, p2, step=.5):
    L = math.dist(p0, p1) + math.dist(p1, p2)
    n = max(2, int(L / step))
    return [((1 - t) ** 2 * p0[0] + 2 * (1 - t) * t * p1[0] + t * t * p2[0],
             (1 - t) ** 2 * p0[1] + 2 * (1 - t) * t * p1[1] + t * t * p2[1]) for t in [k / n for k in range(n + 1)]]


def fake_route(m, name, start_s=20., step=.5, end_s_override=None):
    import yongam_routes
    rin, lin, _, rout, lout, end_s = yongam_routes.SPECS[name]
    e = end_s_override or end_s
    a = [lane_point(rin, lin, start_s - k * .5) for k in range(int(start_s / .5) + 1)]
    b0, c0 = a[-1], lane_point(rout, lout, 0.)
    d_in = (a[-1][0] - a[-2][0], a[-1][1] - a[-2][1])
    c1 = lane_point(rout, lout, 1.)
    d_out = (c1[0] - c0[0], c1[1] - c0[1])
    det = d_in[0] * (-d_out[1]) - d_in[1] * (-d_out[0])
    if abs(det) < 1e-6:
        mid = line(b0[0], b0[1], c0[0], c0[1])[1:-1]
    else:      # 두 진행선의 교점을 조절점으로 한 2차 곡선
        tt = ((c0[0] - b0[0]) * (-d_out[1]) - (c0[1] - b0[1]) * (-d_out[0])) / det
        ctrl = (b0[0] + d_in[0] * tt, b0[1] + d_in[1] * tt)
        mid = bezier(b0, ctrl, c0)[1:-1]
    c = [lane_point(rout, lout, k * .5) for k in range(int(e / .5) + 1)]
    return with_yaw(a + mid + c)


T.build_route = fake_route
_extend_back0 = T.extend_back


def fake_extend_back(m, road, lane, s, extra_m, step=.5):
    pts = _extend_back0(m, road, lane, s, extra_m, step)
    for q in pts:
        q['z'] = road3_z(q['y'])
    return pts


T.extend_back = fake_extend_back
T.steering_geometry = lambda pc, tr, bb: dict(wheelbase_m=2.9, rear_x_m=-1.4, max_angle_deg=70.)
T.cleanup_owned = lambda client, world, owned, original, path: dict(fake=True)
kw = dict(seed=seed, algorithm=algo)
if rng:
    kw['lidar_range'] = rng
if len(sys.argv) > 6:
    kw['moto_type'] = sys.argv[6]
raise SystemExit(T.run(out, ROOT / 'configs/yongam/truck-occlusion-v1.json', **kw))
