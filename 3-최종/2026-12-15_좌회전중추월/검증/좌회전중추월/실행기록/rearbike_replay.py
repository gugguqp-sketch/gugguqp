"""기록된 원본 LiDAR 패킷(space-replay)을 시연과 같은 눈 필터·추적기에 다시 넣어
뒤 추월 오토바이의 점이 어느 단계에서 줄어드는지 센다(오프라인, CARLA 불필요).

사용: python rearbike_replay.py <결과폴더> [시작초] [끝초] [--raw]
  --raw: 눈 합성·필터 없이 같은 추적기만 적용(비교용)
"""
import base64, gzip, json, math, sys, tempfile
from pathlib import Path

SCRIPTS = Path(sys.argv[0]).resolve().parent
sys.path.insert(0, '<경로>/gugguqp/3-최종/2026-12-15_좌회전중추월/lidar-fusion/scripts')
from yongam_lidar_follow import WestLidar, world_points, groups  # noqa: E402
from yongam_snow_scene import SnowLidar  # noqa: E402

ROI = (-43., 40., -43., 44.)
args = [a for a in sys.argv[1:] if not a.startswith('--')]
RAW = '--raw' in sys.argv
run = Path(args[0])
t0 = float(args[1]) if len(args) > 1 else 0.
t1 = float(args[2]) if len(args) > 2 else 99.


class T:
    def __init__(self, m):
        self.m = m

    def get_matrix(self):
        return self.m


rows = [json.loads(l) for l in gzip.open(run / 'space-replay.jsonl.gz', 'rt')]
header, rows = rows[0], rows[1:]
summary = json.loads((run / 'summary.json').read_text())
snow = summary.get('snow') or {}
point_support = True
snow_lidar = None if RAW else SnowLidar(Path(tempfile.mkdtemp()), snow.get('mode', 'hybrid'), snow.get('seed', 72), adaptive=False)
trk = summary.get('tracker') or {}
tracking = WestLidar(roi=ROI, merge_gap=None, max_velocity=23., max_group_y_m=7., bootstrap_association=True,
                     require_edge_motion=True, point_support=point_support, display_tracking=True,
                     update_interval=trk.get('update_interval_s', .099), scan_window=trk.get('scan_window_s', .15))


def near_bike(p, bike, along=1.6, across=.9):
    return bike is not None and abs(p[0] - bike[0]) < across and abs(p[1] - bike[1]) < along


print('sim_s  자율차(x,y,yaw)   오토바이(x,y) 거리 | 원본점 필터후 높이대 | 2점이상칸/전체칸 | 검출(점수) | 추적ID(속도)')
acc = [0, 0, 0]
for row in rows:
    bike = row.get('bike_xy')
    ego = row['ego']
    for frame, stamp, matrix, b64 in row['packets']:
        raw = base64.b64decode(b64)
        tr = T(matrix)
        raw_pts = world_points(tr, raw, ROI, 0., (-2.5, 3.3))
        pts = raw_pts if RAW else snow_lidar.process(frame, tr, raw, ROI)
        band = [p for p in pts if .55 < p[2] < 2.3]
        updated = tracking.ingest_points(stamp, band)
        nb_raw = sum(near_bike(p, bike) for p in raw_pts if .55 < p[2] < 2.3)
        nb_flt = sum(near_bike(p, bike) for p in pts)
        nb_band = [p for p in band if near_bike(p, bike)]
        acc[0] += nb_raw; acc[1] += nb_flt; acc[2] += len(nb_band)
        if updated and bike is not None and t0 <= row['sim_s'] <= t1:
            window = [p for _, w in tracking.window for p in w if near_bike(p, bike, 3.5, 1.2)]
            cells = {}
            for p in window:
                cells.setdefault((math.floor(p[0] / .38), math.floor(p[1] / .38)), []).append(p)
            dense = sum(len(v) >= 2 for v in cells.values())
            dets = [d for d in groups([(*p, 0.) for p in window], cell=.38, max_y_extent=7., point_support=True)]
            caps = sorted({round(st, 3) for st, w in tracking.window for p in w if near_bike(p, bike, 3.5, 1.2)})
            tr_near = [t for t in tracking.tracks if near_bike(((t['lo'][0] + t['hi'][0]) / 2, (t['lo'][1] + t['hi'][1]) / 2), bike, 3.5, 1.2)]
            dist = math.hypot(bike[0] - ego['x'], bike[1] - ego['y'])
            s = acc
            print(f"{row['sim_s']:5.2f} ({ego['x']:5.2f},{ego['y']:5.2f},{ego['yaw']:5.0f}) ({bike[0]:5.2f},{bike[1]:5.2f}) {dist:4.1f}m | "
                  f"{s[0]:3d} {s[1]:3d} {s[2]:3d} | {dense:2d}/{len(cells):2d} | "
                  f"{[(d['point_count'], round(d['centroid_m'][1], 2)) for d in dets]} | 찍힌횟수{len(caps)} | {[(t['id'], round(math.hypot(t['vx'], t['vy']), 1)) for t in tr_near]}")
        if updated:
            acc = [0, 0, 0]
