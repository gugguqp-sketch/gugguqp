"""좌회전 중 뒤 추월 오토바이 회차 분석.

사용: python late_analyze.py <runs.jsonl> <결과 폴더 상위> <출력 csv>
각 회차에서
  - summary: 결과, 차체 최소 간격, 정지 여부, 뒤차 접근 기록
  - space-replay(30 Hz): 자율차 자세·오토바이 실제 위치 → 최소 간격 시각의 자율차 방향(좌회전 진행), 정지 구간
  - 같은 원본 LiDAR 패킷을 시연과 같은 눈 필터·추적기에 다시 넣어(오프라인) 오토바이 첫 검출 거리·ID 수·속도 확정 여부
"""
import base64, csv, gzip, json, math, sys, tempfile
from pathlib import Path

sys.path.insert(0, '<경로>/gugguqp/3-최종/2026-12-15_좌회전중추월/lidar-fusion/scripts')
from yongam_lidar_follow import WestLidar, world_points  # noqa: E402
from yongam_snow_scene import SnowLidar  # noqa: E402

ROI = (-43., 40., -43., 44.)


class T:
    def __init__(self, m):
        self.m = m

    def get_matrix(self):
        return self.m


def in_box(xy, bike, along=2.2, across=1.2):
    return abs(xy[0] - bike[0]) < across and abs(xy[1] - bike[1]) < along


def analyze(folder):
    s = json.loads((folder / 'summary.json').read_text())
    rows = [json.loads(l) for l in gzip.open(folder / 'space-replay.jsonl.gz', 'rt')][1:]
    tele = [json.loads(l) for l in open(folder / 'telemetry.jsonl')]
    launch = s.get('motorcycle_launch_s')
    out = dict(outcome=s['outcome'], min_body_gap_m=s.get('min_body_gap_m'),
               bike_gap_m=s.get('motorcycle_min_gap_after_enter_m'), launch_s=launch,
               actual_stop=s.get('actual_stop'), stopped_s=round(s.get('stopped_seconds') or 0., 2),
               rear_follow_events=len(s.get('rear_follow_events') or []),
               rear_follow_ids=sorted({i for e in (s.get('rear_follow_events') or []) for i in e['rear_ids']}))
    # 오토바이와 가장 가까웠던 시각(space-replay 30 Hz, 중심 거리): 이때 자율차 방향·위치
    pairs = [(math.hypot(r['bike_xy'][0] - r['ego']['x'], r['bike_xy'][1] - r['ego']['y']), r) for r in rows
             if r.get('bike_xy') is not None and launch is not None and r['sim_s'] >= launch]
    if pairs:
        dmin, rc = min(pairs, key=lambda p: p[0])
        e = rc['ego']
        out.update(bike_closest_s=round(rc['sim_s'], 2), bike_center_dist_m=round(dmin, 2), ego_yaw_at_bike=round(e['yaw'], 1),
                   ego_x_at_bike=round(e['x'], 2), ego_y_at_bike=round(e['y'], 2), ego_speed_at_bike=round(e['speed'], 2),
                   bike_xy_at_closest=[round(v, 2) for v in rc['bike_xy']])
    # 최소 간격 시각: 텔레메트리 평가값(약 8 Hz 표본, 오토바이 외 물체 포함)에서 출발 뒤 가장 작은 값
    after = [r for r in tele if launch is not None and r['sim_s'] >= launch and r['evaluation'].get('current_gap_m') is not None]
    if after:
        m = min(after, key=lambda r: r['evaluation']['current_gap_m'])
        e = m['ego']
        out.update(gap_time_s=round(m['sim_s'], 2), ego_yaw_at_gap=round(e['yaw'], 1), ego_x_at_gap=round(e['x'], 2),
                   ego_y_at_gap=round(e['y'], 2), ego_speed_at_gap=round(e['speed_m_s'], 2),
                   sampled_gap_m=round(m['evaluation']['current_gap_m'], 3))
    # 정지 구간(space-replay stop 플래그)
    stops, start = [], None
    for r in rows:
        if r['stop'] and start is None:
            start = r['sim_s']
        if not r['stop'] and start is not None:
            stops.append((round(start, 2), round(r['sim_s'], 2))); start = None
    if start is not None:
        stops.append((round(start, 2), round(rows[-1]['sim_s'], 2)))
    out['stop_intervals'] = stops
    # 좌회전 진행: 방향각이 -92°보다 작아진 첫 시각, 앞 왼쪽 모서리(테슬라 모델3 근사 2.40×1.08 m)가 중앙선(x=0)을 넘은 첫 시각
    def bike_dist(r):
        b = r.get('bike_xy')
        return None if b is None else round(math.hypot(b[0] - r['ego']['x'], b[1] - r['ego']['y']), 1)
    def front_left_x(e):
        y = math.radians(e['yaw']); hx, hy = math.cos(y), math.sin(y); lx, ly = hy, -hx
        return e['x'] + 2.40 * hx + 1.08 * lx
    turn = next((r for r in rows if r['ego']['yaw'] < -92.), None)
    cross = next((r for r in rows if front_left_x(r['ego']) < 0.), None)
    out.update(turn_start_s=round(turn['sim_s'], 2) if turn else None, bike_dist_at_turn_start=bike_dist(turn) if turn else None,
               lane_cross_s=round(cross['sim_s'], 2) if cross else None, bike_dist_at_lane_cross=bike_dist(cross) if cross else None)
    # 오프라인 재현: 출발부터 최소 간격 뒤 0.5초까지
    if launch is None:
        return out
    end = (out.get('bike_closest_s') or out.get('gap_time_s') or launch + 3.) + .5
    snow = s.get('snow') or {}
    sl = SnowLidar(Path(tempfile.mkdtemp()), snow.get('mode', 'hybrid'), snow.get('seed', 72), adaptive=False) if snow else None
    trk = s.get('tracker') or {}
    tracking = WestLidar(roi=ROI, merge_gap=None, max_velocity=23., max_group_y_m=7., bootstrap_association=True,
                         require_edge_motion=True, point_support=True, display_tracking=True,
                         update_interval=trk.get('update_interval_s', .099), scan_window=trk.get('scan_window_s', .15))
    first = None; ids = set(); max_speed = 0.; obs = 0
    for r in rows:
        if r['sim_s'] > end:
            break
        for frame, stamp, matrix, b64 in r['packets']:
            raw = base64.b64decode(b64)
            pts = sl.process(frame, T(matrix), raw, ROI) if sl else world_points(T(matrix), raw, ROI, 0., (-2.5, 3.3))
            updated = tracking.ingest_points(stamp, [p for p in pts if .55 < p[2] < 2.3])
            bike = r.get('bike_xy')
            if not updated or bike is None or r['sim_s'] < launch:
                continue
            for t in tracking.tracks:
                c = ((t['lo'][0] + t['hi'][0]) / 2, (t['lo'][1] + t['hi'][1]) / 2)
                if t['observed'] and in_box(c, bike):
                    ego = r['ego']
                    if first is None:
                        first = (round(r['sim_s'], 2), round(math.hypot(bike[0] - ego['x'], bike[1] - ego['y']), 1))
                    ids.add(t['id']); obs += 1
                    max_speed = max(max_speed, math.hypot(t['vx'], t['vy']))
    out.update(first_detect_s=first[0] if first else None, first_detect_dist_m=first[1] if first else None,
               lead_time_s=round(out['bike_closest_s'] - first[0], 2) if first and out.get('bike_closest_s') else None,
               bike_track_ids=len(ids), bike_observations=obs, bike_max_track_speed=round(max_speed, 2))
    return out


if __name__ == '__main__':
    runs = [json.loads(l) for l in open(sys.argv[1])]
    base = Path(sys.argv[2])
    rows = []
    for rec in runs:
        if not rec.get('folder') or rec['outcome'] == 'error':
            rows.append(dict(condition=rec['condition'], case_id=rec['case_id'], attempt=rec.get('attempt', 1), outcome=rec['outcome'], folder=rec.get('folder')))
            continue
        a = analyze(base / rec['folder'])
        rows.append(dict(condition=rec['condition'], case_id=rec['case_id'], attempt=rec.get('attempt', 1), folder=rec['folder'], **a))
        print(json.dumps(rows[-1], ensure_ascii=False), flush=True)
    keys = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with open(sys.argv[3], 'w', newline='', encoding='utf-8-sig') as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(rows)
