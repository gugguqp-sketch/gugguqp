"""LiDAR 추적 평가: 주행 중 추적 입력과 정답 위치를 저장하고, 저장본으로 추적기를 다시 돌려 점수를 낸다.

정답 위치(CARLA actor 위치)는 평가에만 쓴다. 추적기에는 저장한 LiDAR 점만 넣는다.
- 가짜 이동: 추적기가 움직인다고 한 후보(속도 확인, 1 m/s 이상) 중 실제 움직이는 물체와 겹치지 않는 것
- 이동 물체 검출률: 실제 움직이는 물체(0.5 m/s 이상, 자기 차에서 30 m 이내) 중 추적 상자가 겹친 비율
- ID 끊김: 실제 물체 하나에 붙은 서로 다른 추적 ID 수
"""
import argparse
import json
import math
from pathlib import Path
import struct
import sys


class TrackingRecorder:
    """주행 중 추적기 입력(시각·점)과 정답 위치를 저장한다(평가 전용)."""

    def __init__(self, out):
        self.points = (Path(out) / 'tracking-points.bin').open('wb')
        self.index = (Path(out) / 'tracking-frames.jsonl').open('w', encoding='utf-8')
        self.extents = {}

    def scan(self, timestamp, points):
        data = b''.join(struct.pack('<fff', *p[:3]) for p in points)
        self.index.write(json.dumps(dict(kind='scan', t=timestamp, n=len(points), offset=self.points.tell())) + '\n')
        self.points.write(data)

    def truth(self, timestamp, ego, actors):
        rows = []
        for name, actor, state in actors:
            if actor.id not in self.extents:
                box = actor.bounding_box
                self.extents[actor.id] = (round(box.extent.x, 3), round(box.extent.y, 3))
            rows.append([name, round(state['x'], 3), round(state['y'], 3), round(state['yaw'], 2), *self.extents[actor.id]])
        self.index.write(json.dumps(dict(kind='truth', t=timestamp, ego=[round(ego['x'], 3), round(ego['y'], 3)],
                                         actors=rows), ensure_ascii=False) + '\n')

    def close(self):
        self.points.close()
        self.index.close()


def load(run):
    run = Path(run)
    raw = (run / 'tracking-points.bin').read_bytes()
    scans, truth = [], []
    for line in (run / 'tracking-frames.jsonl').open(encoding='utf-8'):
        row = json.loads(line)
        if row['kind'] == 'scan':
            pts = [struct.unpack_from('<fff', raw, row['offset'] + 12 * i) for i in range(row['n'])]
            scans.append((row['t'], pts))
        else:
            truth.append(row)
    return scans, truth


def box_gap(lo, hi, x, y, yaw, ex, ey):
    """축 정렬 추적 상자와 정답 차체(회전 상자의 외접 축정렬 상자) 사이 거리."""
    c, s = abs(math.cos(math.radians(yaw))), abs(math.sin(math.radians(yaw)))
    hx, hy = ex * c + ey * s, ex * s + ey * c
    dx = max(0., lo[0] - (x + hx), (x - hx) - hi[0])
    dy = max(0., lo[1] - (y + hy), (y - hy) - hi[1])
    return math.hypot(dx, dy)


def evaluate(scans, truth, make_tracker, *, near_m=30., match_m=1.):
    tracker = make_tracker()
    truth_by_t = {round(row['t'], 4): row for row in truth}
    times = sorted(truth_by_t)
    previous = {}
    stats = dict(updates=0, moving_reports=0, fake_moving=0, moving_truth=0, moving_found=0, speed_errors=[])
    ids_per_actor = {}
    fake_examples = []
    for t, pts in scans:
        updated = tracker.ingest_points(t, pts)
        row = truth_by_t.get(round(t, 4))
        if row is None:
            continue
        # 정답 속도: 직전 정답 위치와의 차
        speeds = {}
        for name, x, y, yaw, ex, ey in row['actors']:
            if name in previous and t > previous[name][0]:
                pt, px, py = previous[name]
                speeds[name] = ((x - px) / (t - pt), (y - py) / (t - pt))
            previous[name] = (t, x, y)
        if not updated:
            continue
        stats['updates'] += 1
        ex0, ey0 = row['ego']
        actors = [a for a in row['actors'] if math.hypot(a[1] - ex0, a[2] - ey0) <= near_m]
        moving = [a for a in actors if math.hypot(*speeds.get(a[0], (0., 0.))) >= .5]
        for track in tracker.tracks:
            if not track['observed']:
                continue
            for a in actors:
                if box_gap(track['lo'], track['hi'], *a[1:]) <= match_m:
                    ids_per_actor.setdefault(a[0], set()).add(track['id'])
            speed = math.hypot(track['vx'], track['vy'])
            if not track.get('velocity_confirmed') or speed < 1.:
                continue
            cx, cy = (track['lo'][0] + track['hi'][0]) / 2, (track['lo'][1] + track['hi'][1]) / 2
            if math.hypot(cx - ex0, cy - ey0) > near_m:
                continue
            stats['moving_reports'] += 1
            match = [a for a in moving if box_gap(track['lo'], track['hi'], *a[1:]) <= match_m]
            if not match:
                stats['fake_moving'] += 1
                if len(fake_examples) < 400:
                    fake_examples.append((round(cx, 1), round(cy, 1)))
            else:
                stats['true_moving'] = stats.get('true_moving', 0) + 1
                vx, vy = speeds[match[0][0]]
                stats['speed_errors'].append(math.hypot(track['vx'] - vx, track['vy'] - vy))
        for a in moving:
            stats['moving_truth'] += 1
            if any(t_['observed'] and box_gap(t_['lo'], t_['hi'], *a[1:]) <= match_m for t_ in tracker.tracks):
                stats['moving_found'] += 1
    errors = sorted(stats.pop('speed_errors'))
    vehicles = {k: len(v) for k, v in ids_per_actor.items() if not k.startswith(('W', 'P'))}
    return dict(updates=stats['updates'],
                fake_moving_per_update=round(stats['fake_moving'] / max(1, stats['updates']), 3),
                fake_moving_share=round(stats['fake_moving'] / max(1, stats['moving_reports']), 3),
                true_moving_reports=stats.get('true_moving', 0),
                moving_found_rate=round(stats['moving_found'] / max(1, stats['moving_truth']), 3),
                speed_error_median=round(errors[len(errors) // 2], 3) if errors else None,
                ids_per_moving_actor=vehicles,
                fake_hotspots=hotspots(fake_examples))


def hotspots(points, cell=2.):
    counts = {}
    for x, y in points:
        key = (round(math.floor(x / cell) * cell, 1), round(math.floor(y / cell) * cell, 1))
        counts[key] = counts.get(key, 0) + 1
    return sorted(counts.items(), key=lambda kv: -kv[1])[:6]


if __name__ == '__main__':
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('run', type=Path)
    parser.add_argument('--static-gate', action='store_true', help='정지 배경 지도로 가짜 이동 억제(비교용)')
    args = parser.parse_args()
    from yongam_lidar_follow import WestLidar
    summary = json.loads((args.run / 'summary.json').read_text())
    point_support = 'snow' in summary

    def make():
        tracker = WestLidar(roi=(-43., 40., -43., 44.), merge_gap=None if point_support else .65, max_velocity=23.,
                            max_group_y_m=7., bootstrap_association=True, require_edge_motion=True,
                            point_support=point_support, display_tracking=True)
        if args.static_gate:
            from static_gate import StaticGate
            tracker = StaticGate(tracker)
        return tracker
    scans, truth = load(args.run)
    print(json.dumps(evaluate(scans, truth, make), ensure_ascii=False, indent=1))
