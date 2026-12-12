"""CARLA LiDAR 기록으로 높이별 점유 지도를 재생하고 경로의 관측 상태를 집계한다."""
import argparse
import base64
import csv
import gzip
import json
import math
from pathlib import Path
import time
from types import SimpleNamespace

from lidar_occupancy import OccupancyGrid
from yongam_lidar_follow import world_points


SCENE_HEIGHTS = (.6, 1.0, 1.4, 1.8)
RENDER_INTERVAL_S = .10


def path_cells(route, index, grid, box):
    """예정 경로를 따라 2.6~12m 구간의 차 폭에 들어오는 칸을 고른다."""
    x0, y0, x1, y1 = box
    points = route[index:]
    resolution = grid.resolution
    output = set()
    path = [[points[0]['x'], points[0]['y']]]
    distance = 0.
    for start, end in zip(points, points[1:]):
        a, b = (start['x'], start['y']), (end['x'], end['y'])
        length = math.dist(a, b)
        if not length:
            continue
        lo, hi = max(0., 2.6-distance), min(length, 12.-distance)
        if hi >= lo:
            c, s = (b[0]-a[0])/length, (b[1]-a[1])/length
            for x in range(max(x0, math.floor((min(a[0], b[0])-1.08)/resolution)),
                           min(x1, math.ceil((max(a[0], b[0])+1.08)/resolution))):
                for y in range(max(y0, math.floor((min(a[1], b[1])-1.08)/resolution)),
                               min(y1, math.ceil((max(a[1], b[1])+1.08)/resolution))):
                    dx, dy = (x+.5)*resolution-a[0], (y+.5)*resolution-a[1]
                    if lo <= dx*c + dy*s <= hi and abs(-dx*s + dy*c) <= 1.08:
                        output.add((x, y))
        path.append([*b])
        distance += length
        if distance >= 12.:
            break
    return output, path


def replay(source):
    grid = OccupancyGrid()
    with gzip.open(source, 'rt', encoding='utf-8') as stream:
        metadata = json.loads(next(stream))
        scene = metadata.get('scene')
        if (metadata.get('version'), scene) not in {(1, 'west'), (2, 'west_truck'), (2, 'west_rear')}:
            raise ValueError('정차 밴 또는 팀 통합 장면의 공간 기록을 지정하세요.')
        route = metadata['route']
        resolution = grid.resolution
        x0, y0, _ = grid.key((min(p['x'] for p in route) - 7,
                              min(p['y'] for p in route) - 8, 0))
        x1, y1, _ = grid.key((max(p['x'] for p in route) + 5,
                              max(p['y'] for p in route) + 8, 0))
        if scene != 'west':
            x0, y0, _ = grid.key((-45., -35., 0.))
            x1, y1, _ = grid.key((12., 40., 0.))
        box = (x0, y0, x1, y1)
        nx = x1 - x0
        levels = [grid.key((0., 0., route[0]['z'] + height))[2] for height in SCENE_HEIGHTS]
        frames, sampled, packet_count = [], [], 0
        previous = -math.inf
        walk_start = stop_start = launch_request = None
        for line in stream:
            tick = json.loads(line)
            sim_s, stamp = tick['sim_s'], tick['stamp']
            if walk_start is None and tick['walker_input']:
                walk_start = sim_s
            if stop_start is None and tick['stop'] and tick['inspection_m_s'] == 0.:
                stop_start = sim_s
            if launch_request is None and tick.get('launch_request'):
                launch_request = sim_s
            for _, scan_time, matrix, encoded in tick['packets']:
                origin = tuple(matrix[i][3] for i in range(3))
                transform = SimpleNamespace(get_matrix=lambda: matrix)
                points = world_points(transform, base64.b64decode(encoded),
                                      (x0*resolution-12, x1*resolution+12, y0*resolution-12, y1*resolution+12),
                                      ground_z=route[0]['z'], height_band=(-4., 5.))
                endpoints = [p for p in points if 2.7**2 <= sum((p[i] - origin[i])**2 for i in range(3)) <= 30.**2]
                grid.observe(scan_time, origin, endpoints)
                packet_count += 1
            if sim_s - previous < RENDER_INTERVAL_S - 1e-5:
                continue
            previous = sim_s
            hits, passed = grid.states(stamp)
            ix = min(len(route)-1, tick['index'])
            corridor, path = path_cells(route, ix, grid, box)
            measurements, layers = [], []
            for height, level in zip(SCENE_HEIGHTS, levels):
                indices = lambda cells: sorted((y-y0)*nx + x-x0 for x, y, z in cells
                                               if z == level and x0 <= x < x1 and y0 <= y < y1)
                layers.append([indices(hits), indices(passed)])
                hit = sum((x, y, level) in hits for x, y in corridor)
                seen = sum((x, y, level) in passed for x, y in corridor)
                measurements.append([hit, seen, len(corridor) - hit - seen])
                sampled.append(dict(sim_s=round(sim_s, 4), height_m=height, occupied=hit,
                                    ray_passed=seen, unknown=len(corridor)-hit-seen))
            frames.append(dict(t=round(sim_s, 4), ego=[tick['ego']['x'], tick['ego']['y'], tick['ego']['yaw']],
                               walker=tick['walker_xy'], stopped=tick['stop'] and tick['inspection_m_s'] == 0.,
                               bike=tick.get('bike_xy'), snow_mode=tick.get('mode'), coverage=tick.get('coverage'),
                               layers=layers, counts=measurements,
                               path=path))
    if not frames or not packet_count:
        raise ValueError('재생할 LiDAR 패킷이 없습니다.')
    events = {}
    summary = source.with_name('summary.json')
    if scene != 'west' and summary.is_file():
        measured = json.loads(summary.read_text(encoding='utf-8'))
        events = {key: measured.get(key) for key in ('motorcycle_launch_s', 'motorcycle_brake_s',
                                                     'walker_brake_s', 'walker_resume_s')}
    return dict(scene=scene, box=box, resolution=resolution, layers=SCENE_HEIGHTS, packet_count=packet_count,
                frames=frames, walker_input_s=walk_start, first_stop_s=stop_start,
                launch_request_s=launch_request, events=events), sampled


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    start = time.perf_counter()
    data, samples = replay(args.source)
    args.output.mkdir(parents=True, exist_ok=False)
    payload = json.dumps(data, separators=(',', ':')).replace('<', '\\u003c')
    template = Path(__file__).resolve().parents[1] / 'ui' / 'occupancy_replay.html'
    (args.output / 'index.html').write_text(template.read_text(encoding='utf-8').replace('__OCCUPANCY_DATA__', payload),
                                          encoding='utf-8')
    with (args.output / 'path-evidence.csv').open('x', newline='', encoding='utf-8-sig') as stream:
        writer = csv.DictWriter(stream, fieldnames=samples[0].keys())
        writer.writeheader()
        writer.writerows(samples)
    summary = {key: data[key] for key in ('scene', 'layers', 'resolution', 'packet_count', 'walker_input_s',
                                        'first_stop_s', 'launch_request_s')}
    summary.update(frames=len(data['frames']), replay_seconds=round(time.perf_counter() - start, 2))
    (args.output / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(args.output / 'index.html')
    print(json.dumps(summary, ensure_ascii=False))


if __name__ == '__main__':
    main()
