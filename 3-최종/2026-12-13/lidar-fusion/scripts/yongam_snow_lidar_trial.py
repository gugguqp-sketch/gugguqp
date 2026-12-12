"""CARLA XYZI 관측에 합성 눈 반사점을 넣고 점군 필터를 비교한다."""
import argparse
from collections import defaultdict
import csv
from itertools import product
import json
import math
from pathlib import Path
from queue import SimpleQueue
import random
import statistics
import struct
import time


ATTENUATION = .004
LEVELS = (0., .05, .15, .30)
DEMO_FRACTION = .15
POINT = struct.Struct("<ffff")
METHODS = ('raw', 'intensity_only', 'radius_only', 'hybrid')
LOW_INTENSITY = .55
VERY_WEAK_INTENSITY = .16
RADIUS_CAP_M = 1.5
MIN_NEIGHBORS = 4
SURFACE_SCALE = .60  # 약한 점의 표면 지지를 찾는 안쪽 반경 비율
SENSOR = dict(channels=32, range=45, points_per_second=64000, rotation_frequency=10,
              upper_fov=5, lower_fov=-28, sensor_tick=0, atmosphere_attenuation_rate=ATTENUATION,
              noise_stddev=0, dropoff_general_rate=0, dropoff_zero_intensity=0)


def range_m(point):
    return math.hypot(*point[:3])


def radius_mask(points, queries, excluded=(), *, limit=RADIUS_CAP_M,
                intercept=.35, slope=.035, minimum=MIN_NEIGHBORS):
    """3D 거리 내 주변 점을 센다. 질의점 자체는 이웃에서 뺀다."""
    excluded = set(excluded)
    coordinates = [point[:3] for point in points]
    cells = defaultdict(list)
    for i, point in enumerate(coordinates):
        if i not in excluded:
            cell = tuple(math.floor(value / limit) for value in point)
            cells[cell].append(i)

    answer = {}
    for i in queries:
        point = coordinates[i]
        radius = min(limit, intercept + slope * math.hypot(*point))
        search_ranges = [range(math.floor((value - radius) / limit),
                               math.floor((value + radius) / limit) + 1) for value in point]
        neighbors = 0
        for cell in product(*search_ranges):
            for j in cells.get(cell, ()):
                if i != j and math.dist(point, coordinates[j]) <= radius:
                    neighbors += 1
                if neighbors >= minimum:
                    break
            if neighbors >= minimum:
                break
        answer[i] = neighbors >= minimum
    return answer


def filter_mask(points, method, extra_extinction=0., *, indexed=False, adaptive=None):
    if method == 'raw':
        return [True] * len(points)
    if method == 'radius_only':
        return list(radius_mask(points, range(len(points))).values())
    signal = [point[3] * math.exp((ATTENUATION + 2 * extra_extinction) * range_m(point)) for point in points]
    keep = [value >= LOW_INTENSITY for value in signal]
    if method == 'intensity_only':
        return keep
    scale = adaptive.update(len(keep)-sum(keep),len(keep)) if adaptive is not None else 1.
    very_weak = {i for i, value in enumerate(signal) if value < VERY_WEAK_INTENSITY}
    uncertain = [i for i, value in enumerate(keep) if not value and i not in very_weak]
    if not uncertain:
        return keep
    if indexed:
        from lidar_neighbor_filter import indexed_radius_mask
        neighbors = indexed_radius_mask(points, uncertain, very_weak, cap=RADIUS_CAP_M*scale,
                                        base=.35*scale, slope=.035*scale, minimum=MIN_NEIGHBORS)
    else:
        neighbors = radius_mask(points, uncertain, excluded=very_weak, limit=RADIUS_CAP_M*scale, intercept=.35*scale, slope=.035*scale)
    if adaptive is not None:
        # 얇은 표면은 약한 점 주변에 가까운 이웃 두 개만 잡힐 수 있다.
        sparse = [i for i in uncertain if not neighbors[i]]
        if sparse:
            neighbors.update(radius_mask(points,sparse,excluded=very_weak,limit=RADIUS_CAP_M*SURFACE_SCALE,
                                         intercept=.35*SURFACE_SCALE,slope=.035*SURFACE_SCALE,minimum=2))
    for i, dense in neighbors.items():
        keep[i] = dense
    return keep


def add_snow(clean, labels, fraction, seed):
    """일부 실제 광선의 반환점을 더 가까운 합성 반사점으로 바꾼다."""
    rng = random.Random(seed)
    replaced = set(rng.sample(range(len(clean)), round(len(clean) * fraction)))
    points, truth = [], []
    for i, point in enumerate(clean):
        x, y, z, strength = point
        if i in replaced:
            distance = range_m(point)
            factor = rng.uniform(min(.9, 2.5 / distance), .93)
            # 반사강도가 겹치는 밝은 눈과 약한 표면도 시험에 포함한다.
            reflectance = rng.uniform(.45, .85) if rng.random() < .18 else rng.uniform(.05, .55)
            strength = reflectance * math.exp(-ATTENUATION * distance * factor)
            points.append((x * factor, y * factor, z * factor, strength))
            truth.append('snow')
        else:
            if fraction and rng.random() < .08:
                strength *= rng.uniform(.12, .60)
            points.append((x, y, z, strength))
            truth.append(labels[i])
    return points, truth


class WeakReturnScale:
    """거리 보정 후 약한 반사점 비율을 평활화한다. 눈 라벨은 입력받지 않는다."""
    def __init__(self):
        self.ratio = None
        self.scale = 1.

    def update(self, weak, total):
        if total >= 128:
            fraction = weak/total
            self.ratio = fraction if self.ratio is None else .85*self.ratio+.15*fraction
            self.scale = max(.75, min(1., 1.-1.6*(self.ratio-.10)))
        return self.scale


def process_demo_packet(raw, mode, seed, optical_profile=None, *, surface_filter=None, indexed=False, adaptive=None):
    """눈 합성을 기존 주행의 XYZI 데이터 형식으로 되돌린다."""
    if indexed and not optical_profile and surface_filter is None and mode in ('raw', 'hybrid', 'intensity_only'):
        return process_indexed_packet(raw, mode, seed, adaptive=adaptive)
    clean = [point for point in POINT.iter_unpack(raw)
             if all(math.isfinite(value) for value in point) and range_m(point) > 2.5]
    if optical_profile:
        from lidar_snow_optics import optical_filter, optical_scan
        points, labels, optics = optical_scan(clean, ['scene'] * len(clean), optical_profile, seed)
        keep = surface_filter(points) if mode == 'hybrid' and surface_filter else optical_filter(points, mode)
    else:
        points, labels = add_snow(clean, ['scene'] * len(clean), DEMO_FRACTION, seed)
        keep = surface_filter(points) if mode == 'hybrid' and surface_filter else filter_mask(points, mode, indexed=indexed, adaptive=adaptive)
        optics = {}
    packed = b''.join(POINT.pack(*point) for point, kept in zip(points, keep) if kept)
    discarded = b''.join(POINT.pack(*point) for point, kept in zip(points, keep) if not kept)
    removed = sum(not kept and label == 'snow' for label, kept in zip(labels, keep))
    counts = dict(snow_points=labels.count('snow'), removed_snow_points=removed,
                  removed_scene_points=len(keep) - sum(map(bool, keep)) - removed)
    return packed, {**counts, **optics}, discarded


def process_indexed_packet(raw, mode, seed, *, adaptive=None):
    """같은 합성 눈과 필터를 배열 연산으로 적용한다."""
    import numpy as np
    from scipy.spatial import cKDTree

    values = np.frombuffer(raw, dtype='<f4').reshape(-1, 4).astype(np.float64)
    ranges = np.sqrt(np.einsum('ij,ij->i', values[:, :3], values[:, :3]))
    clean = np.isfinite(values).all(axis=1) & (ranges > 2.5)
    values, ranges = values[clean], ranges[clean]
    rng = random.Random(seed)
    snow_ids = set(rng.sample(range(len(values)), round(len(values) * DEMO_FRACTION)))
    replaced = sorted(snow_ids)
    snow_distances = map(lambda xyz: math.hypot(*xyz), values[replaced, :3].tolist())
    weakened, weak_factors, snow_factors, snow_strengths = [], [], [], []
    for i in range(len(values)):
        if i in snow_ids:
            # 기존 난수 호출 순서를 지켜 같은 시드에서 같은 입력을 만든다.
            distance = next(snow_distances)
            factor = rng.uniform(min(.9, 2.5 / distance), .93)
            reflectance = rng.uniform(.45, .85) if rng.random() < .18 else rng.uniform(.05, .55)
            snow_factors.append(factor)
            snow_strengths.append(reflectance * math.exp(-ATTENUATION * distance * factor))
        elif rng.random() < .08:
            weakened.append(i)
            weak_factors.append(rng.uniform(.12, .60))
    values[weakened, 3] *= weak_factors
    values[replaced, :3] *= np.asarray(snow_factors).reshape(-1, 1)
    values[replaced, 3] = snow_strengths
    ranges[replaced] *= snow_factors
    keep = np.ones(len(values), dtype=bool)
    if mode != 'raw':
        signal = values[:, 3] * np.exp(ATTENUATION * ranges)
        keep = signal >= LOW_INTENSITY
        if mode == 'hybrid':
            scale = adaptive.update(len(keep)-int(np.count_nonzero(keep)), len(keep)) if adaptive is not None else 1.
            eligible = signal >= VERY_WEAK_INTENSITY
            uncertain = np.flatnonzero(eligible & ~keep)
            if uncertain.size and np.count_nonzero(eligible) > (2 if adaptive is not None else MIN_NEIGHBORS):
                xyz = values[:, :3]
                tree = cKDTree(xyz[eligible])
                ranks = [MIN_NEIGHBORS+1,3] if adaptive is not None else [MIN_NEIGHBORS+1]
                distances, _ = tree.query(xyz[uncertain], k=ranks)
                radii = np.minimum(RADIUS_CAP_M, .35 + .035 * ranges[uncertain])
                keep[uncertain] = distances[:, 0] <= radii*scale
                if adaptive is not None:
                    keep[uncertain] |= distances[:,1] <= radii*SURFACE_SCALE
        elif mode != 'intensity_only':
            raise ValueError(f'지원하지 않는 점군 처리 방식: {mode}')
    raw = values.astype('<f4')
    removed_snow = len(replaced) - int(np.count_nonzero(keep[replaced]))
    counts = dict(snow_points=len(replaced), removed_snow_points=removed_snow,
                  removed_scene_points=len(keep) - int(np.count_nonzero(keep)) - removed_snow)
    return raw[keep].tobytes(), counts, raw[~keep].tobytes()


def capture(out, frames):
    import carla
    from carla_trial_cleanup import cleanup_owned
    from yongam_north_occlusion_trial import MAP, spawn

    client = carla.Client('localhost', 2000)
    client.set_timeout(10)
    world = client.get_world()
    old = world.get_settings()
    if old.synchronous_mode or any(actor.type_id.startswith(('vehicle.', 'walker.', 'sensor.'))
                                  for actor in world.get_actors()):
        raise RuntimeError('실행 중인 시연을 먼저 종료하세요')
    if world.get_map().to_opendrive() != MAP.read_text():
        raise RuntimeError('bash run_demo.sh prepare-signal 로 용암 지도를 먼저 준비하세요')
    owned = []
    packets = SimpleQueue()
    scans = []
    try:
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = .1
        world.apply_settings(settings)
        car = spawn(world, owned, 'vehicle.tesla.model3',
                    carla.Transform(carla.Location(1.65, 10.2, .25), carla.Rotation(yaw=-90)), 'vehicle')
        car.set_simulate_physics(False)
        pedestrian = spawn(world, owned, 'walker.pedestrian.0001',
                           carla.Transform(carla.Location(2.75, 18.2, .85)), 'pedestrian')
        pedestrian.apply_control(carla.WalkerControl(speed=0.))
        blueprint = world.get_blueprint_library().find('sensor.lidar.ray_cast')
        for key, value in SENSOR.items():
            blueprint.set_attribute(key, str(value))
        lidar = world.spawn_actor(blueprint,
                                 carla.Transform(carla.Location(1.65, 29.5, 2.2), carla.Rotation(yaw=-90)))
        owned.append(('lidar', lidar))
        lidar.listen(lambda packet: packets.put(packet))
        for sample in range(frames + 3):
            frame = world.tick(10)
            packet = packets.get(timeout=10)
            while packet.frame < frame:
                packet = packets.get(timeout=10)
            if packet.frame != frame:
                raise RuntimeError('LiDAR 패킷과 CARLA 프레임 불일치')
            if sample < 3:
                continue
            # 차체·보행자 영역은 결과 채점에만 쓴다.
            boxes = []
            for name, actor in (('vehicle', car), ('pedestrian', pedestrian)):
                box = actor.bounding_box
                extent = carla.Vector3D(box.extent.x + .12, box.extent.y + .12, box.extent.z + .12)
                boxes.append((name, carla.BoundingBox(box.location, extent), actor.get_transform()))
            points, labels = [], []
            for x, y, z, intensity in struct.iter_unpack('<ffff', packet.raw_data):
                if not (2.5 < x < 45 and abs(y) < x and -2.45 < z < 1.5):
                    continue
                location = packet.transform.transform(carla.Location(x, y, z))
                label = next((name for name, box, transform in boxes if box.contains(location, transform)), 'other')
                points.append((x, y, z, intensity))
                labels.append(label)
            if not points:
                raise RuntimeError('전방 관심 구역에 LiDAR 측정점이 없습니다')
            scans.append((frame, points, labels))
    finally:
        cleanup_owned(client, world, owned, old, out / 'cleanup.json')
    return scans


def frame_metrics(keep, labels, clear_labels, sample, fraction, method, elapsed_ms):
    counts = dict(frame=sample, snow_fraction=fraction, method=method, elapsed_ms=elapsed_ms)
    for name in ('snow', 'clean', 'vehicle', 'pedestrian'):
        indices = [i for i, label in enumerate(labels) if (label != 'snow' if name == 'clean' else label == name)]
        counts[name + '_input'] = len(indices)
        counts[name + '_kept'] = sum(keep[i] for i in indices)
    counts.update(clear_reference=len(clear_labels), vehicle_reference=clear_labels.count('vehicle'),
                  pedestrian_reference=clear_labels.count('pedestrian'))
    return counts


def write_rows(path, rows):
    with path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def aggregate(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[row['snow_fraction'], row['method']].append(row)
    results = []
    for (fraction, method), group in groups.items():
        result = dict(snow_fraction=fraction, method=method, frames=len(group),
                      median_ms=round(statistics.median(r['elapsed_ms'] for r in group), 3))
        for name in ('snow', 'clean', 'vehicle', 'pedestrian'):
            total = sum(r[name + '_input'] for r in group)
            kept = sum(r[name + '_kept'] for r in group)
            result[name + '_input'] = total
            result[name + ('_removed_pct' if name == 'snow' else '_retained_pct')] = (
                round(100 * ((total - kept) if name == 'snow' else kept) / total, 2) if total else None)
            if name != 'snow':
                reference = sum(r['clear_reference' if name == 'clean' else name + '_reference'] for r in group)
                result[name + '_relative_to_clear_pct'] = round(100 * kept / reference, 2) if reference else None
        results.append(result)
    return results


def point_figure(path, panels):
    width, height, panel_width = 1040, 420, 330
    colors = dict(other='#678392', vehicle='#1b7eac', pedestrian='#247855', snow='#da5d37')
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
           '<rect width="100%" height="100%" fill="#fff"/>',
           '<g font-family="sans-serif" font-size="14" fill="#172730">',
           '<text x="18" y="26" font-size="18">CARLA LiDAR · synthetic snowfall benchmark</text>']
    for j, (title, points, labels) in enumerate(panels):
        left = 18 + j * 343
        svg.append(f'<text x="{left}" y="58" font-weight="bold">{title}</text>')
        svg.append(f'<rect x="{left}" y="72" width="{panel_width}" height="294" fill="#f2f6f8" stroke="#dae2e5"/>')
        for d in (10, 20, 30, 40):
            row_y = 366 - d / 45 * 294
            svg.append(f'<line x1="{left}" y1="{row_y:.1f}" x2="{left+panel_width}" y2="{row_y:.1f}" stroke="#d8e2e6"/>')
            svg.append(f'<text x="{left+5}" y="{row_y-4:.1f}" font-size="10">{d} m</text>')
        for (x, y, z, _), label in zip(points, labels):
            if abs(y) > 16 or z < -1.9:
                continue
            px, py = left + (y+16)/32 * panel_width, 366 - x/45 * 294
            svg.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="1.35" fill="{colors[label]}" opacity=".8"/>')
    svg.append('<text x="18" y="400" fill="#da5d37">Orange: injected snow (evaluation labels only)</text>')
    svg.append('<text x="390" y="400" fill="#1b7eac">Blue: vehicle region</text>'
               '<text x="570" y="400" fill="#247855">Green: pedestrian region</text></g></svg>')
    path.write_text('\n'.join(svg), encoding='utf-8')


def run(out, frames, seed):
    out.mkdir(parents=True, exist_ok=False)
    scans = capture(out, frames)
    rows = []
    for index, (sample, clean, labels) in enumerate(scans):
        for fraction in LEVELS:
            points, truth = add_snow(clean, labels, fraction, seed + index)
            for method in METHODS:
                start = time.perf_counter()
                keep = filter_mask(points, method)
                elapsed = 1000 * (time.perf_counter() - start)
                rows.append(frame_metrics(keep, truth, labels, sample, fraction, method, elapsed))
                if index == 0 and fraction == .15 and method == 'hybrid':
                    retained = [(point, label) for point, label, kept in zip(points, truth, keep) if kept]
                    point_figure(out / 'comparison.svg', (
                        ('Clear CARLA input', clean, labels), ('15% synthetic snow', points, truth),
                        ('Intensity + radius filter', [point for point, _ in retained], [label for _, label in retained]),
                    ))
                    write_rows(out / 'sample_xyzi.csv', [
                        dict(x=p[0], y=p[1], z=p[2], intensity=p[3], evaluation_label=label, hybrid_kept=kept)
                        for p, label, kept in zip(points, truth, keep)
                    ])
    summary = aggregate(rows)
    write_rows(out / 'per_frame.csv', rows)
    write_rows(out / 'summary.csv', summary)
    (out / 'summary.json').write_text(json.dumps(dict(
        scope='CARLA 0.9.15 stationary scene with synthetic snow ray replacements',
        sensor=SENSOR, frames=frames, seed=seed, snow_fractions=LEVELS, candidate_strength=LOW_INTENSITY,
        strongest_rejection_threshold=VERY_WEAK_INTENSITY, minimum_neighbors=MIN_NEIGHBORS,
        radius_cap_m=RADIUS_CAP_M, metrics=summary,
    ), indent=2), encoding='utf-8')
    for row in summary:
        if row['snow_fraction'] == .15:
            print(row, flush=True)
    print(out, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--frames', type=int, default=8)
    parser.add_argument('--seed', type=int, default=72)
    args = parser.parse_args()
    if args.frames < 1:
        parser.error('--frames는 1 이상이어야 합니다')
    run(args.output, args.frames, args.seed)
