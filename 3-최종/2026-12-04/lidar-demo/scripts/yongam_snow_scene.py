"""눈 시연의 연속 관측과 화면 효과를 별도로 처리한다."""
from collections import deque
from itertools import product
import json
import math
import random
import time

from serve_yongam_monitor import SNOW_COMMAND
from yongam_lidar_follow import world_points
from yongam_snow_lidar_trial import ATTENUATION, DEMO_FRACTION, process_demo_packet


ANCHOR_STRENGTH = .88


class SnowScanSupport:
    """약한 점은 직전 두 회전의 뚜렷한 표면 관측이 뒷받침할 때만 유지한다."""

    def __init__(self):
        self.previous = {}
        self.neighbors = tuple(product((-1, 0, 1), repeat=2))

    def retain(self, frame, points, discarded=None):
        phase = frame % 3
        prior = self.previous.setdefault(phase, deque(maxlen=2))
        occupied = set()
        retained = []
        for x, y, z, strength, distance in points:
            key = (math.floor(x/.24), math.floor(y/.24), math.floor(z/.24))
            normalized = strength * math.exp(ATTENUATION * distance)
            if normalized >= ANCHOR_STRENGTH:
                occupied.add(key)
                retained.append((x, y, z))
            elif len(prior) == 2:
                offsets = [(key[0]+dx, key[1]+dy, key[2]) for dx, dy in self.neighbors]
                if all(any(cell in sweep for cell in offsets) for sweep in prior):
                    retained.append((x, y, z))
                    continue
                if discarded is not None:
                    discarded.append((x, y, z))
            elif discarded is not None:
                discarded.append((x, y, z))
        prior.append(occupied)
        return retained


class SnowLidar:
    """합성 눈, 필터와 모니터 전후 비교에 쓸 같은 패킷을 처리한다."""

    def __init__(self, out, mode, seed):
        self.command = out / SNOW_COMMAND
        self.support = SnowScanSupport() if mode == 'hybrid' else None
        self.preview = deque(maxlen=3)
        self.stats = dict(mode=mode, initial_mode=mode, seed=seed, fraction=DEMO_FRACTION,
                          filter_request_id=None, filter_switches=[], packets=0, snow_points=0,
                          removed_snow_points=0, removed_scene_points=0, processing_total_ms=0.,
                          point_support=True, sweep_support=mode == 'hybrid', visible_snow_samples=0,
                          discarded_without_sweep_support=0)

    def poll(self, now):
        try:
            command = json.loads(self.command.read_bytes())
        except (OSError, ValueError):
            return False
        if not isinstance(command, dict):
            return False
        request_id, enabled = command.get('request_id'), command.get('enabled')
        if not request_id or request_id == self.stats['filter_request_id'] or type(enabled) is not bool:
            return False
        self.stats['filter_request_id'] = request_id
        mode = 'hybrid' if enabled else 'raw'
        if mode == self.stats['mode']:
            return False
        self.stats.update(mode=mode, sweep_support=enabled)
        self.stats['filter_switches'].append(dict(sim_s=now, mode=mode))
        self.support = SnowScanSupport() if enabled else None
        self.preview.clear()
        return True

    def process(self, frame, transform, raw, roi, ground_z=0.):
        start = time.perf_counter()
        stats = self.stats
        raw, counts, discarded = process_demo_packet(raw, stats['mode'], stats['seed'] + stats['packets'])
        stats['packets'] += 1
        for key, value in counts.items():
            stats[key] += value
        points = world_points(transform, raw, roi, ground_z, (-2.5, 3.3), with_strength=self.support is not None)
        removed = []
        threshold = ground_z + .3
        if self.support is not None:
            rejected_late = []
            points = self.support.retain(frame, points, rejected_late)
            stats['discarded_without_sweep_support'] += len(rejected_late)
            removed = world_points(transform, discarded, roi, ground_z, (.3, 3.3))
            removed.extend(point for point in rejected_late if point[2] > threshold)
        stride = max(1, math.ceil(len(removed) / 48))
        self.preview.append((sum(p[2] > threshold for p in points), len(removed), removed[::stride]))
        stats['processing_total_ms'] += (time.perf_counter() - start) * 1000
        return points

    def monitor_fields(self):
        fields = dict(snow=dict(self.stats))
        if self.preview:
            fields['snow_preview'] = dict(retained=sum(batch[0] for batch in self.preview),
                                          removed=sum(batch[1] for batch in self.preview),
                                          points=[point for batch in self.preview for point in batch[2]])
        return fields


class FallingSnow:
    """카메라 앞에 그리는 소형 눈발. 센서 데이터와 주행에는 영향을 주지 않는다."""

    def __init__(self, seed):
        import carla
        self.color = carla.Color(1, 1, 1)
        self.location = carla.Location
        rng = random.Random(seed + 149)
        self.particles = [
            (rng.random(), rng.random(), rng.uniform(3., 11.), rng.uniform(.12, .28),
             rng.uniform(.022, .062), rng.uniform(.015, .030))
            for _ in range(94)
        ]

    def draw(self, debug, camera, now, phase):
        matrix = camera.get_matrix()
        flakes = self.particles[phase::2]
        for start_u, start_v, depth, fall, drift, size in flakes:
            u = ((start_u + drift * now) % 1. - .5) * 2.12
            v = ((start_v - fall * now) % 1. - .5) * 1.61
            y, z = depth * u, depth * v
            location = self.location(*[
                row[0]*depth + row[1]*y + row[2]*z + row[3] for row in matrix[:3]
            ])
            debug.draw_point(location, size=size, color=self.color, life_time=.15, persistent_lines=False)
        return len(flakes)
