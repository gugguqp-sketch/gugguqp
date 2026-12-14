"""눈 시연의 연속 관측과 화면 효과를 별도로 처리한다."""
from collections import deque
from itertools import product
import json
import math
import os
from functools import partial
from lidar_snow_optics import FILTER_EXTINCTION, PROFILES
import random
import time

from serve_yongam_monitor import SNOW_COMMAND
from yongam_lidar_follow import world_points, world_points_array
from yongam_snow_lidar_trial import ATTENUATION, DEMO_FRACTION, process_demo_packet, WeakReturnScale


ANCHOR_STRENGTH = .88


class SnowScanSupport:
    """약한 점은 직전 두 회전의 뚜렷한 표면 관측이 뒷받침할 때만 유지한다."""

    def __init__(self, extinction=0., *, indexed=False):
        self.extinction = extinction
        self.previous = {}
        self.neighbors = tuple(product((-1, 0, 1), repeat=2))
        self.indexed = indexed

    def retain(self, frame, points, discarded=None):
        phase = frame % 3
        prior = self.previous.setdefault(phase, deque(maxlen=2))
        if self.indexed:
            return self.retain_indexed(points, prior, discarded)
        occupied = set()
        retained = []
        for x, y, z, strength, distance in points:
            key = (math.floor(x/.24), math.floor(y/.24), math.floor(z/.24))
            normalized = strength * math.exp((ATTENUATION + 2 * self.extinction) * distance)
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

    def retain_indexed(self, points, prior, discarded):
        import numpy as np

        data = np.asarray(points, dtype=np.float64).reshape(-1, 5)
        height, along, across = np.floor(data[:, :3] / .24).astype(np.int64)[:, [2, 0, 1]].T
        # 관심 구역 100m 안의 각 축을 겹침 없는 정수 키 하나로 표현한다.
        stride = 1 << 16
        keys = (along * stride + across) * stride + height
        strong = data[:, 3] * np.exp((ATTENUATION + 2*self.extinction) * data[:, 4]) >= ANCHOR_STRENGTH
        keep = strong.copy()
        weak = np.flatnonzero(~strong)
        if len(prior) == 2 and weak.size and all(sweep.size for sweep in prior):
            offsets = [(dx*stride + dy)*stride for dx, dy in self.neighbors]
            query = keys[weak, None] + offsets
            supported = np.ones(weak.size, dtype=bool)
            for sweep in prior:
                index = np.searchsorted(sweep, query)
                hits = sweep[np.minimum(index, sweep.size-1)] == query
                supported &= hits.any(axis=1)
            keep[weak] = supported
        prior.append(np.unique(keys[strong]))
        # 셀 검증까지 배열을 유지하고 실제로 쓸 좌표만 한 번 변환한다.
        if discarded is not None:
            discarded.extend(zip(*data[~keep, :3].T.tolist()))
        return list(zip(*data[keep, :3].T.tolist()))


class SnowLidar:
    """합성 눈, 필터와 모니터 전후 비교에 쓸 같은 패킷을 처리한다."""

    def __init__(self, out, mode, seed, *, adaptive=False):
        self.command = out / SNOW_COMMAND
        self.profile = os.environ.get('YONGAM_SNOW_OPTICS') or None
        if self.profile and self.profile not in PROFILES:
            raise ValueError(f'지원하지 않는 강설 조건 {self.profile}')
        self.surface_filter = None
        choice = os.environ.get('YONGAM_SNOW_FILTER')
        self.indexed = choice == 'classic-fast'
        if self.indexed:
            from scipy.spatial import cKDTree  # 주행 시작 전에 사용 가능한지 확인한다.
        self.transform_points = world_points_array if self.indexed and not self.profile else world_points
        if choice == 'surface':
            from lidar_neighbor_filter import CARLA_SURFACE, surface_mask
            self.surface_filter = partial(surface_mask, profile=CARLA_SURFACE)
            self.surface_filter([])  # 첫 주행 프레임 전에 선택 의존성을 불러온다.
        self.extinction = FILTER_EXTINCTION if self.profile else 0.
        self.support = SnowScanSupport(self.extinction, indexed=self.indexed) if mode == 'hybrid' and not self.surface_filter else None
        self.adaptive = WeakReturnScale() if adaptive and not self.profile and not self.surface_filter else None
        self.preview = deque(maxlen=3)
        self.stats = dict(mode=mode, initial_mode=mode, seed=seed, optical_profile=self.profile, fraction=None if self.profile else DEMO_FRACTION,
                          filter_request_id=None, filter_switches=[], packets=0, snow_points=0,
                          removed_snow_points=0, removed_scene_points=0, processing_total_ms=0.,
                          point_support=True, sweep_support=self.support is not None, visible_snow_samples=0,
                          filter_algorithm='surface' if self.surface_filter else 'intensity',
                          indexed_radius=self.indexed and not self.profile,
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
        self.support = SnowScanSupport(self.extinction, indexed=self.indexed) if enabled and not self.surface_filter else None
        self.stats.update(mode=mode, sweep_support=self.support is not None)
        self.stats['filter_switches'].append(dict(sim_s=now, mode=mode))
        if self.adaptive is not None:
            self.adaptive=WeakReturnScale()
            self.stats.pop('weak_fraction',None)
            self.stats.pop('radius_scale',None)
        self.preview.clear()
        return True

    def process(self, frame, transform, raw, roi, ground_z=0.):
        start = time.perf_counter()
        stats = self.stats
        raw, counts, discarded = process_demo_packet(raw, stats['mode'], stats['seed'] + stats['packets'], self.profile,
                                                     surface_filter=self.surface_filter, indexed=self.indexed, adaptive=self.adaptive)
        if self.adaptive and stats['mode']=='hybrid' and self.adaptive.ratio is not None:
            stats.update(weak_fraction=round(self.adaptive.ratio,4),radius_scale=round(self.adaptive.scale,4))
        stats['packets'] += 1
        for key, value in counts.items():
            stats[key] = stats.get(key, 0) + value
        if self.support is not None and self.transform_points is world_points_array:
            points = world_points_array(transform, raw, roi, ground_z, (-2.5, 3.3),
                                        with_strength=True, as_array=True)
        else:
            points = self.transform_points(transform, raw, roi, ground_z, (-2.5, 3.3),
                                           with_strength=self.support is not None)
        removed = self.transform_points(transform, discarded, roi, ground_z, (.3, 3.3)) if discarded else []
        threshold = ground_z + .3
        if self.support is not None:
            rejected_late = []
            points = self.support.retain(frame, points, rejected_late)
            stats['discarded_without_sweep_support'] += len(rejected_late)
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

    def __init__(self, seed, *, count=94, aspect=4/3):
        import carla
        self.color = carla.Color(1, 1, 1)
        self.location = carla.Location
        self.vertical_span = 1.74 / aspect
        rng = random.Random(seed + 149)
        self.particles = [
            (rng.random(), rng.random(), rng.uniform(2.4, 8.), rng.uniform(.12, .26),
             rng.uniform(.022, .062), rng.uniform(.015, .030))
            for _ in range(count)
        ]

    def draw(self, debug, camera, now, phase, *, lifetime=.15):
        matrix = camera.get_matrix()
        flakes = self.particles[phase::2]
        for start_u, start_v, depth, fall, drift, size in flakes:
            # 화면에 들어오는 시야각 안에서 가까운 눈발과 먼 눈발을 함께 보여 준다.
            u = ((start_u + drift * now) % 1. - .5) * 1.74
            v = ((start_v - fall * now) % 1. - .5) * self.vertical_span
            y, z = depth * u, depth * v
            location = self.location(*[
                row[0]*depth + row[1]*y + row[2]*z + row[3] for row in matrix[:3]
            ])
            debug.draw_point(location, size=size, color=self.color, life_time=lifetime, persistent_lines=False)
        return len(flakes)
