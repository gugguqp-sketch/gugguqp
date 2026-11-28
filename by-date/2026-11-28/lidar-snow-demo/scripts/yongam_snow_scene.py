"""눈 시연의 연속 관측과 화면 효과를 별도로 처리한다."""
from collections import deque
from itertools import product
import math
import random

from yongam_snow_lidar_trial import ATTENUATION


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
