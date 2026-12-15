"""LiDAR가 만난 표면, 통과한 공간, 관측되지 않은 공간을 3D 칸으로 구분한다."""
from itertools import islice
import math


def crossed_cells(start, end, resolution):
    """광선이 시작점에서 끝점 직전까지 지나는 칸을 순서대로 반환한다."""
    cell = [math.floor(value / resolution) for value in start]
    last = [math.floor(value / resolution) for value in end]
    direction = [b - a for a, b in zip(start, end)]
    steps = [(d > 0.) - (d < 0.) for d in direction]
    increments = [resolution / abs(d) if d else math.inf for d in direction]
    boundaries = [(resolution * (c + (s > 0)) - a) / d if d else math.inf
                  for a, c, d, s in zip(start, cell, direction, steps)]
    while cell != last:
        crossing = min(t for i, t in enumerate(boundaries) if cell[i] != last[i])
        # 경계에서 동시에 넘어가는 축을 같이 옮긴다. 모서리만 닿은 칸은 제외한다.
        if crossing > 0.:
            yield tuple(cell)
        for i, time in enumerate(boundaries):
            if cell[i] != last[i] and time <= crossing + 1e-10:
                cell[i] += steps[i]
                boundaries[i] += increments[i]


class OccupancyGrid:
    def __init__(self, *, resolution=.4, hit_lifetime=.20, ray_lifetime=.30):
        self.resolution = resolution
        self.hit_lifetime = hit_lifetime
        self.ray_lifetime = ray_lifetime
        self.last_hit = {}
        self.last_pass = {}

    def key(self, point):
        return tuple(math.floor(value / self.resolution) for value in point)

    def observe(self, stamp, origin, endpoints, *, ray_stride=4):
        for point in endpoints:
            self.last_hit[self.key(point)] = stamp
        # 모든 수신점은 표면 증거로 쓰고, 광선 통과 칸은 일부 광선으로 보수적으로 표본화한다.
        for point in islice(endpoints, 0, None, ray_stride):
            for cell in crossed_cells(origin, point, self.resolution):
                self.last_pass[cell] = stamp

    def states(self, stamp):
        self.last_hit = {key: t for key, t in self.last_hit.items()
                         if stamp - t <= self.hit_lifetime}
        self.last_pass = {key: t for key, t in self.last_pass.items()
                          if stamp - t <= self.ray_lifetime}
        # 유효한 반사점이 있으면 같은 칸을 지난 광선보다 우선한다.
        return self.last_hit.keys(), self.last_pass.keys() - self.last_hit.keys()
