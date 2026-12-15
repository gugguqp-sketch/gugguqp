"""최근 LiDAR 관측을 CARLA에서 예정 경로 위에 표시한다."""
from collections import deque
from itertools import islice
import math

import carla

from lidar_occupancy import OccupancyGrid, crossed_cells
from replay_lidar_occupancy import path_cells


class RoadOccupancy:
    resolution = .60
    update_s = .20
    max_marks = 62
    # 다른 용암 맵 표시와 같은 낮은 색 값으로 CARLA 디버그 광량을 맞춘다.
    colors = {'hit': (1, 0, 0), 'passed': (0, 1, 1), 'unknown': (1, 1, 1)}

    def __init__(self, debug):
        self.debug = debug
        self.grid = OccupancyGrid(resolution=self.resolution)
        self.packets = deque(maxlen=12)
        self.next_update = 0.
        self.updates = 0
        self.marks = dict.fromkeys(self.colors, 0)
        self.latest = None
        self.palette = {state: carla.Color(*rgb) for state, rgb in self.colors.items()}
        self.diamond_rotation = carla.Rotation(yaw=45.)
        self.diamond_extent = carla.Vector3D(.175, .175, .004)

    def measure(self, stamp, location, points):
        self.packets.append((stamp, (location.x, location.y, location.z), points))

    def draw(self, now, stamp, route, index, ego):
        if now + 1e-6 < self.next_update:
            return
        self.next_update = now + self.update_s
        # 차량 앞 2.6~12 m 중 차 폭 안에 있는 칸만 표시한다.
        x, y, _ = self.grid.key((ego['x'], ego['y'], 0.))
        radius = math.ceil(12. / self.resolution) + 2
        corridor, _ = path_cells(route, index, self.grid, (x-radius, y-radius, x+radius+1, y+radius+1))
        cells = sorted(corridor, key=lambda cell: (math.hypot(cell[0]-x, cell[1]-y), cell))[:self.max_marks]
        if not cells:
            self.latest = None
            return
        height = route[index]['z']
        level = self.grid.key((0., 0., height + 1.4))[2]
        hits, passed = set(), set()
        for captured, origin, points in self.packets:
            age = stamp - captured
            if age > self.grid.ray_lifetime + 1e-6:
                continue
            if age <= self.grid.hit_lifetime + 1e-6:
                for point in points:
                    if level * self.resolution <= point[2] < (level + 1) * self.resolution:
                        col, row, _ = self.grid.key(point[:3])
                        if (col, row) in corridor:
                            hits.add((col, row))
            # 패킷별 최대 약 64개 광선만 따라간다. 나머지 칸은 관측 근거 없음으로 남긴다.
            stride = max(1, math.ceil(len(points) / 64))
            offset = self.updates % stride
            for point in islice(points, offset, None, stride):
                end = point[:3]
                if not 2.7 <= math.dist(origin, end) <= 30.:
                    continue
                for col, row, z in crossed_cells(origin, end, self.resolution):
                    if z == level and (col, row) in corridor:
                        passed.add((col, row))
        counts = dict.fromkeys(self.colors, 0)
        for col, row in cells:
            cell = (col, row)
            kind = 'hit' if cell in hits else 'passed' if cell in passed else 'unknown'
            cx, cy = (col + .5) * self.resolution, (row + .5) * self.resolution
            # 얇은 평면 사각형을 45도 돌려, 가운데 경로가 보이는 마름모 테두리로 그린다.
            diamond = carla.BoundingBox(carla.Location(cx, cy, height+.17), self.diamond_extent)
            stroke = .047 if kind == 'hit' else .017 if kind == 'unknown' else .030
            self.debug.draw_box(diamond, self.diamond_rotation, stroke, self.palette[kind], self.update_s+.015, False)
            counts[kind] += 1
        self.latest = dict(sim_s=now, cells=len(cells), **counts)
        for kind, count in counts.items():
            self.marks[kind] += count
        self.updates += 1

    def summary(self):
        return dict(updates=self.updates, marks=self.marks, cell_m=self.resolution, interval_s=self.update_s)
