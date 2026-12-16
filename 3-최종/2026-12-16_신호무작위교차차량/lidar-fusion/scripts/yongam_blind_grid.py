"""서쪽 직선의 차도 옆 가림. CARLA 객체 정답이나 배치 좌표를 읽지 않는다."""
import math
from collections import deque

from lidar_occupancy import OccupancyGrid
from yongam_side_entry import stationary_edges


class BlindGrid:
    """정차 물체 너머 1.8 x 1.8 m를 도로 표시와 같은 0.6 m 격자로 검사한다."""
    def __init__(self):
        self.grid = OccupancyGrid(resolution=.6)
        self.scans = deque(maxlen=8)
        self.edge = None
        self.rear_x = None
        self.rear_stamp = -math.inf
        self.last = self.checked = -math.inf
        self.clear_count = 0
        self.seen = None
        self.hidden = False
        self.latest = {}

    def measure(self, stamp, location, points):
        self.scans.append((stamp, (location.x, location.y, location.z), points))

    def inspect(self, x, y):
        # 각 칸 중앙의 x 평면까지 실제로 도달한 광선만 통과 증거로 사용.
        # 물체에 닿은 점은 빈 공간의 증거가 아니다.
        size = self.grid.resolution
        col, row, level = self.grid.key((x, y, 1.4))
        planes = [(col-i-.5)*size for i in range(3)]
        bottom = (row-3)*size
        passed = set()
        stamp = self.scans[-1][0]
        for t, (ox, oy, oz), points in self.scans:
            if stamp-t > .095:
                continue
            for point in points:
                px, py, pz = point[:3]
                if px >= planes[0] or py >= row*size or px >= ox:
                    continue
                for j, plane in enumerate(planes):
                    if px >= plane or ox <= plane:
                        continue
                    u = (plane-ox)/(px-ox)
                    lateral = oy+u*(py-oy)
                    if bottom <= lateral < row*size and (level-1)*size <= oz+u*(pz-oz) < (level+1)*size:
                        passed.add((j, math.floor(lateral/size)))
        return len(passed)

    def limit(self, now, ego, tracks, target):
        self.latest = dict(active=False)
        if abs(abs(ego['yaw'])-180.) > 5:
            self.edge = self.rear_x = None
            return target
        # 옆면이 드러나기 전에는 충분히 넓고 높은 정지 물체의 뒷면까지의
        # 거리로 접근 속도를 정한다. 차량 종류나 실제 길이는 사용하지 않는다.
        rear = [ego['x']-t['hi'][0] for t in tracks
                if t['observed'] and t['hits'] >= 6 and t['velocity_confirmed']
                and math.hypot(t['vx'], t['vy']) < .8
                and 1.4 < ego['y']-t['hi'][1] < 3.6
                and 1.2 <= t['hi'][1]-t['lo'][1] <= 3.
                and t['hi'][2]-t['lo'][2] > 1.
                and 0 < ego['x']-t['hi'][0] <= 18.]
        original = target
        if rear:
            self.rear_x = ego['x']-min(rear)
            self.rear_stamp = now
        # 옆면과 뒷면이 합쳐져 추적 ID가 바뀌더라도 잠깐 가속하지 않는다.
        if self.rear_x is not None and now-self.rear_stamp <= .65 and ego['x'] > self.rear_x:
            rear_gap = ego['x']-self.rear_x
            approach = math.sqrt(5.2**2 + 3.8*max(0., rear_gap-3.))
            target = min(target, max(approach, ego['speed']-.65))
            self.latest = dict(active=target<original, rear_gap_m=round(rear_gap,2),
                               cap_m_s=round(target,2))
        edges = [(x,y) for x,y in stationary_edges(ego, tracks)
                 if 0 < ego['x']-x <= 19.]
        if edges:
            current = max(edges)
            if self.edge is None or now-self.last > .35 or math.dist(current,self.edge) > 1.8:
                self.hidden = True
                self.seen = None
                self.clear_count = 0
                self.checked = -math.inf
            self.edge, self.last = current, now
        if self.edge is None or now-self.last > .35 or ego['x'] <= self.edge[0]:
            self.edge = None
            return target
        x,y = self.edge
        gap = ego['x']-x
        if self.scans and self.scans[-1][0]-self.checked >= .095:
            self.checked = self.scans[-1][0]
            self.seen = self.inspect(x,y)
            self.clear_count = self.clear_count+1 if self.seen >= 6 else 0
            if self.clear_count >= 5:
                self.hidden = False
            elif self.seen <= 3:
                self.hidden = True
        # 가림 자체로는 정지하지 않는다. 기존 위험 판단과 재출발 제어가 우선한다.
        planned = math.sqrt(3.0**2 + 2*1.6*max(0.,gap-6.))
        cap = min(target, max(planned,ego['speed']-.65)) if self.hidden else original
        self.latest = dict(active=cap<original, hidden=self.hidden, edge_x_m=round(x,2),
                           gap_m=round(gap,2), observed_cells=self.seen,
                           total_cells=9, cap_m_s=round(cap,2))
        return cap
