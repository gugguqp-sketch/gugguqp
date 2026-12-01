"""단일 차량 경로의 좌표·차체 경계·앞보기 조향. 서버를 호출하지 않는다."""
import math
from bisect import bisect_left


def shape(s):
    if s <= 22 or s >= 78:
        return 1.75, 0.0
    if 42 <= s <= 58:
        return -1.75, 0.0
    t = (s-22)/20 if s < 42 else (s-58)/20
    sign, base = (-1, 1.75) if s < 42 else (1, -1.75)
    return (base+sign*3.5*(10*t**3-15*t**4+6*t**5),
            sign*3.5*(30*t*t-60*t**3+30*t**4)/20)


def hull(points):
    points = sorted(set(points))
    def cross(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2 and cross(out[-2], out[-1], p) <= 0:
                out.pop()
            out.append(p)
        return out
    return half(points)[:-1]+half(points[::-1])[:-1]


def clip(poly, boundary, greater):
    out = []
    for a, b in zip(poly, poly[1:]+poly[:1]):
        ia = a[0] >= boundary if greater else a[0] <= boundary
        ib = b[0] >= boundary if greater else b[0] <= boundary
        if ia:
            out.append(a)
        if ia != ib:
            t = (boundary-a[0])/(b[0]-a[0])
            out.append((boundary, a[1]+t*(b[1]-a[1])))
    return out


def clearances(points):
    if len(points) < 3 or not all(math.isfinite(x) for p in points for x in p):
        raise ValueError('차체 꼭짓점 누락/유한하지 않음')
    poly = hull(points)
    core = clip(clip(poly, 45, True), 55, False)
    return dict(front_s_m=max(p[0] for p in poly), rear_s_m=min(p[0] for p in poly),
                lateral_min_m=min(p[1] for p in poly), lateral_max_m=max(p[1] for p in poly),
                road_clearance_m=min(min(n+3.5, 3.5-n) for s, n in poly),
                core_clearance_m=min(min(n+3.5, -n) for s, n in core) if core else None)


class Pursuit:
    """계획한 차량 원점 경로를 뒤 차축 경로로 바꾸고 앞보기점을 따른다."""
    def __init__(self, wheelbase, rear_x, max_angle_deg, lookahead=2.0):
        if not (2 < wheelbase < 4 and -2.5 < rear_x < 0 and 10 < max_angle_deg < 90):
            raise ValueError('차축/조향 범위 확인 실패')
        self.wheelbase, self.rear_x = wheelbase, rear_x
        self.max_angle = math.radians(max_angle_deg)
        self.lookahead = lookahead
        self.points, self.arc = [], [0.0]
        for i in range(801):
            s = 10+i*.1
            n, slope = shape(s)
            a = math.atan(slope)
            p = (s+rear_x*math.cos(a), n+rear_x*math.sin(a))
            if self.points:
                self.arc.append(self.arc[-1]+math.dist(p, self.points[-1]))
            self.points.append(p)
        self.index = 0
        self.previous_time = None
        self.last_steer = 0.0

    def update(self, s, n, yaw, now, steering_scale=1.0):
        if not all(math.isfinite(v) for v in (s, n, yaw, now, steering_scale)) or steering_scale <= 0:
            raise ValueError('조향 입력 오류')
        if self.previous_time is not None and now <= self.previous_time:
            raise ValueError('조향 시간이 증가하지 않음')
        rear = (s+self.rear_x*math.cos(yaw), n+self.rear_x*math.sin(yaw))
        lo, hi = max(0, self.index-10), min(800, self.index+60)
        best = None
        for i in range(lo, hi):
            a, b = self.points[i:i+2]
            dx, dy = b[0]-a[0], b[1]-a[1]
            t = max(0.0, min(1.0, ((rear[0]-a[0])*dx+(rear[1]-a[1])*dy)/(dx*dx+dy*dy)))
            q = (a[0]+t*dx, a[1]+t*dy)
            item = (math.dist(rear, q), i, self.arc[i]+t*(self.arc[i+1]-self.arc[i]))
            if best is None or item < best:
                best = item
        distance, self.index, progress = best
        if distance > 1:
            raise ValueError('뒤 차축 경로 이탈 1m 초과')
        target_arc = min(self.arc[-1], progress+self.lookahead)
        j = max(1, bisect_left(self.arc, target_arc))
        t = (target_arc-self.arc[j-1])/(self.arc[j]-self.arc[j-1])
        a, b = self.points[j-1:j+1]
        target = (a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]))
        dx, dy = target[0]-rear[0], target[1]-rear[1]
        lateral = -math.sin(yaw)*dx+math.cos(yaw)*dy
        delta = math.atan2(2*self.wheelbase*lateral, max(1e-6, dx*dx+dy*dy))
        wanted = max(-.7, min(.7, delta/self.max_angle/steering_scale))
        dt = 0 if self.previous_time is None else now-self.previous_time
        steer = max(self.last_steer-.5*dt, min(self.last_steer+.5*dt, wanted))
        self.previous_time, self.last_steer = now, steer
        return steer, dict(rear_path_error_m=distance, path_progress_m=progress,
                           lookahead_s_m=target[0], lookahead_n_m=target[1])


def curve_scale(curve, speed):
    points = sorted(curve)
    x = speed*3.6
    if not points or any(not math.isfinite(v) for p in points for v in p):
        raise ValueError('조향 곡선 누락/잘못된 값')
    if x <= points[0][0]:
        return points[0][1]
    for a, b in zip(points, points[1:]):
        if x <= b[0]:
            return a[1]+(b[1]-a[1])*(x-a[0])/(b[0]-a[0])
    return points[-1][1]
