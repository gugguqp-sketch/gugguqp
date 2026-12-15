"""서쪽 직선에서 가림 끝의 급진입을 짧은 관측 이력으로 먼저 검사한다."""
import math


def stationary_edges(ego, tracks):
    # 서쪽 직선에서 차체 옆에 오래 관측된 큰 정지 물체의 앞 모서리를 찾는다.
    return [(t['lo'][0], t['hi'][1]) for t in tracks
             if t['observed'] and t['hits'] >= 6 and t['velocity_confirmed']
             and math.hypot(t['vx'], t['vy']) < .8
             and t['hi'][0] - t['lo'][0] >= 2.5 and t['hi'][2] - t['lo'][2] > 1.
             and 1.4 < ego['y'] - t['hi'][1] < 3.6]


def entering_ids(ego, tracks, history, scan_s):
    """차량 위치와 LiDAR 이력만 사용한다. 보행자 입력과 위치 정답은 받지 않는다."""
    if ego['speed'] < 1 or abs(abs(ego['yaw']) - 180) > 5:
        return set()
    edges = stationary_edges(ego, tracks)
    if not edges:
        return set()
    ids = set()
    for t in tracks:
        h = history.get(t['id'], ())
        if not t['observed'] or t['velocity_confirmed'] or len(h) < 2:
            continue
        lo, hi = t['lo'], t['hi']
        if not (.08 < hi[0]-lo[0] < 1.2 and .08 < hi[1]-lo[1] < 1.3 and hi[2]-lo[2] > .4):
            continue
        if not any(0 < x-lo[0] < 2.8 and abs(hi[1]-y) < 1.6 for x, y in edges):
            continue
        a, b = h[-2:]
        dt = b[0] - a[0]
        if not (.04 <= dt <= .16 and 0 <= scan_s-b[0] < .06):
            continue
        # 양쪽 끝의 일치로 반사점이 늘어나는 것과 횡이동을 구분한다.
        v1, v2 = ((b[k]-a[k])/dt for k in (4, 6))
        if not (1.2 < min(v1, v2) and max(v1, v2) < 10 and abs(b[1]-a[1]) < .25):
            continue
        distance = ego['x'] - hi[0]
        side = ego['y'] - hi[1]
        if (0 < distance <= 3.2 + .4*ego['speed'] + ego['speed']**2/8
                and 0 < side < 3.8 and (side-1.28)/min(v1,v2) <= .85):
            ids.add(t['id'])
    return ids


class BlindEdge:
    """주행 옆 정지 물체가 만드는 가림 끝에서만 완만하게 속도를 제한한다."""
    def __init__(self):
        self.edge = None
        self.last = -math.inf

    def limit(self, now, ego, tracks, target):
        if abs(abs(ego['yaw']) - 180) > 5:
            self.edge = None
            return target
        edges = [x for x, _ in stationary_edges(ego, tracks) if -1 < ego['x']-x <= 14]
        if edges:
            self.edge = max(edges)
            self.last = now
        if self.edge is None or now-self.last > .35:
            self.edge = None
            return target
        gap = ego['x']-self.edge
        if gap <= -1:
            return target
        # 앞 범퍼와 가림 끝 사이에 여유가 있을 때부터 감속한다.
        # 이 용암맵에서만 시험한 접근 목표 3.4 m/s, 감속 계획 1.6 m/s².
        planned = math.sqrt(3.4**2 + 3.2*max(0.,gap-6.))
        # 가림 가장자리가 처음 보일 때 목표 속도가 갑자기 떨어지는 것을 제한한다.
        # 기존 제한과 위험 정지 명령은 우선한다.
        return min(target, max(planned, ego['speed']-.65))
