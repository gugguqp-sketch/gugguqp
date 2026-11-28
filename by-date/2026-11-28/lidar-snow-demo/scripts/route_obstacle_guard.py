"""지정 출현 좌표 없이 자기 경로와 일반 LiDAR 후보의 미래 점유를 검사한다."""
import math
from yongam_routes import rectangle
from t_junction_fixture import polygon_distance


def supported_route(route,index):
    """현재 검증 범위인 12m 직선 구간인지 판단. 세계좌표/도로ID에 의존하지 않음."""
    if index>=len(route):return False
    origin=route[index];distance=0.;previous=origin
    for p in route[index:]:
        distance+=math.hypot(p['x']-previous['x'],p['y']-previous['y']);previous=p
        if p.get('parking') or p.get('parking_approach'):return False
        if abs((p['yaw']-origin['yaw']+180)%360-180)>2:return False
        if distance>=12:break
    return not origin.get('parking') and not origin.get('parking_approach')


def observed_free_box(ego,points,lo,hi):
    """예상 점유 내부를 지나 1m 이상 뒤에 도달한 서로 다른 실제 광선3개 요구.

    후보가 사라졌다는 사실만으로 빈 공간으로 처리하지 않는다. 물체 전체의
    비존재를 증명하는 완전한 점유격자는 아니며 제한 시험용 관측 근거다.
    """
    if 'z' not in ego:return False
    origin=(ego['x'],ego['y'],ego['z']+2.2);rays=set()
    for p in points:
        v=[p[k]-origin[k] for k in range(3)];distance=math.sqrt(sum(x*x for x in v))
        if distance<2:continue
        enter,leave=0.,1.
        for k in range(3):
            inset=(hi[k]-lo[k])*.2;a=lo[k]+inset;b=hi[k]-inset
            if abs(v[k])<1e-8:
                if not a<=origin[k]<=b:leave=-1;break
            else:
                x,y=sorted(((a-origin[k])/v[k],(b-origin[k])/v[k]));enter=max(enter,x);leave=min(leave,y)
        if 0<enter<=leave and leave<1-1/distance:
            rays.add(tuple(round(x/distance,3) for x in v))
            if len(rays)>=3:return True
    return False


def observed_overlap(track, route_point, dt, padding):
    """박스에 빈 공간이 있어도 실제 관측 셀이 경로에 닿는지 확인한다."""
    yaw = math.radians(route_point['yaw'])
    c, s = math.cos(yaw), math.sin(yaw)
    dx = track.get('vx', 0.) * dt - route_point['x']
    dy = track.get('vy', 0.) * dt - route_point['y']
    cells = 0
    for x, y, count, height, _ in track.get('support_cells', ()):
        along = (x + dx)*c + (y + dy)*s
        lateral = -(x + dx)*s + (y + dy)*c
        if abs(along) <= 2.4 + padding and abs(lateral) <= 1.08 + padding:
            cells += 1
            if cells >= 2 or (count >= 4 and height >= .22):
                return True
    return False


def road_preview_visible(ego, points, ranges):
    """눈으로 가림이 생겼을 때 짧은 구간의 노면 관측 여부를 확인한다."""
    yaw = math.radians(ego['yaw'])
    c, s = math.cos(yaw), math.sin(yaw)
    supported = set()
    for x, y, z, *_ in points:
        if not ego['z'] - .23 <= z <= ego['z'] + .15:
            continue
        dx, dy = x - ego['x'], y - ego['y']
        along, lateral = dx*c + dy*s, -dx*s + dy*c
        if not .08 < abs(lateral) < 1.05:
            continue
        for i, (low, high) in enumerate(ranges):
            if low <= along < high:
                supported.add((i, lateral > 0))
        if len(supported) == 2 * len(ranges):
            return True
    return False


class RouteObstacleGuard:
    def __init__(self, point_support=False):
        self.blocked=False;self.clear_since=None;self.last_ids=set();self.last_boxes={}
        self.point_support = point_support

    def update(self,now,ego,tracks,route,index,free_speed,fresh=True,visibility_points=()):
        if not fresh:return dict(stop=True,ids=[],reason='라이다 갱신 지연으로 진행 보류')
        speed=max(ego['speed'],min(free_speed,3.))
        horizon=max(12.,ego['speed']*.4+ego['speed']**2/8+4.)
        # 관측이 끊긴 후보는 기존 정지를 유지할 수 있지만 새 위험을 만들지는 않는다.
        candidates=[t for t in tracks if t['hits']>=3 and t.get('age_s',0)<.8 and
                    (t.get('observed',True) or self.blocked and t['id'] in self.last_ids)]
        ids=set();distance=0.;previous=(ego['x'],ego['y']);first_conflict_m=None
        inspection_m_s = 0.
        for p in route[index::2]:
            distance+=math.dist(previous,(p['x'],p['y']));previous=(p['x'],p['y'])
            if distance>horizon:break
            arrival=distance/max(speed,.7)
            if arrival>4:break
            body=rectangle(p,(2.4,1.08),margin=.2)
            xs, ys = zip(*body)
            body_left, body_right = min(xs), max(xs)
            body_near, body_far = min(ys), max(ys)
            for t in candidates:
                if self.point_support and not t.get('observed', True):
                    continue
                # 어느 쪽에서 출현했는지나 물체 종류를 요구하지 않는다.
                # 얇은 벽/노면의 반사점 범위 변화는 물체 이동으로 외삽하지 않는다.
                stable=t.get('velocity_confirmed',True) and min(t['hi'][k]-t['lo'][k] for k in (0,1))>.08 and t['hi'][2]-t['lo'][2]>.25
                moving=stable and math.hypot(t.get('vx',0),t.get('vy',0))>.4
                dt = min(arrival, 2.5) if moving else 0.
                padding = .35 if moving else .1
                if self.point_support and moving:
                    # 차의 앞부분이 교차 지점을 지난 뒤에도 뒤쪽이 빠져나갈 시간을 포함한다.
                    crossing_tail_s = min(1.4, 2.6 / speed)
                    horizons = (0., max(0., dt-.35), dt, dt+crossing_tail_s/2., dt+crossing_tail_s)
                else:
                    horizons = (dt,)
                for check_dt in horizons:
                    lo = [t['lo'][k]+t.get(('vx','vy')[k],0)*check_dt-padding for k in (0,1)]
                    hi = [t['hi'][k]+t.get(('vx','vy')[k],0)*check_dt+padding for k in (0,1)]
                    tolerance = .25 if moving else .1
                    # 두 축 중 하나라도 이미 충분히 떨어지면 상세 도형 검사를 생략한다.
                    if (lo[0] > body_right + tolerance or hi[0] < body_left - tolerance
                            or lo[1] > body_far + tolerance or hi[1] < body_near - tolerance):
                        continue
                    box = [lo,(hi[0],lo[1]),hi,(lo[0],hi[1])]
                    if polygon_distance(body,box) >= tolerance:
                        continue
                    if self.point_support and not observed_overlap(t, p, check_dt, .60 if moving else .22):
                        continue
                    ids.add(t['id'])
                    if first_conflict_m is None:
                        first_conflict_m = distance
                    break
        reason = '관측된 경로 점유 해소'
        if ids:
            reason = '관측 후보와 자기 경로의 미래 점유 겹침'
            self.blocked=True;self.last_ids=ids;self.clear_since=None
            for t in candidates:
                if t['id'] in ids and t.get('observed',True):self.last_boxes[t['id']]=(now,dict(t))
        elif self.blocked:
            observed={t['id'] for t in tracks if t.get('observed')}
            known=[self.last_boxes[i] for i in self.last_ids if i in self.last_boxes]
            ray_clear=bool(known) and len(known)==len(self.last_ids)
            if ray_clear:
                for seen,t in known:
                    dt=min(2.,max(0.,now-seen));lo=[t['lo'][k]+t.get(('vx','vy','vz')[k],0)*dt for k in range(3)];hi=[t['hi'][k]+t.get(('vx','vy','vz')[k],0)*dt for k in range(3)]
                    if not observed_free_box(ego,visibility_points,lo,hi):ray_clear=False;break
            lost = not self.last_ids.intersection(observed)
            if self.point_support and lost and not ray_clear and known and all(now - seen >= .45 for seen, _ in known):
                near_visible = road_preview_visible(ego, visibility_points, ((2.6, 3.6), (3.6, 4.8)))
                if near_visible:
                    yaw = math.radians(ego['yaw'])
                    c, s = math.cos(yaw), math.sin(yaw)
                    edge = max((x-ego['x'])*c + (y-ego['y'])*s for _, track in known
                               for x in (track['lo'][0], track['hi'][0])
                               for y in (track['lo'][1], track['hi'][1]))
                    if edge <= 7.5 and road_preview_visible(ego, visibility_points, ((4.8, 6.), (6., 7.5))):
                        ray_clear = True
                    else:
                        inspection_m_s = .9
            if lost and not ray_clear:
                self.clear_since=None
                reason = ('짧은 노면을 확인하며 천천히 접근' if inspection_m_s else
                          '이전 위험 후보가 LiDAR 관측에서 사라짐 · 통과 공간 관측 대기')
            elif self.clear_since is None:
                self.clear_since=now
                reason = '경로 해소 확인 중'
            elif now-self.clear_since>=.5:
                self.blocked=False;self.last_ids=set();self.last_boxes={}
            else:
                reason = '경로 해소 확인 중'
        return dict(stop=self.blocked,ids=sorted(ids or self.last_ids),reason=reason,
                    first_conflict_m=first_conflict_m, inspection_m_s=inspection_m_s)
