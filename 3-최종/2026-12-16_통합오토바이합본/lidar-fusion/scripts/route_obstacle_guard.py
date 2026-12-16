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
    if 'z' not in ego:
        return False
    ox, oy, oz = ego['x'], ego['y'], ego['z'] + 2.2
    origin = (ox, oy, oz)
    inner = []
    for start, end, source in zip(lo, hi, origin):
        inset = (end - start) * .2
        inner.append((start + inset - source, end - inset - source))
    (xmin, xmax), (ymin, ymax), (zmin, zmax) = inner
    rays = set()
    for px, py, pz, *_ in points:
        dx, dy, dz = px - ox, py - oy, pz - oz
        # 시작점과 반사점 사이에 상자가 없으면 교차 거리를 계산할 필요가 없다.
        if (xmin > max(0., dx) or xmax < min(0., dx) or
                ymin > max(0., dy) or ymax < min(0., dy) or
                zmin > max(0., dz) or zmax < min(0., dz)):
            continue
        vector = (dx, dy, dz)
        enter, leave = 0., 1.
        for (start, end), delta in zip(inner, vector):
            if abs(delta) < 1e-8:
                if not start <= 0. <= end:
                    leave = -1.
                    break
            else:
                first, last = start / delta, end / delta
                if first > last:
                    first, last = last, first
                enter, leave = max(enter, first), min(leave, last)
                if enter > leave:
                    break
        if 0. < enter <= leave:
            distance = math.sqrt(dx*dx + dy*dy + dz*dz)
            if distance >= 2. and leave < 1. - 1. / distance:
                rays.add(tuple(round(delta / distance, 3) for delta in vector))
                if len(rays) >= 3:
                    return True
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


class CrosswalkApproach:
    """횡단보도 차도 점유, 임박한 진입과 보도 접근을 확인한다."""

    def __init__(self, pose, lane_width, half_width=2.):
        yaw = math.radians(pose['yaw'])
        self.x, self.y = pose['x'], pose['y']
        self.forward = (math.cos(yaw), math.sin(yaw))
        self.half_width = half_width + .25
        self.left_curb = -1.5 * lane_width
        self.right_curb = .5 * lane_width

    def inspect(self, ego, candidates):
        c, s = self.forward
        ahead = (self.x - ego['x'])*c + (self.y - ego['y'])*s
        if not -2. <= ahead <= 12.:
            return set(), set(), set(), False
        occupied, roadside, waiting_near_curb = set(), set(), set()
        caution = False
        for track in candidates:
            lo, hi = track['lo'], track['hi']
            if (not track.get('observed', True) or hi[2]-lo[2] < .65
                    or max(hi[0]-lo[0], hi[1]-lo[1]) > 1.5):
                continue
            cells = []
            for x, y, count, _, _ in track.get('support_cells', ()):
                if count >= 2:
                    dx, dy = x-self.x, y-self.y
                    cells.append((dx*c + dy*s, -dx*s + dy*c))
            if not cells or min(abs(along) for along, _ in cells) > self.half_width + 1.25:
                continue
            track_id = track['id']
            wholly_on_sidewalk = (max(lateral for _, lateral in cells) < self.left_curb
                                   or min(lateral for _, lateral in cells) > self.right_curb)
            if wholly_on_sidewalk:
                roadside.add(track_id)
            vx, vy = track.get('vx', 0.), track.get('vy', 0.)
            v_along, v_lateral = vx*c + vy*s, -vx*s + vy*c
            for along, lateral in cells:
                if abs(along) <= self.half_width and self.left_curb <= lateral <= self.right_curb:
                    occupied.add(track_id)
                    break
                curb = self.left_curb if lateral < self.left_curb else self.right_curb
                gap = abs(lateral - curb)
                if not wholly_on_sidewalk or gap > 2.25 or abs(along) > self.half_width + .55:
                    continue
                caution = True
                # 보도에서 차도 경계로 향하는 관측 속도가 있을 때만 가까운 진입을 예측한다.
                inward = v_lateral if lateral < curb else -v_lateral
                if inward >= -.45:
                    waiting_near_curb.add(track_id)
                if track.get('velocity_confirmed', True) and inward >= .65:
                    time_to_curb = gap / inward
                    if time_to_curb <= .80 and abs(along + v_along*time_to_curb) <= self.half_width:
                        occupied.add(track_id)
                        break
        return occupied, roadside, waiting_near_curb, caution


def lateral_bounds(track, origin):
    """진행 경로 기준으로 관측 상자의 좌우 끝을 계산한다."""
    yaw = math.radians(origin['yaw'])
    nx, ny = -math.sin(yaw), math.cos(yaw)
    sides = [(x-origin['x'])*nx + (y-origin['y'])*ny
             for x in (track['lo'][0], track['hi'][0])
             for y in (track['lo'][1], track['hi'][1])]
    return min(sides), max(sides)


def recent_lateral_motion(track, origin, history):
    """먼 반사점의 횡방향 속도를 최근 두 스캔 간격의 양쪽 경계 이동으로 확인."""
    samples = history.get(track['id'], ())[-3:]
    if len(samples) < 3:
        return False
    yaw = math.radians(origin['yaw'])
    nx, ny = -math.sin(yaw), math.cos(yaw)
    direction = 1 if track.get('vx', 0.)*nx + track.get('vy', 0.)*ny > 0 else -1
    for first, last in zip(samples, samples[1:]):
        dt = last[0] - first[0]
        if not 0 < dt <= .26:
            return False
        shifts = [direction*((last[k]-first[k])*nx + (last[k+1]-first[k+1])*ny)
                  for k in (3, 5)]
        if min(shifts) < .45*dt:
            return False
    return True


def compact_track(track):
    return (max(track['hi'][i] - track['lo'][i] for i in (0, 1)) <= 1.25
            and track['hi'][2] - track['lo'][2] >= .45)


def departing_side(track, origin):
    if not compact_track(track):
        return 0
    left, right = lateral_bounds(track, origin)
    return 1 if left > 1.85 else -1 if right < -1.85 else 0


def lateral_velocity(track, origin):
    yaw = math.radians(origin['yaw'])
    return -math.sin(yaw)*track.get('vx', 0.) + math.cos(yaw)*track.get('vy', 0.)


def outward_motion(track, origin):
    if not compact_track(track) or not track.get('velocity_confirmed', True):
        return 0
    left, right = lateral_bounds(track, origin)
    velocity = lateral_velocity(track, origin)
    if left > 1.25 and velocity > .6:
        return 1
    if right < -1.25 and velocity < -.6:
        return -1
    return 0


def continues_departure(old, new, now, origin):
    stamp, side, track = old
    dt = now - stamp
    if not 0 <= dt <= .45 or departing_side(new, origin) != side:
        return False
    if new['id'] == track['id']:
        return True
    if new['hits'] < 2:
        return False
    before = [(lo+hi)*.5 for lo, hi in zip(track['lo'], track['hi'])]
    current = [(lo+hi)*.5 for lo, hi in zip(new['lo'], new['hi'])]
    predicted = [before[0]+track.get('vx',0.)*dt, before[1]+track.get('vy',0.)*dt]
    return (abs(before[2]-current[2]) < .65
            and min(math.dist(before[:2], current[:2]), math.dist(predicted, current[:2])) <= .85)


def split_departure(last, current, history, origin, tracks):
    """추적 번호가 연달아 바뀌어도 최근 세 스캔의 위치로 이탈을 확인한다."""
    if not compact_track(last):
        return None
    previous = [(a+b)/2 for a,b in zip(last['lo'], last['hi'])]
    frames = {}
    for track in tracks:
        if track['id'] == last['id'] or not compact_track(track):
            continue
        if abs(previous[2] - (track['lo'][2]+track['hi'][2])/2) > .55:
            continue
        for sample in history.get(track['id'], ())[-3:]:
            if max(sample[5]-sample[3], sample[6]-sample[4]) <= 1.25:
                frames.setdefault(sample[0], []).append((track, sample))
    times = sorted(frames)[-3:]
    if len(times) != 3:
        return None
    # 마지막 점유 위치에서 시작해 한 방향으로 이어지는 경로만 채택한다.
    paths = [[item] for item in frames[times[0]]
             if math.dist(previous[:2], item[1][1:3]) <= .9]
    if len(paths) != 1:
        return None
    for before, after in zip(times, times[1:]):
        dt = after - before
        if not .04 <= dt <= .16:
            return None
        extended = []
        for path in paths:
            nearby = [item for item in frames[after]
                      if math.dist(path[-1][1][1:3], item[1][1:3]) <= 11*dt+.15]
            # 같은 번호가 계속 움직이면 옆에 새로 생긴 점군으로 갈아타지 않는다.
            same = [item for item in nearby if item[0]['id'] == path[-1][0]['id']
                    and math.dist(path[-1][1][1:3], item[1][1:3]) >= dt]
            extended.extend(path+[item] for item in (same or nearby))
        paths = extended
    matches = []
    for path in paths:
        track = path[-1][0]
        if track not in current:
            continue
        side = departing_side(track, origin)
        if not side:
            continue
        bounds = [lateral_bounds(dict(lo=s[3:5], hi=s[5:7]), origin) for _,s in path]
        for i in (1, 2):
            # 점군이 겹치면 한쪽 끝이 직전 위치에 남을 수 있다.
            shifts = [side*(b-a) for a,b in zip(bounds[i-1], bounds[i])]
            if min(shifts) < -.03 or sum(shifts)/2 < times[i]-times[i-1]:
                break
        else:
            matches.append((track, side))
    return matches[0] if len(matches) == 1 else None


def rear_follower(ego, track, point, rear_margin_m=2.1, align_deg=30., lateral_m=2.6):
    """우리 차 뒤에서 같은 방향으로 따라오는 후보인지(뒤차 접근). 가로지르는 겹침은 해당 안 됨.

    세 조건 모두: ① 후보 전체가 우리 차 뒤범퍼보다 뒤 ② 움직임 방향이 우리 진행 방향과 겹침 예측 지점의
    경로 방향 모두와 align_deg 안 ③ 우리 차 중심선에서 옆으로 lateral_m 안.
    """
    vx, vy = track.get('vx', 0.), track.get('vy', 0.)
    speed = math.hypot(vx, vy)
    if speed <= .4:
        return False
    yaw = math.radians(ego['yaw']); hx, hy = math.cos(yaw), math.sin(yaw)
    corners = [(x, y) for x in (track['lo'][0], track['hi'][0]) for y in (track['lo'][1], track['hi'][1])]
    front = max((x-ego['x'])*hx + (y-ego['y'])*hy for x, y in corners)
    if front >= -rear_margin_m:
        return False
    cx, cy = (track['lo'][0]+track['hi'][0])/2, (track['lo'][1]+track['hi'][1])/2
    if abs(-(cx-ego['x'])*hy + (cy-ego['y'])*hx) > lateral_m:
        return False
    limit = math.cos(math.radians(align_deg))
    py = math.radians(point['yaw'])
    return ((vx*hx + vy*hy)/speed >= limit and
            (vx*math.cos(py) + vy*math.sin(py))/speed >= limit)


class RouteObstacleGuard:
    def __init__(self, point_support=False, crosswalk=None, rear_follow_filter=False, fast_horizon=False):
        self.blocked=False;self.clear_since=None;self.last_ids=set();self.last_boxes={}
        # 12/15 늦은 출발 옵션(기본 끔): 빠른 후보(5 m/s 이상)는 내 차가 그 지점을 다 지나갈 때까지(차 길이 4.8 m / 속도, 최대 3초)
        # 0.25초 간격으로 겹침을 본다. 기존 꼬리 시간(최대 1.4초)은 저속 좌회전에서 실제 점유 시간(2~4초)보다 짧았다.
        self.fast_horizon = fast_horizon
        # 12/14 옵션(기본 끔 = 12/13과 동일): 우리 뒤에서 같은 방향으로 따라오는 후보는 정지 대상에서 빼고 '뒤차 접근'으로 기록.
        self.rear_follow_filter = rear_follow_filter
        self.rear_events = []
        self._last_rear = ()
        self.point_support = point_support
        self.crosswalk = crosswalk
        self.crosswalk_hold = False
        self.departures = {}
        self.departure_seen_at = {}
        self.crosswalk_entry_seen = {}
        self.inspecting = False

    def update(self,now,ego,tracks,route,index,free_speed,fresh=True,visibility_points=(),early_ids=(),straight_history=None,
               ignore_ids=()):
        was_inspecting, self.inspecting = self.inspecting, False
        if ignore_ids:
            # 12/15: 맞은편 고속 물체는 서행 양보 판단기(yield_planner)가 맡는다. 같은 물체로 여기서 따로 세우지 않는다.
            ignore_ids = set(ignore_ids)
            tracks = [t for t in tracks if t['id'] not in ignore_ids]
            if self.last_ids & ignore_ids:
                self.last_ids = set(self.last_ids) - ignore_ids
                if self.blocked and not self.last_ids:
                    self.blocked = False
                    self.clear_since = None
                    self.crosswalk_hold = False
        if not fresh:
            self.departures.clear()
            self.departure_seen_at.clear()
            self.clear_since = None
            return dict(stop=True,ids=[],reason='라이다 갱신 지연으로 진행 보류')
        straight = straight_history is not None and index < len(route)
        if not straight:
            self.departures.clear()
            self.departure_seen_at.clear()
        else:
            origin = route[index]
            unconfirmed_far = set()
            outside_road = set()
            lane_width = origin.get('lane_width', 3.3)
            for track in tracks:
                left, right = lateral_bounds(track, origin)
                # 왕복 4차로의 안쪽 차로가 기준이다. 보도에서부터 멀리 외삽하지 않는다.
                if left > 1.5*lane_width or right < -2.5*lane_width:
                    outside_road.add(track['id'])
                if (left > 3.5 or right < -3.5) and not recent_lateral_motion(track, origin, straight_history):
                    unconfirmed_far.add(track['id'])
        speed=max(ego['speed'],min(free_speed,3.))
        horizon=max(12.,ego['speed']*.4+ego['speed']**2/8+4.)
        # 관측이 끊긴 후보는 기존 정지를 유지할 수 있지만 새 위험을 만들지는 않는다.
        candidates=[t for t in tracks if (t['hits']>=3 or t['id'] in early_ids) and t.get('age_s',0)<.8 and
                    (t.get('observed',True) or self.blocked and t['id'] in self.last_ids)]
        crosswalk_ids, roadside_ids, waiting_near_curb, crosswalk_caution = (
            self.crosswalk.inspect(ego, candidates) if self.crosswalk else (set(), set(), set(), False))
        self.crosswalk_entry_seen = {i: stamp for i, stamp in self.crosswalk_entry_seen.items()
                                     if now - stamp <= 3.}
        self.crosswalk_entry_seen.update(dict.fromkeys(crosswalk_ids, now))
        # 실제로 진입하려던 대상이 발을 잠깐 멈춘 경우에는 즉시 출발하지 않는다.
        recent_entry_ids = self.crosswalk_entry_seen.keys() & waiting_near_curb
        entry = {t['id'] for t in candidates if t['id'] in early_ids and t.get('observed')}
        ids=crosswalk_ids | recent_entry_ids | entry;distance=0.;previous=(ego['x'],ego['y']);first_conflict_m=None
        inspection_m_s = 0.
        rear_ids = set()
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
                moving=(t['id'] not in roadside_ids and stable
                        and math.hypot(t.get('vx',0),t.get('vy',0))>.4)
                if straight and t['id'] in unconfirmed_far:
                    moving = False
                dt = min(arrival, 2.5) if moving else 0.
                padding = .35 if moving else .1
                if self.point_support and moving and self.fast_horizon and math.hypot(t.get('vx',0),t.get('vy',0)) >= 5.:
                    occupied_s = min(3., 4.8 / speed)
                    horizons = tuple(sorted({0., max(0., dt-.35)} | {dt + .25*k for k in range(int(occupied_s/.25)+1)}))
                elif self.point_support and moving:
                    # 차의 앞부분이 교차 지점을 지난 뒤에도 뒤쪽이 빠져나갈 시간을 포함한다.
                    crossing_tail_s = min(1.4, 2.6 / speed)
                    horizons = (0., max(0., dt-.35), dt, dt+crossing_tail_s/2., dt+crossing_tail_s)
                else:
                    horizons = (dt,)
                if straight and t['id'] in outside_road:
                    # 도로 밖 반사에 큰 가짜 속도가 붙어도 한 차로 폭까지만 외삽한다.
                    cap = min(.85, lane_width / max(.1, abs(lateral_velocity(t, origin))))
                    horizons = tuple(sorted({min(cap, value) for value in horizons}))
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
                    if self.rear_follow_filter and rear_follower(ego, t, p):
                        rear_ids.add(t['id'])
                        break
                    ids.add(t['id'])
                    if first_conflict_m is None:
                        first_conflict_m = distance
                    break
        rear_ids -= ids
        if self.rear_follow_filter and tuple(sorted(rear_ids)) != self._last_rear:
            self._last_rear = tuple(sorted(rear_ids))
            if len(self.rear_events) < 400:
                self.rear_events.append(dict(sim_s=round(now, 3), rear_ids=list(self._last_rear)))
        reason = '관측된 경로 점유 해소'
        if ids:
            if crosswalk_ids:
                reason = '횡단보도 점유 또는 진입 임박으로 정지'
            elif entry:
                reason = '정차 물체 옆에서 차로 쪽으로 빠르게 접근'
            elif recent_entry_ids:
                reason = '횡단보도 가장자리에서 재진입 가능성 확인 중'
            else:
                reason = '관측 후보와 자기 경로의 미래 점유 겹침'
            self.blocked=True;self.last_ids=ids;self.clear_since=None
            self.departures.clear()
            self.departure_seen_at.clear()
            self.crosswalk_hold |= bool(crosswalk_ids or recent_entry_ids)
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
            resolved = set()
            if straight:
                current = [t for t in tracks if t.get('observed') and t.get('age_s',0.) <= .12]
                for track_id in self.last_ids:
                    prior = self.departures.get(track_id)
                    same = next((t for t in current if t['id'] == track_id), None)
                    if same is not None:
                        side = departing_side(same, origin)
                        if side:
                            stamp = now - same.get('age_s',0.)
                            self.departures[track_id] = (stamp, side, same)
                            # 같은 번호로 경로 밖까지 이동한 뒤 밴에 가려지는 경우도
                            # 실제 이탈을 본 시각부터만 짧게 기억한다.
                            if (not self.crosswalk_hold and outward_motion(same, origin) == side
                                    and recent_lateral_motion(same, origin, straight_history)):
                                self.departure_seen_at[track_id] = stamp
                            elif side*lateral_velocity(same, origin) < 0:
                                self.departure_seen_at.pop(track_id, None)
                        else:
                            self.departures.pop(track_id, None)
                            self.departure_seen_at.pop(track_id, None)
                        continue
                    outward = None
                    if track_id in self.last_boxes:
                        stamp, last = self.last_boxes[track_id]
                        side = outward_motion(last, origin)
                        if side:
                            outward = (stamp, side, last)
                    if (track_id in self.last_boxes and not prior and now-stamp <= .4
                            and len(self.last_ids) == 1 and not self.crosswalk_hold):
                        split = split_departure(last, current, straight_history, origin, tracks)
                        if split:
                            replacement, side = split
                            observed_at = now - replacement.get('age_s', 0.)
                            self.departures[track_id] = (observed_at, side, replacement)
                            self.departure_seen_at[track_id] = observed_at
                            resolved.add(track_id)
                            continue
                    reference = prior or outward
                    if reference:
                        matches = [t for t in current if t['id'] not in self.last_ids
                                   and continues_departure(reference, t, now, origin)]
                        if len(matches) == 1:
                            replacement = matches[0]
                            stamp = now - replacement.get('age_s',0.)
                            self.departures[track_id] = (
                                stamp, reference[1], replacement)
                            if outward and (prior is None or track_id in self.departure_seen_at):
                                self.departure_seen_at[track_id] = stamp
                            resolved.add(track_id)
                            continue
                    # 가리기 전에 경로 밖으로 움직이는 것을 확인했으면 한 번의
                    # 해소 확인 시간 동안 그 관측을 유지한다. 새 점유는 위에서 제동한다.
                    if now - self.departure_seen_at.get(track_id, -math.inf) <= .65:
                        resolved.add(track_id)
            lost = bool(self.last_ids - observed - resolved) if straight else not self.last_ids.intersection(observed)
            if (self.point_support and not self.crosswalk_hold and lost and not ray_clear and known
                    and all(now - seen >= .45 for seen, _ in known)):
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
            # 저속 확인 중 빈 공간의 증거가 추가된 것만으로 급제동하지 않는다.
            # 점유 재발, 센서 지연, 가까운 노면 미관측은 이 경로를 쓰지 않는다.
            if (was_inspecting and lost and ray_clear and not self.crosswalk_hold
                    and straight and road_preview_visible(ego, visibility_points, ((2.6, 3.6), (3.6, 4.8)))):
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
                self.crosswalk_hold = False
                self.departures.clear()
                self.departure_seen_at.clear()
            else:
                reason = '경로 해소 확인 중'
        if not self.blocked:
            inspection_m_s = 0.
        self.inspecting = bool(inspection_m_s)
        return dict(stop=self.blocked,ids=sorted(ids or self.last_ids),reason=reason,rear_follow_ids=sorted(rear_ids),
                    first_conflict_m=first_conflict_m, inspection_m_s=inspection_m_s,
                    crosswalk_caution=crosswalk_caution)
