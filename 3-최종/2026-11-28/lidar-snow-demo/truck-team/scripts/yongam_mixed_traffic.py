"""교차로 혼합 교통(시험②-혼합): 시드로 정하는 배경 차량·신호 순서·오토바이 유형, 미리 겹침 검사, 앞차 따라가기.

전부 CARLA 없이 계산만 한다(검사 가능). 실제 이동은 yongam_truck_trial.py 가 한다.

- 오토바이 유형(무작위, moto_type_weights):
    'cutin'          (A) 우리가 정지선을 넘으면 뒤에서 나타나, 우리가 좌회전을 시작할 때 왼쪽 옆 0.5~1.0 m 로 칼치기
    'truck_yield'    (C) 맞은편 트럭이 정지선에서 우리에게 양보해 서 있고, 우리가 정지선을 넘으면
                         트럭 뒤에 숨어 있던 오토바이가 트럭 옆(중앙선 쪽)으로 빠져나와 직진
    'truck_overtake' (예전) 트럭 뒤에 숨어 오다 교차로 앞에서 트럭을 추월. 기본 비율 0(설정으로 켬)
- 배경 차량: 맞은편(북쪽 도로 3) 3~4대, 동서(도로 2·4) 3~4대. 속도 30~40 km/h, 직진·좌회전·우회전 무작위.
  우리 뒤를 따라오는 차는 없음.
- 신호 순서: 동서 녹색(동서 차량 통과) → 전 방향 적색 → 남북 녹색(우리 좌회전·맞은편·트럭·오토바이)
  우리 차는 비보호 좌회전. 동서 차량은 남북 녹색 전에 교차로를 다 빠져나가게 일정을 짠다.
- 겹침 방지: 위에서 본 원 몇 개로 차를 근사해 시간별로 겹침을 검사하고, 겹치면 배경 차 출발을 늦춘다.
  늦춰서 신호 구간을 벗어나면 그 차는 뺀다(기록).
- 실행 중 안전장치(follow_speed): 모든 시험 관리 차량은 자기 앞길에 같은 방향 차나 우리 차(A)가 있으면 감속·정지.
"""
import bisect
import math
import random

JUNCTION_BOX = (-10.3, 10.3, -10.6, 10.6)      # 교차로 영역(x_min, x_max, y_min, y_max)

# 경로 이름 → (진입 도로, 차로, 연결로, 나가는 도로, 나가는 차로, 끝 s)   yongam_routes.SPECS 형식
ROUTE_SPECS = {
    'N_straight': (3, 1, 105, 1, -1, 45.), 'N_left': (3, 1, 106, 2, -1, 40.), 'N_right': (3, 1, 107, 4, -2, 40.),
    'E_straight1': (2, 1, 109, 4, -1, 40.), 'E_straight2': (2, 2, 110, 4, -2, 40.),
    'E_left': (2, 1, 111, 1, -1, 40.), 'E_right': (2, 2, 112, 3, -1, 40.),
    'W_straight1': (4, 1, 113, 2, -1, 40.), 'W_straight2': (4, 2, 114, 2, -2, 40.),
    'W_left': (4, 1, 115, 3, -1, 40.), 'W_right': (4, 2, 116, 1, -1, 40.),
}

MIX_DEFAULTS = dict(
    moto_type_weights=(('cutin', .5), ('truck_yield', .5), ('truck_overtake', 0.)),
    oncoming=(3, 4),              # 맞은편 배경 차 대수
    ew=(3, 4),                    # 동서 배경 차 대수
    bg_kmh=(30., 40.),
    turn_probs=(('straight', .5), ('left', .25), ('right', .25)),
    ew_entry_s=(1.0, 7.0),        # 동서 차가 교차로에 들어가는 시각 목표(시작 후)
    on_entry_after_green_s=(0.5, 18.0),   # 맞은편 배경 차가 남북 녹색 후 교차로에 들어가는 시각 목표
    all_red_s=2.0, min_ew_green_s=4.0,
    # A 칼치기: 우리 차가 실제로 핸들을 꺾기 시작하면(②) 뒤에서 나타나, 잠시 뒤 왼쪽 옆으로 파고듦
    cutin_gap_m=(0.5, 1.0),           # 우리 차로(곧은 상태) 왼쪽 면과 오토바이 사이 옆 간격
    cutin_arrive_after_s=(-0.3, 0.5),  # ②(우리 차 꺾기 시작) 기준 몇 초에 우리 차 옆에 오는지(음수 = ② 전에 이미 옆)
    cutin_shift_len_m=(8., 18.),      # 중앙선 쪽으로 빠지는 거리(짧을수록 급함)
    cutin_shift_margin_m=(3., 9.),    # 우리 차 뒤끝보다 이만큼 뒤에서 이미 다 빠져 있음
    cutin_min_behind_m=12.,           # 등장할 때 우리 차 뒤끝과 최소 거리
    # C 트럭 양보: 트럭이 정지선에 서서 양보, 그 옆으로 오토바이
    yield_truck_stop_rel_s=(-3., 0.5),  # 트럭이 정지선에 서는 시각(남북 녹색 기준)
    yield_truck_decel=2.5,            # 트럭 감속도(m/s²)
    yield_max_s=(6., 10.),            # 우리 차가 이 시간 안에 안 들어오면 트럭이 양보를 접고 출발
    yield_beside_gap_m=(0.3, 0.8),    # 트럭 옆면과 오토바이 사이 간격
    yield_line_offset_s=(-1.0, 0.0),  # 우리 차 앞끝이 중앙선을 넘는 순간 기준, 오토바이 앞끝이 북쪽 정지선을 지나는 시각(음수 = 이미 지남)
    yield_pullout_back_m=(4., 12.),   # 줄(트럭+뒤차) 끝보다 이만큼 뒤에서 이미 옆으로 빠져 있음
    yield_pullout_len_m=(6., 12.),    # 옆으로 빠지는 거리
    yield_return_len_m=(12., 20.),    # 트럭 앞을 지난 뒤 제 차로로 돌아가는 거리
    trigger_kmh=(50., 80.),           # 스페이스 출발 방식: 오토바이 목표 속도(무작위)
)


def sample_mix(seed, cfg=None):
    c = dict(MIX_DEFAULTS, **(cfg or {}))
    rng = random.Random(seed * 104729 + 3)
    kinds, weights = [k for k, _ in c['turn_probs']], [w for _, w in c['turn_probs']]
    mt = [k for k, w in c['moto_type_weights'] if w > 0]
    out = dict(moto_type=rng.choices(mt, [w for k, w in c['moto_type_weights'] if w > 0])[0], oncoming=[], ew=[])
    for i in range(rng.randint(*map(int, c['oncoming']))):
        out['oncoming'].append(dict(name='N%d' % (i + 1), route='N_' + rng.choices(kinds, weights)[0],
                                    v=rng.uniform(*c['bg_kmh']) / 3.6, entry=rng.uniform(*c['on_entry_after_green_s'])))
    for i in range(rng.randint(*map(int, c['ew']))):
        side = rng.choice('EW')
        if c.get('ew_balanced') and i % 2 == 1:
            side = 'W' if out['ew'][-1]['name'][0] == 'E' else 'E'      # 동·서 번갈아(2대면 동 1 + 서 1)
        kind = rng.choices(kinds, weights)[0]
        if kind == 'straight':
            kind += rng.choice('12')
        out['ew'].append(dict(name='%s%d' % (side, i + 1), route='%s_%s' % (side, kind),
                              v=rng.uniform(*c['bg_kmh']) / 3.6, entry=rng.uniform(*c['ew_entry_s'])))
    out['cutin'] = dict(gap_m=rng.uniform(*c['cutin_gap_m']), arrive_after_s=rng.uniform(*c['cutin_arrive_after_s']),
                        shift_len_m=rng.uniform(*c['cutin_shift_len_m']), shift_margin_m=rng.uniform(*c['cutin_shift_margin_m']),
                        min_behind_m=c['cutin_min_behind_m'])
    out['yield'] = dict(truck_stop_rel_s=rng.uniform(*c['yield_truck_stop_rel_s']), decel=c['yield_truck_decel'],
                        max_s=rng.uniform(*c['yield_max_s']), beside_gap_m=rng.uniform(*c['yield_beside_gap_m']),
                        line_offset_s=rng.uniform(*c['yield_line_offset_s']),
                        pullout_back_m=rng.uniform(*c['yield_pullout_back_m']), pullout_len_m=rng.uniform(*c['yield_pullout_len_m']),
                        return_len_m=rng.uniform(*c['yield_return_len_m']))
    out['model_seed'] = rng.randrange(10 ** 6)
    out['all_red_s'] = c['all_red_s']; out['min_ew_green_s'] = c['min_ew_green_s']
    out['trigger'] = dict(kmh=rng.uniform(*c['trigger_kmh']))        # 맨 뒤에 뽑음(앞의 무작위 값은 그대로)
    return out


def cutin_route(start_y=65., x_lane=1.65, x_pass=0.0, shift_from_y=34., shift_to_y=22., back_from_y=-13.6,
                back_to_y=-28., end_y=-45., step=.5):
    """back_from_y·back_to_y: 우리 차 앞을 지난 뒤 제 차로(x_lane)로 돌아가는 구간(기본값은 예전 시연 모양)."""
    """칼치기 오토바이 경로(북쪽 진행): 우리 차로에서 오다가 우리 차 옆(중앙선 쪽 x_pass)으로 빠져
    교차로를 직진하고, 맞은편 도로(도로 3)의 북쪽 진행 차로로 돌아간다. 기존 시연 경로(yongam_motorcycle)와 같은 모양."""
    def sm(t):
        t = max(0., min(1., t)); return t * t * (3 - 2 * t)
    pts = []
    y = start_y
    while y >= end_y - 1e-9:
        if y >= back_from_y:
            x = x_lane + (x_pass - x_lane) * sm((shift_from_y - y) / (shift_from_y - shift_to_y))
        else:
            x = x_pass + (x_lane - x_pass) * sm((back_from_y - y) / (back_from_y - back_to_y))
        pts.append(dict(x=x, y=y, z=0., yaw=-90., pitch=0., roll=0.))
        y -= step
    for a, b in zip(pts, pts[1:]):
        a['yaw'] = math.degrees(math.atan2(b['y'] - a['y'], b['x'] - a['x']))
    pts[-1]['yaw'] = pts[-2]['yaw']
    return pts


def in_box(x, y, box=JUNCTION_BOX):
    return box[0] <= x <= box[1] and box[2] <= y <= box[3]


class Track:
    """경로 + 일정. 앞끝이 경로 시작(s=0)에 t_enter 에 있고 속도 v 로 감(start_front 를 주면 t=0 에 그 위치).
    lateral(t, s_center) 가 있으면 진행 방향 왼쪽(중앙선 쪽)으로 그만큼 옮김(오토바이 추월)."""

    def __init__(self, name, route, length, width, v, t_enter=0., start_front=None, lateral=None, group=None):
        self.name, self.route, self.L, self.W, self.v = name, route, length, width, v
        self.t_enter, self.start_front, self.lateral, self.group = t_enter, start_front, lateral, group
        self.arc = [0.]
        for a, b in zip(route, route[1:]):
            self.arc.append(self.arc[-1] + math.hypot(b['x'] - a['x'], b['y'] - a['y']))
        self.length = self.arc[-1]
        ins = [i for i, p in enumerate(route) if in_box(p['x'], p['y'])]
        self.s_in = self.arc[ins[0]] if ins else None          # 교차로 들어가는 곳(앞끝 기준)
        self.s_out = self.arc[ins[-1]] if ins else None        # 나오는 곳

    def front_at(self, t):
        if self.start_front is not None:
            return self.start_front + self.v * t
        return self.v * (t - self.t_enter)

    def appear_t(self):
        if self.start_front is not None:
            return 0. if self.start_front >= self.L else (self.L - self.start_front) / self.v
        return self.t_enter + self.L / self.v

    def present(self, t):
        f = self.front_at(t)
        return t + 1e-9 >= self.appear_t() and f < self.length

    def pose_s(self, s):
        s = max(0., min(self.length, s))
        i = max(0, min(len(self.arc) - 2, bisect.bisect_right(self.arc, s) - 1))
        a, b = self.route[i], self.route[i + 1]
        seg = max(1e-9, self.arc[i + 1] - self.arc[i])
        u = (s - self.arc[i]) / seg
        return a['x'] + u * (b['x'] - a['x']), a['y'] + u * (b['y'] - a['y']), math.atan2(b['y'] - a['y'], b['x'] - a['x'])

    def pose(self, t):
        if not self.present(t):
            return None
        sc = self.front_at(t) - self.L / 2
        x, y, yaw = self.pose_s(sc)
        if self.lateral is not None:
            d = self.lateral(t, sc)
            x, y = x + math.sin(yaw) * d, y - math.cos(yaw) * d
        return x, y, yaw

    def junction_times(self):
        """앞끝이 교차로에 들어가는 시각, 뒤끝이 나오는 시각."""
        if self.s_in is None:
            return None
        t_in = self._t_of_front(self.s_in)
        t_out = self._t_of_front(self.s_out + self.L)
        return t_in, t_out

    def _t_of_front(self, f):
        if self.start_front is not None:
            return (f - self.start_front) / self.v
        return self.t_enter + f / self.v

    def set_entry(self, t_junction_in):
        """앞끝이 교차로에 t_junction_in 에 들어가도록 t_enter 지정."""
        self.t_enter = t_junction_in - (self.s_in or 0.) / self.v


def discs(x, y, yaw, L, W):
    n = max(1, int(round(L / W)))
    r = W / 2 * 1.05
    if n == 1:
        return [(x, y, max(r, L / 2))]
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * o, y + s * o, r) for o in [-L / 2 + W / 2 + (L - W) * k / (n - 1) for k in range(n)]]


def overlap(pa, ta, pb, tb, margin):
    if math.hypot(pa[0] - pb[0], pa[1] - pb[1]) > (ta.L + tb.L) / 2 + margin + 1.:
        return False
    for xa, ya, ra in discs(pa[0], pa[1], pa[2], ta.L, ta.W):
        for xb, yb, rb in discs(pb[0], pb[1], pb[2], tb.L, tb.W):
            if math.hypot(xa - xb, ya - yb) < ra + rb + margin:
                return True
    return False


def conflicts(tracks, t_end=70., dt=.1, margin=.4, only=None, first_only=True):
    """겹치는 쌍 [(a, b, t)]. only=이름 집합이면 그 차가 끼인 쌍만."""
    out, seen = [], set()
    n = int(t_end / dt) + 1
    for k in range(n):
        t = k * dt
        ps = [(tr, tr.pose(t)) for tr in tracks]
        ps = [(tr, p) for tr, p in ps if p is not None]
        for i in range(len(ps)):
            for j in range(i + 1, len(ps)):
                a, pa = ps[i]; b, pb = ps[j]
                if only is not None and a.name not in only and b.name not in only:
                    continue
                if a.group is not None and a.group == b.group:
                    continue                     # 같은 묶음(예: 서로 피하도록 따로 만든 트럭·오토바이)
                key = (a.name, b.name)
                if key in seen:
                    continue
                if overlap(pa, a, pb, b, margin):
                    seen.add(key); out.append((a.name, b.name, round(t, 2)))
                    if first_only:
                        return out
    return out


def resolve(tracks, movable, windows, step=1.0, max_iter=60, t_end=70., dt=.1):
    """겹침이 없어질 때까지 움직일 수 있는 차(movable)의 교차로 진입을 step 초씩 늦춘다.
    windows[이름] = (교차로 진입 최소, 뒤끝 진출 최대) 를 벗어나면 그 차를 뺀다.
    반환: (남은 차 목록, 뺀 차 [(이름, 이유)], 남은 겹침)"""
    tracks = list(tracks)
    dropped = []
    for _ in range(max_iter):
        bad = conflicts(tracks, t_end=t_end, dt=dt)
        if not bad:
            return tracks, dropped, []
        a, b, t = bad[0]
        cands = [n for n in (a, b) if n in movable]
        if not cands:
            return tracks, dropped, bad
        byname = {tr.name: tr for tr in tracks}
        # 늦게 들어가는 차를 더 늦춘다(앞차는 그대로)
        victim = max(cands, key=lambda n: (byname[n].junction_times() or (byname[n].t_enter, 0))[0])
        tr = byname[victim]
        tr.t_enter += step
        lo, hi = windows.get(victim, (-1e9, 1e9))
        jt = tr.junction_times()
        if jt is not None and (jt[0] < lo or jt[1] > hi):
            tracks = [x for x in tracks if x.name != victim]
            dropped.append((victim, '신호 구간 안에 넣을 수 없음'))
    return tracks, dropped, conflicts(tracks, t_end=t_end, dt=dt)


def follow_speed(v_now, v_target, gaps, dt, a_up=3., a_brake=7., a_max=9., buffer=2.5):
    """앞길 장애물 [(경로 따라 거리, 장애물의 내 진행 방향 속도)] 에 맞춘 다음 속도(간단한 앞차 따라가기)."""
    want = v_target
    for gap, v_o in gaps:
        want = min(want, math.sqrt(max(0., 2 * a_brake * (gap - buffer))) + max(0., v_o))
    if want >= v_now:
        return min(want, v_now + a_up * dt)
    return max(want, v_now - a_max * dt, 0.)


def path_hits(track, s_front, lateral, obstacles, look_m, step=1., opposite=False):
    """내 경로 앞(look_m 까지)에 걸리는 장애물. obstacles=[dict(x,y,yaw(rad),ex,ey,vx,vy,name)].
    같은 방향(45° 이내) 물체와 is_A=True 인 물체만 본다(가로지르는 차는 일정으로 미리 피함).
    opposite=True 이면 마주 오는 물체(135° 이상)도 본다(중앙선 쪽으로 빠지는 오토바이가 마주 오는 트럭에 양보)."""
    out = []
    lat_at = lateral if callable(lateral) else (lambda s, _l=lateral: _l)
    x0, y0, yaw0 = track.pose_s(min(track.length, s_front))
    r = track.W / 2 + .1
    for ob in obstacles:
        if not ob.get('is_A'):
            d = abs((ob['yaw'] - yaw0 + math.pi) % (2 * math.pi) - math.pi)
            if not (d <= math.pi / 4 or (opposite and d >= 3 * math.pi / 4)):
                continue
        if math.hypot(ob['x'] - x0, ob['y'] - y0) > look_m + 8:
            continue
        c, s = math.cos(ob['yaw']), math.sin(ob['yaw'])
        k = 0.
        while k <= look_m:
            x, y, yaw = track.pose_s(s_front + k)
            la = lat_at(s_front + k - track.L / 2)
            if la:
                x, y = x + math.sin(yaw) * la, y - math.cos(yaw) * la
            dx, dy = x - ob['x'], y - ob['y']
            lx, ly = dx * c + dy * s, -dx * s + dy * c
            if abs(lx) <= ob['ex'] + r and abs(ly) <= ob['ey'] + r:
                v_along = ob['vx'] * math.cos(yaw0) + ob['vy'] * math.sin(yaw0)
                out.append((k, v_along, ob['name']))
                break
            k += step
    return out


def time_to_cover(d, v0, a=2., vmax=7.):
    """정지·저속에서 가속(a)해 최고 vmax 로 d 미터를 가는 데 걸리는 시간(우리 차 좌회전 시작까지 예상)."""
    if d <= 0:
        return 0.
    v0 = max(0., min(v0, vmax))
    t_acc = (vmax - v0) / a
    d_acc = v0 * t_acc + .5 * a * t_acc ** 2
    if d <= d_acc:
        return (-v0 + math.sqrt(v0 * v0 + 2 * a * d)) / a
    return t_acc + (d - d_acc) / vmax


def side_profile(s_out0, s_out1, offset, s_in0, s_in1):
    """경로 거리 s 에 따른 옆 이동(+ = 중앙선 쪽): s_out0~s_out1 에서 offset 까지 빠지고, s_in0~s_in1 에서 돌아옴."""
    def f(s):
        if s < s_in0:
            return offset * smooth((s - s_out0) / max(1e-6, s_out1 - s_out0))
        return offset * (1. - smooth((s - s_in0) / max(1e-6, s_in1 - s_in0)))
    return f


def smooth(t):
    t = max(0., min(1., t))
    return t * t * (3 - 2 * t)


def turn_start_y(route, deg=8.):
    """우리 좌회전 경로에서 방향이 처음 deg 도 넘게 바뀌는 점의 y(좌회전 시작 지점 ②)."""
    y0 = route[0]['yaw']
    for p in route:
        if abs((p['yaw'] - y0 + 180) % 360 - 180) > deg:
            return p['y'], p['x']
    return route[-1]['y'], route[-1]['x']
