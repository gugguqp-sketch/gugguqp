"""맞은편 트럭 뒤에서 드러나는 오토바이 시나리오의 시험 관리 도우미(CARLA 없이 계산 가능한 부분).

- 무작위 조건 뽑기(시드 고정 → 같은 시드면 같은 주행)
- 오토바이 경로: 맞은편 차로(지도 경로) 안에서만 옆 위치·S자 흔들림을 준다. 중앙선은 넘지 않는다.
- 오토바이 추월 계획(plan_overtake, Overtake): 트럭 뒤에 숨어 오다가 중앙선 쪽으로 나와 트럭을 앞지르고
  교차로 들어가기 전에 원래 차로로 돌아온다. headway_s = 돌아온 뒤 교차 구간에 닿기까지 시간(초)
- 교차로 다른 차량(sample_traffic, plan_traffic): 맞은편 앞차·뒤차, 우리 차 뒤 차, 옆 도로 신호 대기 차
- 차량끼리 겹치지 않는지 미리 1차원으로 검사(check_schedule) → 겹치는 배경 차는 빼고 기록
- 결과 기록: M-route-planned.json, M-trajectory.csv, paths.svg

여기 값들은 시험 관리(상대 차량 움직임)용이다. 자율차 A의 판단에는 전달하지 않는다.
"""
import csv
import json
import math
import random

KMH = 1 / 3.6

DEFAULTS = dict(
    moto_kmh=(60., 100.),          # 오토바이 속도 범위(사용자 지정: 최고 100 km/h)
    headway_s=(0.3, 2.0),          # 트럭 뒤끝 → 오토바이 앞이 교차 구간에 닿는 시간 간격
    lateral_m=(-0.8, 0.8),         # 차로 안 옆 위치(차로 중심 기준). 차로 폭 3.3 m, 오토바이 폭 약 0.8 m
    wiggle_amp_m=(0.0, 0.35),      # 차로 안 S자 흔들림 진폭
    wiggle_len_m=(15., 40.),       # 흔들림 파장
    truck_kmh=(25., 40.),          # 트럭 속도
    right_turn_ratio=0.15,         # 이 비율만큼 오토바이가 교차로에서 우회전(우리 경로와 안 겹침: 헛 대기 확인)
    truck_eta_s=(6.0, 12.0),       # 시작 후 트럭 앞끝이 교차 구간에 닿는 시각 목표(우리 차가 정지선에서 판단할 때 트럭이 다가오는 중)
                                   # 오토바이가 트럭 뒤에서 출발할 거리가 모자라면 늦춰짐(기록: truck_eta_eff_s)
)


def sample_params(seed, cfg=None):
    """시드 하나로 한 주행의 무작위 조건을 뽑는다. 같은 시드 → 같은 값."""
    c = dict(DEFAULTS, **(cfg or {}))
    rng = random.Random(seed)
    u = lambda key: rng.uniform(*c[key])
    p = dict(seed=seed, moto_kmh=u('moto_kmh'), headway_s=u('headway_s'), lateral_m=u('lateral_m'),
             wiggle_amp_m=u('wiggle_amp_m'), wiggle_len_m=u('wiggle_len_m'), wiggle_phase=rng.uniform(0, 2*math.pi),
             truck_kmh=u('truck_kmh'))
    p['truck_eta_s'] = rng.uniform(*c['truck_eta_s'])
    p['right_turn'] = rng.random() < c['right_turn_ratio']
    p['moto_m_s'] = p['moto_kmh'] * KMH
    p['truck_m_s'] = p['truck_kmh'] * KMH
    return p


def offset_route(route, params, junction_y, fade_m=10.):
    """지도 경로(맞은편 차로 중심선)를 옆으로 민다. 교차로(junction_y) 앞 fade_m 동안 0으로 줄여
    교차로 안에서는 원래 차로 중심을 따른다(경로 오차·중앙선 침범 방지).
    남쪽(+y)으로 가는 경로 기준. 반환: 새 경로(dict 목록, 원본은 그대로)."""
    out = []
    dist = 0.
    last = None
    for p in route:
        if last is not None:
            dist += math.hypot(p['x'] - last['x'], p['y'] - last['y'])
        last = p
        to_junction = junction_y - p['y']                    # 교차로까지 남은 거리(남쪽 진행)
        k = 0. if to_junction <= 0 else min(1., to_junction / fade_m)
        shift = k * (params['lateral_m'] + params['wiggle_amp_m'] *
                     math.sin(2*math.pi*dist/params['wiggle_len_m'] + params['wiggle_phase']))
        yaw = math.radians(p['yaw'])
        nx, ny = -math.sin(yaw), math.cos(yaw)               # 진행 방향 왼쪽
        q = dict(p)
        q['x'] = p['x'] + nx * shift
        q['y'] = p['y'] + ny * shift
        q['lateral_shift_m'] = shift
        out.append(q)
    for a, b in zip(out, out[1:]):
        a['yaw'] = math.degrees(math.atan2(b['y'] - a['y'], b['x'] - a['x']))
    return out


class PathMover:
    """시험용 상대(트럭·오토바이)를 경로 위에서 정한 속도로 정확히 움직인다(물리 대신 위치 지정).
    같은 시드면 같은 움직임이 나오게 하려는 시험 관리 장치다. 자율차 A는 물리로 달린다."""

    def __init__(self, route, s0=0.):
        if len(route) < 2:
            raise ValueError('경로 점이 부족함')
        self.route = route
        self.arc = [0.]
        for a, b in zip(route, route[1:]):
            self.arc.append(self.arc[-1] + math.hypot(b['x'] - a['x'], b['y'] - a['y']))
        self.s = s0

    @property
    def length(self):
        return self.arc[-1]

    def advance(self, ds):
        self.s = min(self.length, self.s + ds)
        return self.pose()

    def pose(self, s=None):
        s = self.s if s is None else s
        s = max(0., min(self.length, s))
        lo, hi = 0, len(self.arc) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if self.arc[mid] <= s:
                lo = mid
            else:
                hi = mid
        a, b = self.route[lo], self.route[hi]
        seg = max(1e-9, self.arc[hi] - self.arc[lo])
        t = (s - self.arc[lo]) / seg
        return dict(x=a['x'] + t*(b['x'] - a['x']), y=a['y'] + t*(b['y'] - a['y']),
                    z=a.get('z', 0.) + t*(b.get('z', 0.) - a.get('z', 0.)),
                    yaw=math.degrees(math.atan2(b['y'] - a['y'], b['x'] - a['x'])))

    @property
    def done(self):
        return self.s >= self.length - 1e-6


def lane_shift_ok(route, lane_center_x, lane_half=1.65, body_half=0.45):
    """오토바이 차체가 맞은편 차로 안(중앙선 x=0 포함 금지)에 머무는지. 남북 직선 구간만 검사."""
    for p in route:
        if abs(p.get('lateral_shift_m', 0.)) < 1e-9:
            continue
        if abs(p['x'] - lane_center_x) + body_half > lane_half:
            return False
    return True


def moto_spawn_due(now, truck_tail_y, truck_m_s, conflict_y, moto_front_y, moto_m_s, headway_s):
    """오토바이를 지금 등장시켜야 하는가. 남쪽(+y) 진행 기준.
    목표: 오토바이 앞이 conflict_y에 닿는 시각 = 트럭 뒤끝이 conflict_y에 닿는 시각 + headway_s."""
    tail_eta = max(0., (conflict_y - truck_tail_y) / max(truck_m_s, .1))
    moto_eta = (conflict_y - moto_front_y) / max(moto_m_s, .1)
    return moto_eta >= tail_eta + headway_s - 1e-9


def write_motorcycle_outputs(out, planned_route, params, rows, vehicle='M'):
    """오토바이 계획 경로와 실제 주행 기록을 따로 남긴다."""
    (out / 'M-route-planned.json').write_text(json.dumps(dict(params=params, route=planned_route),
                                                         ensure_ascii=False, indent=1))
    keys = ['frame', 'sim_s', 'x', 'y', 'yaw', 'speed_m_s', 'throttle', 'brake', 'steer']
    with (out / 'M-trajectory.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction='ignore')
        w.writeheader()
        for r in rows:
            if r.get('vehicle') == vehicle:
                w.writerow(r)


def write_paths_svg(path, layers, markers=(), title='', scale=6., pad=6., view=None, min_width=560.):
    """위에서 본 경로 그림. layers: [dict(points=[(x,y)...], color, dash, width, label)].
    markers: [dict(x, y, color, label)]. 화면 위쪽 = 북쪽(-y).
    view=(x0, x1, y0, y1)이면 그 범위만 그림(교차로 주변 확대). 범례·제목은 아래에 줄바꿈해 넣음."""
    from xml.sax.saxutils import escape
    if view is not None:
        vx0, vx1, vy0, vy1 = view
        inside = lambda p: vx0 <= p[0] <= vx1 and vy0 <= p[1] <= vy1
        layers = [dict(l, points=[p for p in l['points'] if inside(p)]) for l in layers]
        markers = [m for m in markers if inside((m['x'], m['y']))]
    xs = [p[0] for l in layers for p in l['points']] + [m['x'] for m in markers]
    ys = [p[1] for l in layers for p in l['points']] + [m['y'] for m in markers]
    if not xs:
        xs, ys = [0.], [0.]
    x0, x1, y0, y1 = min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad
    w = max((x1 - x0) * scale, min_width)
    x0 -= (w / scale - (x1 - x0)) / 2                      # 좁은 그림은 가운데 정렬
    h = (y1 - y0) * scale
    X = lambda x: (x - x0) * scale
    Y = lambda y: (y - y0) * scale
    # 범례 줄 배치
    legend, lx, row = [], 8, 0
    drawn = [l for l in layers if len(l['points']) >= 2]
    for l in drawn:
        if not l.get('label'):
            continue                                  # 이름 없는 선(같은 종류 반복)은 범례에 안 넣음
        step = 30 + 12 * len(l.get('label', ''))
        if lx + step > w - 8 and lx > 8:
            lx, row = 8, row + 1
        legend.append((l, lx, row)); lx += step
    title_lines = [title] if 7 * len(title) < w - 16 else title.split(' · ', 1)
    foot = 18 * len(title_lines) + 18 * (row + 1) + 10
    out = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %.0f %.0f" width="%.0f" height="%.0f" '
           'font-family="sans-serif" font-size="12">' % (w, h + foot, w, h + foot),
           '<rect width="100%" height="100%" fill="#ffffff"/>']
    # 10 m 축척 막대
    out.append('<line x1="8" y1="12" x2="%.1f" y2="12" stroke="#333" stroke-width="2"/>'
               '<text x="%.1f" y="16" fill="#333">10 m · 위=북</text>' % (8 + 10 * scale, 14 + 10 * scale))
    for l in drawn:
        pts = ' '.join('%.1f,%.1f' % (X(p[0]), Y(p[1])) for p in l['points'])
        dash = ' stroke-dasharray="%s"' % l['dash'] if l.get('dash') else ''
        out.append('<polyline points="%s" fill="none" stroke="%s" stroke-width="%s"%s/>' %
                   (pts, l['color'], l.get('width', 2), dash))
    for m in markers:
        out.append('<circle cx="%.1f" cy="%.1f" r="5" fill="%s"/><text x="%.1f" y="%.1f" fill="%s">%s</text>' %
                   (X(m['x']), Y(m['y']), m['color'], X(m['x']) + 7, Y(m['y']) - 6, m['color'], escape(m.get('label', ''))))
    ty = h + 18
    for t in title_lines:
        out.append('<text x="8" y="%.0f" fill="#333">%s</text>' % (ty, escape(t))); ty += 18
    for l, lx, r in legend:
        dash = ' stroke-dasharray="%s"' % l['dash'] if l.get('dash') else ''
        yy = ty + 18 * r
        out.append('<line x1="%d" y1="%.0f" x2="%d" y2="%.0f" stroke="%s" stroke-width="3"%s/>'
                   '<text x="%d" y="%.0f" fill="#333">%s</text>' %
                   (lx, yy - 4, lx + 18, yy - 4, l['color'], dash, lx + 22, yy, escape(l.get('label', ''))))
    out.append('</svg>')
    path.write_text('\n'.join(out), encoding='utf-8')



# ---------------------------------------------------------------- 오토바이 추월
def smoothstep(u):
    u = max(0., min(1., u))
    return u * u * (3 - 2 * u)


def plan_overtake(p, s_conf, s_j, truck_len, moto_len, T_out=.8, T_in=.8, gap_ahead=3., gap_out_extra=2.):
    """경로 거리(s, 진행 방향으로 증가) 기준 추월 계획. 모든 s는 '앞끝' 기준.
    s_conf: 교차 구간 시작(A 좌회전 경로와 겹치는 곳), s_j: 교차로 입구.
    E 시각: 오토바이 뒤끝이 트럭 앞끝 + gap_ahead 를 지나 원래 차로로 돌아오기 시작하는 순간."""
    vm, vt = p['moto_m_s'], p['truck_m_s']
    dv = vm - vt
    if dv <= .5:
        raise ValueError('오토바이가 트럭보다 빨라야 추월 가능')
    s_done = min(s_conf - vm * p['headway_s'], s_j - 2.)        # 원래 차로로 다 돌아온 위치(교차로 2 m 전까지)
    s_mE = s_done - vm * T_in
    s_tE = s_mE - moto_len - gap_ahead
    gap_out = dv * T_out + gap_out_extra                         # 이 거리까지 다가오면 옆으로 나가기 시작
    t_need = (moto_len + gap_ahead + truck_len + gap_out) / dv + .3
    t_max = (s_tE - truck_len - .5) / vt
    t_E_want = p['truck_eta_s'] - (s_conf - s_tE) / vt          # 트럭이 목표 시각에 교차 구간에 닿으려면 E 는 이때
    t_E = min(max(t_E_want, t_need), t_max)
    return dict(ok=t_need <= t_max, s_done=s_done, s_mE=s_mE, s_tE=s_tE, t_E=t_E, t_need=t_need, t_max=t_max,
                truck_front0=s_tE - vt * t_E, moto_front0=s_mE - vm * t_E,
                lead_eff_s=(s_conf - s_done) / vm, gap_out=gap_out, T_out=T_out, T_in=T_in, gap_ahead=gap_ahead,
                truck_eta_eff_s=t_E + (s_conf - s_tE) / vt, adjusted=abs(t_E - t_E_want) > 1e-6)


class Overtake:
    """오토바이 옆 이동 상태. update(t, 오토바이 앞 s, 트럭 뒤끝 s, 트럭 앞끝 s, 오토바이 길이) → k(0=제 차로, 1=옆 차로)."""

    def __init__(self, plan):
        self.plan = plan
        self.phase, self.t0, self.k = '뒤따름', None, 0.
        self.events = []

    def update(self, t, moto_front, truck_tail, truck_front, moto_len):
        P = self.plan
        if self.phase == '뒤따름' and truck_tail - moto_front <= P['gap_out']:
            self.phase, self.t0 = '나가는 중', t; self.events.append((t, '추월 시작', moto_front))
        if self.phase == '나가는 중':
            self.k = smoothstep((t - self.t0) / P['T_out'])
            if self.k >= 1.:
                self.phase = '옆 통과'
        if self.phase == '옆 통과' and moto_front - moto_len >= truck_front + P['gap_ahead'] - 1e-6:
            self.phase, self.t0 = '돌아오는 중', t; self.events.append((t, '트럭 앞으로 나옴', moto_front))
        if self.phase == '돌아오는 중':
            self.k = 1. - smoothstep((t - self.t0) / P['T_in'])
            if self.k <= 0.:
                self.phase = '완료'; self.events.append((t, '원래 차로 복귀', moto_front))
        return self.k


def lateral_random(p, s, s_j, fade_m=10.):
    """차로 안 무작위 옆 위치(+S자). 교차로 fade_m 앞부터 0으로 줄어든다."""
    k = max(0., min(1., (s_j - s) / fade_m))
    return k * (p['lateral_m'] + p['wiggle_amp_m'] * math.sin(2 * math.pi * s / p['wiggle_len_m'] + p['wiggle_phase']))


# ---------------------------------------------------------------- 교차로 다른 차량
TRAFFIC_DEFAULTS = dict(
    lead=(0, 2),                 # 맞은편 앞차(트럭보다 먼저 지나감) 대수
    lead_gap_s=(4.0, 9.0),       # 앞차가 트럭보다 몇 초 먼저 교차 구간에 닿는지(차마다 누적)
    lead_speed_add_m_s=(1., 4.), # 트럭보다 이만큼 빠름(트럭에 따라잡히지 않게)
    trail=(0, 2),                # 맞은편 뒤차(트럭 뒤) 대수
    trail_gap_s=(3.0, 8.0),      # 트럭 뒤끝보다 몇 초 뒤 교차 구간에 닿는지(누적)
    trail_speed_sub_m_s=(.5, 3.),
    behind_A=(0, 2),             # 우리 차 뒤에 줄 선 차(정지선까지만 따라옴)
    cross_per_lane=(0, 2),       # 옆 도로(동·서) 진입 차로마다 신호 대기 차
    turn_probs=(('straight', .6), ('right', .25), ('left', .15)),
)


def sample_traffic(seed, cfg=None):
    c = dict(TRAFFIC_DEFAULTS, **(cfg or {}))
    rng = random.Random(seed * 7919 + 17)          # 오토바이 조건과 따로 뽑음(배경 차를 바꿔도 오토바이 조건은 같음)
    pick = lambda: rng.choices([k for k, _ in c['turn_probs']], [w for _, w in c['turn_probs']])[0]
    n = lambda key: rng.randint(int(c[key][0]), int(c[key][1]))
    t = dict(lead=[], trail=[], behind_A=[], cross=[])
    for _ in range(n('lead')):
        t['lead'].append(dict(kind=pick(), gap_s=rng.uniform(*c['lead_gap_s']), add=rng.uniform(*c['lead_speed_add_m_s'])))
    for _ in range(n('trail')):
        t['trail'].append(dict(kind=pick(), gap_s=rng.uniform(*c['trail_gap_s']), sub=rng.uniform(*c['trail_speed_sub_m_s'])))
    t['behind_A'] = [dict(gap_m=rng.uniform(1.5, 3.5)) for _ in range(n('behind_A'))]
    for road in (2, 4):
        for lane in (1, 2):
            for i in range(n('cross_per_lane')):
                t['cross'].append(dict(road=road, lane=lane, index=i, jitter_m=rng.uniform(-.6, .6)))
    t['model_seed'] = rng.randrange(10 ** 6)
    return t


def plan_traffic(traffic, plan, p, s_conf, truck_len, car_len=4.8, moto_len=2.2):
    """맞은편 앞차·뒤차 일정(경로 s, 시각). 반환: [dict(name, kind, v, front0, spawn_t, length)]"""
    vt = p['truck_m_s']
    t_truck_conf = (s_conf - plan['truck_front0']) / vt
    t_tail_conf = (s_conf + truck_len - plan['truck_front0']) / vt
    out = []
    t_a = t_truck_conf
    for i, l in enumerate(traffic['lead']):
        t_a -= l['gap_s']
        if t_a < 1.0:
            break
        v = vt + l['add']
        f0 = s_conf - v * t_a
        out.append(dict(name='L%d' % (i + 1), kind=l['kind'], v=v, front0=f0, length=car_len,
                        spawn_t=max(0., (car_len - f0) / v)))
    t_a = t_tail_conf
    behind = plan['moto_front0'] - moto_len - 8.       # 뒤차는 오토바이보다도 뒤에서 출발(오토바이가 뒤차까지 추월하지 않게)
    for i, l in enumerate(traffic['trail']):
        t_a += l['gap_s']
        v = max(3., vt - l['sub'])
        f0 = min(s_conf - v * t_a, behind)
        behind = f0 - car_len - 8.
        out.append(dict(name='R%d' % (i + 1), kind=l['kind'], v=v, front0=f0, length=car_len,
                        spawn_t=max(0., (car_len - f0) / v)))
    return out


def check_schedule(items, plan, p, s_j, ends, truck_len, moto_len, t_end=60., dt=.05):
    """맞은편 차들이 같은 길 위에서 겹치는지 1차원으로 미리 검사.
    items: plan_traffic 결과. ends: {kind: 경로 길이}(끝에 닿으면 숨김). 반환: 겹친 쌍 [(이름, 이름, 시각)]."""
    vm, vt = p['moto_m_s'], p['truck_m_s']
    moto_kind = 'right' if p['right_turn'] else 'straight'
    movers = [dict(name='T', kind='straight', v=vt, front0=plan['truck_front0'], length=truck_len, spawn_t=0.),
              dict(name='M', kind=moto_kind, v=vm, front0=plan['moto_front0'], length=moto_len,
                   spawn_t=max(0., (moto_len - plan['moto_front0']) / vm))] + list(items)
    ot = Overtake(plan)
    bad, seen = [], set()
    t = 0.
    while t <= t_end:
        pos = {}
        for m in movers:
            if t + 1e-9 < m['spawn_t']:
                continue
            f = m['front0'] + m['v'] * t
            if f >= ends[m['kind']]:
                continue                          # 경로 끝에 닿으면 숨김(실제 시험과 같은 규칙)
            pos[m['name']] = (f, m)
        k = 0.
        if 'M' in pos and 'T' in pos:
            k = ot.update(t, pos['M'][0], pos['T'][0] - truck_len, pos['T'][0], moto_len)
        names = sorted(pos)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                fa, ma = pos[a]; fb, mb = pos[b]
                if 'M' in (a, b) and k > .3:
                    continue                      # 오토바이가 옆 차로에 있음
                shared = ma['kind'] == mb['kind'] or (fa < s_j and fb < s_j)
                if not shared:
                    continue
                lo_a, lo_b = fa - ma['length'], fb - mb['length']
                if fa + .5 > lo_b and fb + .5 > lo_a and (a, b) not in seen:
                    seen.add((a, b)); bad.append((a, b, round(t, 2)))
        t += dt
    return bad


def settle_traffic(items, plan, p, s_j, ends, truck_len, moto_len):
    """겹치는 배경 차를 뒤쪽 번호부터 빼서 겹침이 없게 만든다. 트럭·오토바이는 빼지 않는다."""
    items = list(items)
    dropped = []
    while True:
        bad = check_schedule(items, plan, p, s_j, ends, truck_len, moto_len)
        extra = [n for a, b, _ in bad for n in (a, b) if n not in ('T', 'M')]
        if not extra:
            return items, dropped, bad
        victim = sorted(extra)[-1]
        dropped.append(victim)
        items = [i for i in items if i['name'] != victim]
