"""맞은편 트럭 뒤에서 드러나는 오토바이 시나리오의 시험 관리 도우미(CARLA 없이 계산 가능한 부분).

- 무작위 조건 뽑기(시드 고정 → 같은 시드면 같은 주행)
- 오토바이 경로: 맞은편 차로(지도 경로) 안에서만 옆 위치·S자 흔들림을 준다. 중앙선은 넘지 않는다.
- 오토바이 등장 시각: 트럭 뒤끝이 교차 구간에 닿는 시각 + 시간 간격(headway)에 오토바이 앞이 닿도록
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
)


def sample_params(seed, cfg=None):
    """시드 하나로 한 주행의 무작위 조건을 뽑는다. 같은 시드 → 같은 값."""
    c = dict(DEFAULTS, **(cfg or {}))
    rng = random.Random(seed)
    u = lambda key: rng.uniform(*c[key])
    p = dict(seed=seed, moto_kmh=u('moto_kmh'), headway_s=u('headway_s'), lateral_m=u('lateral_m'),
             wiggle_amp_m=u('wiggle_amp_m'), wiggle_len_m=u('wiggle_len_m'), wiggle_phase=rng.uniform(0, 2*math.pi),
             truck_kmh=u('truck_kmh'))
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
    for l in layers:
        if len(l['points']) < 2:
            continue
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
    for l, _, _ in legend:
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
