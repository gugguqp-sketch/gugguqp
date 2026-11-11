"""시험 오토바이 M 을 '사람 운전자처럼' 움직이는 운전자 모델 (선택 실행, 설정 키 M_driver).

v29 의 M 은 정해진 시점에 정해진 경로로 추월한다. 이 모델은 M 이 스스로 보고 판단한다.
  - 반응 지연: A 의 위치·속도를 0.5~1.2 초 늦게 알아챈다 (성격별).
  - 앞차 따라가기: IDM(Intelligent Driver Model, 앞차와의 거리·속도 차이로 가감속을 정하는 교통 시뮬레이션 표준 모델).
  - 추월 판단: 맞은편 차가 지나갔는지, A 를 비켜 갈 틈(받아들이는 최소 간격)이 있는지 보고 스스로 결정. 없으면 기다림.
  - 경로를 그때그때: 0.2 초마다 지금 위치에서 A 를 비켜 가는 길이 아직 안전한지 확인.
    모자라면 더 바깥으로 돌거나 복귀를 늦추고, 그래도 안 되면 급제동한다.
  - 불완전한 조작: 원하는 속도에 느린 흔들림(성격별 크기), 차로 안 위치 선호(비켜나는 폭)에 무작위 차이.
  - 성격: 김동범 외(2023) 이륜차 난폭운전 평가 항목(급가속·급회전)을 단계 1~3 성격 값으로 (반응 시간, 원하는 속도,
    받아들이는 최소 간격, 가속 세기, 진로변경 횡가속도 한도, 복귀 여유, 대기 거리, 인내 시간).

시험 상대역 전용이다. M 은 A 의 실제 차체(정답 정보)를 지연시켜 본다. 이 값은 A 의 판단 코드에 전달하지 않는다.
조향 잡음은 넣지 않았다. 팀 시험은 경로 오차 0.5 m 를 넘으면 중단하므로, '불완전한 조작'은 속도 흔들림과
비켜나는 폭 차이로만 표현한다.
"""
import copy
import math
import random
from collections import deque

LANE_X = 1.65                 # A·M 진행 차로(북쪽 방향) 중심 x
PASS_X_LIMIT = -1.65          # 반대 차로 쪽으로 더 나가지 않음 (overtaker 포장면 안쪽, 기존 무작위 M 과 같은 한계)
HARD_MIN_M = 0.9              # 어떤 성격이라도 계획 간격이 이보다 작으면 진행하지 않음 (시험 중단 기준 0.5 m + 추종 오차 여유)
SPEED_CAP_M_S = 23.0          # 팀 설정 M 최고 24 m/s 아래
REPLAN_S = 0.2
MIN_SHIFT_M = 14.0            # 빠를 때 이보다 짧게 비켜나지 않음 (v29 28 m, 무작위 M 최소 12 m). 느리면 min_shift() 로 7 m 까지
HORIZON_S = 4.0
HARD_BRAKE_M_S2 = 7.0
STEP_M = 0.25

# 성격 범위. 단계는 v29 M 대비 상대 강도 (논문의 L1~L5 수치 기준은 본문에 표가 없어 쓰지 않음).
PERSONALITIES = {
    1: dict(name='보통', reaction_s=(0.9, 1.2), cruise_m_s=(16.0, 18.0), accel_m_s2=(2.0, 2.5), comfort_brake_m_s2=(2.5, 3.0),
            time_gap_s=(1.2, 1.5), wait_gap_m=(8.0, 12.0), accept_clearance_m=(1.5, 1.8), return_gap_m=(5.0, 7.0),
            lat_accel_m_s2=(3.5, 4.5), return_span_m=(22.0, 26.0), pass_x=(-1.65, -1.40), patience_s=(3.0, 5.0),
            approach_m_s=(7.0, 8.0), anticipate_m=(4.0, 6.0), throttle=(0.60, 0.70), speed_noise=(0.02, 0.03), suspect_turn_p=1.0),
    2: dict(name='공격적', reaction_s=(0.7, 0.9), cruise_m_s=(18.0, 21.0), accel_m_s2=(2.5, 3.5), comfort_brake_m_s2=(3.0, 4.0),
            time_gap_s=(0.8, 1.1), wait_gap_m=(6.0, 8.0), accept_clearance_m=(1.2, 1.5), return_gap_m=(3.5, 5.0),
            lat_accel_m_s2=(4.0, 5.0), return_span_m=(19.0, 23.0), pass_x=(-1.45, -1.20), patience_s=(1.5, 3.0),
            approach_m_s=(8.0, 9.5), anticipate_m=(2.0, 4.0), throttle=(0.70, 0.82), speed_noise=(0.03, 0.05), suspect_turn_p=0.5),
    3: dict(name='매우 공격적', reaction_s=(0.5, 0.7), cruise_m_s=(20.0, 22.0), accel_m_s2=(3.5, 4.5), comfort_brake_m_s2=(4.0, 5.0),
            time_gap_s=(0.5, 0.8), wait_gap_m=(4.0, 6.0), accept_clearance_m=(0.95, 1.2), return_gap_m=(2.5, 3.5),
            lat_accel_m_s2=(5.0, 6.0), return_span_m=(17.0, 21.0), pass_x=(-1.30, -1.20), patience_s=(0.5, 1.5),
            approach_m_s=(9.5, 11.0), anticipate_m=(0.0, 2.0), throttle=(0.80, 0.90), speed_noise=(0.05, 0.08), suspect_turn_p=0.0),
}


def new_rng(seed):
    return random.Random(seed)


def sample_personality(level, rng):
    if level not in PERSONALITIES:
        raise ValueError('단계는 1, 2, 3 중 하나')
    spec = PERSONALITIES[level]
    p = dict(level=level, level_name=spec['name'])
    for k, v in spec.items():
        if isinstance(v, tuple):
            p[k] = round(rng.uniform(*v), 3)
    p['keep_clearance_m'] = round(max(HARD_MIN_M, p['accept_clearance_m'] - 0.25), 3)
    p['suspect_turn'] = rng.random() < spec['suspect_turn_p']      # 교차로 앞 A 가 좌회전할 수도 있다고 의심하는지
    p['noise_seed'] = rng.randrange(1 << 30)
    return p


def apply_driver(cfg, personality, seed):
    """기준 설정(v29 또는 flow)을 복사해 M 운전자 모델만 켠다. A·B·C·보행자·신호 설정은 그대로."""
    out = copy.deepcopy(cfg)
    out.pop('M_random', None)                       # 정해진 추월 계획(무작위 M)과 함께 쓰지 않음
    out['version'] = str(cfg.get('version', 'v29')) + '-driverM'
    out['description'] = cfg.get('description', '') + ' + 시험 오토바이 M 사람 운전자 모델(시드 %s, 단계 %s)' % (seed, personality['level'])
    out['random_used'] = True
    out['seed'] = seed
    s = dict(out.get('M_surprise', {}))
    s['throttle'] = personality['throttle']
    out['M_surprise'] = s
    m = dict(out['vehicles']['M'])
    m['cruise_m_s'] = personality['cruise_m_s']
    out['vehicles'] = dict(out['vehicles'], M=m)
    out['M_driver'] = dict(personality, seed=seed,
                           reference='김동범 외(2023) 대한공간정보학회지 31(4) 43-51 평가 항목(급가속·급회전)을 성격 값으로, IDM 앞차 추종')
    return out


# ---------------------------------------------------------------- 기하
def _rect(cx, cy, yaw_deg, half, off=(0.0, 0.0)):
    a = math.radians(yaw_deg)
    c, s = math.cos(a), math.sin(a)
    ox, oy = off
    hx, hy = half
    pts = []
    for lx, ly in ((hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy)):
        lx, ly = lx + ox, ly + oy
        pts.append((cx + c * lx - s * ly, cy + s * lx + c * ly))
    return pts


def _seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = dx * dx + dy * dy
    t = 0.0 if L < 1e-12 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _inside(p, poly):
    sign = None
    for a, b in zip(poly, poly[1:] + poly[:1]):
        cr = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if abs(cr) < 1e-12:
            continue
        if sign is None:
            sign = cr > 0
        elif sign != (cr > 0):
            return False
    return True


def poly_distance(P, Q):
    if any(_inside(p, Q) for p in P) or any(_inside(q, P) for q in Q):
        return 0.0
    best = 1e9
    for p in P:
        for a, b in zip(Q, Q[1:] + Q[:1]):
            best = min(best, _seg_dist(p, a, b))
    for q in Q:
        for a, b in zip(P, P[1:] + P[:1]):
            best = min(best, _seg_dist(q, a, b))
    return best


def _quintic(x0, s0, x1, L):
    """x(0)=x0, x'(0)=s0, x''(0)=0, x(L)=x1, x'(L)=0, x''(L)=0 (d 기준 기울기)."""
    D = x1 - x0 - s0 * L
    e = -s0 * L
    # u = d/L 기준: c3+c4+c5=D, 3c3+4c4+5c5=-s0*L, 6c3+12c4+20c5=0 (크라메르 공식)
    A = [[1, 1, 1], [3, 4, 5], [6, 12, 20]]
    b = [D, e, 0.0]
    det = lambda m: (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                     + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    d0 = det(A)
    cs = []
    for k in range(3):
        Ak = [row[:] for row in A]
        for r in range(3):
            Ak[r][k] = b[r]
        cs.append(det(Ak) / d0)
    c3, c4, c5 = cs

    def f(d):
        u = max(0.0, min(1.0, d / L))
        if d >= L:
            return x1, 0.0, 0.0
        x = x0 + s0 * L * u + c3 * u ** 3 + c4 * u ** 4 + c5 * u ** 5
        xu = s0 * L + 3 * c3 * u ** 2 + 4 * c4 * u ** 3 + 5 * c5 * u ** 4
        xuu = 6 * c3 * u + 12 * c4 * u ** 2 + 20 * c5 * u ** 3
        return x, xu / L, xuu / (L * L)
    return f


def min_shift(v):
    """느린 출발(서 있다가 비켜 감)일 때는 짧게, 빠를수록 길게: 7~14 m."""
    return max(7.0, min(MIN_SHIFT_M, 4.0 + 1.0 * v))


def shift_length(v, dx, lat_accel, minimum=6.0):
    """진로변경 길이: 5차 곡선의 최대 곡률(5.7735·dx/L²) x 속도² 가 횡가속도 한도 안."""
    if abs(dx) < 1e-6:
        return minimum
    return max(minimum, math.sqrt(max(v, 3.0) ** 2 * 5.7735 * abs(dx) / lat_accel))


def make_route(pose, rear_x, pass_x, shift_len, return_start_y, return_span, end_y=-75.0, lane_x=LANE_X):
    """지금 뒤 차축 위치·방향에서 이어지는 경로 (차체 중심 점 목록, 팀 경로 형식).
    1) pass_x 로 비켜나기(현재 진행 방향에서 매끄럽게 시작) 2) return_start_y 부터 return_span 동안 차로 복귀 3) 직진."""
    h = math.radians(pose['yaw'])
    rx, ry = pose['x'] + rear_x * math.cos(h), pose['y'] + rear_x * math.sin(h)
    slope = math.cos(h) / max(1e-3, -math.sin(h))          # dx / d(북쪽 거리)
    slope = max(-0.6, min(0.6, slope))
    if ry - return_start_y < 0.5:                              # 이미 복귀 지점을 지남: 지금부터 바로 복귀
        segs = [('ret', ry, _quintic(rx, slope, lane_x, return_span), return_span)]
    else:
        shift_len = min(shift_len, max(4.0, ry - return_start_y - 0.5))
        segs = [('shift', ry, _quintic(rx, slope, pass_x, shift_len), None),
                ('ret', return_start_y, _quintic(pass_x, 0.0, lane_x, return_span), return_span)]
    pts = []
    n = int((ry - end_y) / STEP_M) + 1
    for i in range(n):
        y = ry - i * STEP_M
        seg = segs[-1] if y <= segs[-1][1] else segs[0]
        x, sl, _ = seg[2](seg[1] - y)
        yaw = math.atan2(-1.0, sl)
        pts.append(dict(x=x - rear_x * math.cos(yaw), y=y - rear_x * math.sin(yaw), z=0.0, yaw=math.degrees(yaw), pitch=0.0, roll=0.0,
                        road_id=0, lane_id=0, s=i * STEP_M, lane_width=3.3, rear=(x, y), curv=seg[2](seg[1] - y)[2]))
    return pts


# ---------------------------------------------------------------- 운전자
class MotorcycleDriver:
    """매 프레임 sense() 로 실제 상태를 넣고 step() 으로 목표 속도와 (바뀌었으면) 새 경로를 받는다.

    판단은 '시간까지 맞춘 예측 간격'으로 한다: 내가 이 경로를 이 속도로 가면 τ 초 뒤 어디에 있고,
    그때 A 는 (늦게 본 마지막 모습에서) 어디 있을지 -> 0~4 초 동안 가장 가까운 차체 간격.
    A 의 미래는 사람처럼 몇 가지로 의심한다: 지금처럼 계속 / (서 있으면) 곧 출발 / (성격에 따라) 교차로에서 좌회전.
    """

    def __init__(self, p, rear_x, m_half, m_off=(0.0, 0.0), base_return_start_y=7.0, end_y=-75.0):
        self.p = p
        self.rear_x, self.m_half, self.m_off = rear_x, m_half, m_off
        self.base_return_start_y = base_return_start_y
        self.end_y = end_y
        self.buf = deque()
        self.mode = 'FOLLOW'
        self.route, self.arc, self.plan = None, None, None
        self.last_check = -1e9
        self.c_clear_at = None
        self.launched_at = None
        self.braking = False
        self.events = []
        self.log = dict(replans=0, brakes=0, waits=0, min_planned_clearance_m=None, decisions=[])
        self.rng = random.Random(p.get('noise_seed', 0))
        self.noise, self.noise_t = 0.0, None
        self.waiting_logged = False
        self.a_half = None
        self.last_reason = ''
        self.ok_streak = 0
        self.a_still_since = None

    # ---------------- 지각: 반응 시간만큼 늦게 본다
    def sense(self, now, a_poly, a_speed, a_yaw, c_clear):
        self.buf.append((now, [tuple(q) for q in a_poly], a_speed, a_yaw, bool(c_clear)))
        keep = self.p['reaction_s'] + 1.0                    # 방향 변화(회전 중인지)를 보려고 1 초 더 기억
        while len(self.buf) > 2 and self.buf[1][0] <= now - keep:
            self.buf.popleft()
        if self.a_half is None:
            q = a_poly                                       # 꼭짓점 순서와 관계없이: 긴 변 = 길이, 짧은 변 = 폭
            d1, d2 = math.dist(q[0], q[1]), math.dist(q[0], q[3])
            self.a_half = (max(d1, d2) / 2, min(d1, d2) / 2)

    def perceived(self, now):
        target = now - self.p['reaction_s']
        cur = self.buf[0]
        for item in self.buf:
            if item[0] <= target:
                cur = item
        t, poly, v, yaw, c = cur
        prev = None
        for item in self.buf:
            if item[0] <= t - 0.5:
                prev = item
        w = 0.0
        if prev is not None and t - prev[0] > 1e-3:
            w = math.radians((yaw - prev[3] + 180) % 360 - 180) / (t - prev[0])
        cx, cy = sum(q[0] for q in poly) / 4, sum(q[1] for q in poly) / 4
        return dict(t=t, poly=poly, speed=v, yaw=yaw, yaw_rate=w, cx=cx, cy=cy, c_clear=c)

    def _noise(self, now):
        """느린 속도 흔들림 (Ornstein-Uhlenbeck, 시간 상수 1.5 초)."""
        if self.noise_t is None:
            self.noise_t = now
            return 0.0
        dt = max(0.0, now - self.noise_t)
        self.noise_t = now
        tau, sig = 1.5, self.p['speed_noise']
        self.noise += -self.noise * dt / tau + sig * math.sqrt(2 * dt / tau) * self.rng.gauss(0, 1)
        self.noise = max(-2.5 * sig, min(2.5 * sig, self.noise))
        return self.noise

    # ---------------- A 미래 의심
    def a_hypotheses(self, a):
        """[(이름, 함수 τ->(x, y, yaw))]. 늦게 본 모습을 지금 모습으로 여김(반응 지연)."""
        hyps = []

        def ctrv(v0, w, acc=0.0, vmax=None, dist_cap=None, turn_from_y=None, turn_w=None):
            def f(tau):
                x, y, yaw, v, t, dist = a['cx'], a['cy'], math.radians(a['yaw']), v0, 0.0, 0.0
                dt = 0.1
                while t < tau - 1e-9:
                    step = min(dt, tau - t)
                    v = max(0.0, v + acc * step)
                    if vmax is not None:
                        v = min(v, vmax)
                    ds = v * step
                    if dist_cap is not None:
                        ds = min(ds, max(0.0, dist_cap - dist))
                    ww = w
                    if turn_from_y is not None and y <= turn_from_y:
                        ww = turn_w if v < 1e-6 else -v / 10.0
                    x += ds * math.cos(yaw)
                    y += ds * math.sin(yaw)
                    yaw += ww * step if ds > 0 else 0.0
                    dist += ds
                    t += step
                return x, y, math.degrees(yaw)
            return f
        hyps.append(('지금처럼', ctrv(a['speed'], a['yaw_rate'])))
        if a['speed'] < 0.5 and self.p['anticipate_m'] > 0.05:
            hyps.append(('곧 출발', ctrv(0.0, 0.0, acc=1.5, vmax=4.0, dist_cap=self.p['anticipate_m'])))
        long_still = self.a_still_since is not None and a['t'] - self.a_still_since > 2 * self.p['patience_s'] + 2.0
        if self.p.get('suspect_turn') and not long_still and a['speed'] < 7.0 and 4.0 < a['cy'] < 26.0 and math.cos(math.radians(a['yaw'])) > -0.5:
            # 오래 서 있는 차는 '안 움직이는 차'로 보고 의심을 거둠 (사람이 결국 옆으로 비켜 가는 것)
            hyps.append(('좌회전할지도', ctrv(a['speed'], 0.0, acc=1.5, vmax=4.0, turn_from_y=9.5, turn_w=0.0)))
        return hyps

    # ---------------- 내 미래
    def _arc(self, route):
        arc = [0.0]
        for a_, b_ in zip(route, route[1:]):
            arc.append(arc[-1] + math.hypot(b_['x'] - a_['x'], b_['y'] - a_['y']))
        return arc

    def _at(self, route, arc, s):
        i = max(1, min(len(arc) - 1, _bisect(arc, s)))
        a_, b_ = route[i - 1], route[i]
        w = 0.0 if arc[i] == arc[i - 1] else max(0.0, min(1.0, (s - arc[i - 1]) / (arc[i] - arc[i - 1])))
        return a_['x'] + (b_['x'] - a_['x']) * w, a_['y'] + (b_['y'] - a_['y']) * w, a_['yaw'] + ((b_['yaw'] - a_['yaw'] + 180) % 360 - 180) * w

    def _nearest_s(self, route, arc, pose):
        best, bi = 1e18, 0
        for i in range(0, len(route), 2):
            d = (route[i]['x'] - pose['x']) ** 2 + (route[i]['y'] - pose['y']) ** 2
            if d < best:
                best, bi = d, i
            elif d > best + 400:
                break
        return arc[bi]

    def predicted_clearance(self, route, arc, s0, speed, a, profile='go', v_goal=None):
        """0~4 초 동안 (내 예정 위치, 의심하는 A 위치) 차체 간격의 최소값."""
        v_goal = self.p['cruise_m_s'] if v_goal is None else v_goal
        hyps = self.a_hypotheses(a)
        best, s, v, tau = 1e9, s0, speed, 0.0
        a_front_y = min(q[1] for q in a['poly'])
        while tau <= HORIZON_S + 1e-9:
            mx, my, myaw = self._at(route, arc, s)
            if my < a_front_y - 25.0:
                break
            m = _rect(mx, my, myaw, self.m_half, self.m_off)
            for _, f in hyps:
                ax, ay, ayaw = f(tau)
                if math.hypot(ax - mx, ay - my) > 9.0:
                    continue
                best = min(best, poly_distance(m, _rect(ax, ay, ayaw, self.a_half)))
            dt = 0.1
            if profile == 'go':
                v = min(v_goal, v + self.p['accel_m_s2'] * dt)
            elif profile == 'brake':
                v = max(0.0, v - HARD_BRAKE_M_S2 * dt)
            s += v * dt
            tau += dt
        return best

    # ---------------- 경로 후보
    def _return_start(self, a):
        """A 앞범퍼보다 성격별 여유(return_gap)만큼 앞에서만 A 차로로 돌아온다."""
        a_front = min(q[1] for q in a['poly'])
        if a['speed'] > 0.3:
            a_front += math.sin(math.radians(a['yaw'])) * a['speed'] * 1.5
        return min(self.base_return_start_y, a_front - self.p['return_gap_m'] - self.m_half[0] - abs(self.rear_x))

    def best_plan(self, pose, speed, a, need):
        """성격의 비켜나는 폭부터, 모자라면 더 바깥·복귀 늦추기 순으로 경로 후보를 만들고 예측 간격을 본다."""
        xs, x = [], self.p['pass_x']
        while x >= PASS_X_LIMIT - 1e-9:
            xs.append(round(x, 3))
            x -= 0.15
        if xs[-1] > PASS_X_LIMIT:
            xs.append(PASS_X_LIMIT)
        h = math.radians(pose['yaw'])
        rx = pose['x'] + self.rear_x * math.cos(h)
        r0 = self._return_start(a)
        v_plan = max(speed, 3.0)
        best = None
        for delay in (0.0, 4.0, 8.0):
            for px in xs:
                L = max(min_shift(v_plan), shift_length(v_plan, px - rx, self.p['lat_accel_m_s2']))
                route = make_route(pose, self.rear_x, px, L, r0 - delay, self.p['return_span_m'], self.end_y)
                arc = self._arc(route)
                gap = self.predicted_clearance(route, arc, 0.0, speed, a, 'go')
                cand = dict(route=route, arc=arc, pass_x=px, shift_len=L, return_start_y=r0 - delay, return_delay_m=delay, clearance_m=gap)
                if best is None or gap > best['clearance_m']:
                    best = cand
                if gap >= need:
                    cand['ok'] = True
                    return cand
        best['ok'] = False
        return best

    def idm_target(self, gap, v, v_lead, v0):
        p = self.p
        a, b, s0, T = p['accel_m_s2'], p['comfort_brake_m_s2'], p['wait_gap_m'], p['time_gap_s']
        s_star = s0 + max(0.0, v * T + v * (v - v_lead) / (2 * math.sqrt(a * b)))
        acc = a * (1 - (v / max(v0, 0.1)) ** 4 - (s_star / max(gap, 0.1)) ** 2)
        acc = max(-3 * b, acc)
        return max(0.0, min(v0, v + acc * 0.6)), acc

    def curve_cap(self, route, s, speed):
        """앞 15 m 경로 곡률에서 횡가속도 한도로 정한 속도 (사람이 커브 앞에서 줄이는 것)."""
        kmax = 0.0
        i0 = _bisect(self.arc, s)
        for pt in route[i0:i0 + 60]:
            kmax = max(kmax, abs(pt.get('curv', 0.0)))
        if kmax < 1e-6:
            return SPEED_CAP_M_S
        return max(4.0, math.sqrt(self.p['lat_accel_m_s2'] / kmax))

    @staticmethod
    def lookahead(speed):
        """경로 추종 앞보기 거리: 느릴 때 짧게(코너를 덜 깎음), 빠를 때 v29 값 6 m."""
        return max(2.5, min(6.0, 1.0 + 0.3 * speed))

    def _take(self, plan, now, event=None):
        self.plan, self.route, self.arc = plan, plan['route'], plan['arc']
        if event:
            self.events.append(dict(event=event, sim_s=now, planned_clearance_m=round(plan['clearance_m'], 3),
                                    pass_x=plan['pass_x'], return_start_y=round(plan['return_start_y'], 2)))
        return plan['route']

    def step(self, now, pose, speed, m_poly):
        """반환: desired_m_s, route(새 경로일 때만), mode, reason"""
        a = self.perceived(now)
        p = self.p
        new_route = None
        if a['speed'] < 0.3:
            self.a_still_since = a['t'] if self.a_still_since is None else self.a_still_since
        else:
            self.a_still_since = None
        n = self._noise(now)
        v0 = min(SPEED_CAP_M_S, p['cruise_m_s'] * (1 + n))
        m_front = min(q[1] for q in m_poly)
        m_rear = max(q[1] for q in m_poly)
        a_rear = max(q[1] for q in a['poly'])
        a_front = min(q[1] for q in a['poly'])
        gap = m_front - a_rear
        if a['c_clear'] and self.c_clear_at is None:
            self.c_clear_at = now
        if self.mode == 'FOLLOW':
            target, _ = self.idm_target(gap, speed, a['speed'], min(v0, p['approach_m_s']))   # 교차로 접근 속도
            reason = '앞차 따라가기(IDM) 거리 %.1f m' % gap
            ready = False
            if not a['c_clear']:
                reason += ' · 맞은편 차 통과 대기'
            elif gap > 30.0:
                reason += ' · 아직 멀어 추월 판단 전'
            else:
                moving = a['speed'] > 0.5
                patient = self.c_clear_at is not None and now - self.c_clear_at >= p['patience_s']
                ready = moving or patient
                if not ready:
                    reason += ' · A 가 서 있어 조금 더 지켜봄'
            if ready and now - self.last_check >= (REPLAN_S if not self.waiting_logged else 2 * REPLAN_S):   # 틈이 없던 뒤에는 0.4 초마다 (노트북 부담)
                self.last_check = now
                plan = self.best_plan(pose, speed, a, p['accept_clearance_m'])
                self._note(plan['clearance_m'])
                if plan['ok']:
                    self.mode = 'PASS'
                    self.launched_at = now
                    new_route = self._take(plan, now, '시험 M 운전자 판단: 틈 확인 후 추월 시작')
                    self.events[-1]['A_seen_age_s'] = round(now - a['t'], 2)
                    self.log['decisions'].append(dict(sim_s=round(now, 2), decision='추월 시작', clearance_m=round(plan['clearance_m'], 3),
                                                      pass_x=plan['pass_x'], A_seen_speed_m_s=round(a['speed'], 2)))
                    reason = '예측 간격 %.2f m ≥ 받아들이는 간격 %.2f m → 추월 시작' % (plan['clearance_m'], p['accept_clearance_m'])
                    target = min(v0, speed + p['accel_m_s2'] * 0.6)
                else:
                    if not self.waiting_logged:
                        self.waiting_logged = True
                        self.log['waits'] += 1
                        self.events.append(dict(event='시험 M 운전자 판단: 틈 부족, 추월 보류', sim_s=now, best_clearance_m=round(plan['clearance_m'], 3)))
                    reason = '예측 간격 %.2f m < %.2f m → 기다림' % (plan['clearance_m'], p['accept_clearance_m'])
                self.last_reason = reason
            elif not ready:
                self.last_reason = reason
            if self.mode == 'FOLLOW':
                return dict(desired_m_s=target, route=None, mode='FOLLOW', reason=self.last_reason)
        s_now = self._nearest_s(self.route, self.arc, pose)
        a_cleared = max(q[0] for q in a['poly']) < PASS_X_LIMIT - 0.6      # A 가 서쪽으로 완전히 빠져 내 길을 비움
        passed = m_rear < a_front - p['return_gap_m'] * 0.5 or a_cleared
        if self.mode in ('PASS', 'BRAKE') and now - self.last_check >= REPLAN_S:
            self.last_check = now
            go = self.predicted_clearance(self.route, self.arc, s_now, speed, a, 'go', v0)
            self._note(go)
            if passed:
                self.mode, self.braking = 'DONE', False
                self.events.append(dict(event='시험 M 운전자: A 를 지나감' if not a_cleared else '시험 M 운전자: A 가 길을 비움', sim_s=now))
            elif self.braking:
                plan = self.best_plan(pose, speed, a, p['accept_clearance_m'])
                # 사람처럼 바로 다시 튀어 나가지 않음: 틈이 0.6 초(3 번) 연속 보여야 다시 출발
                self.ok_streak = self.ok_streak + 1 if plan['ok'] else 0
                if self.ok_streak >= 3:
                    self.braking, self.mode, self.ok_streak = False, 'PASS', 0
                    new_route = self._take(plan, now, '시험 M 운전자 판단: 틈 다시 확인, 다시 출발')
                    self.log['replans'] += 1
            elif go < p['keep_clearance_m']:
                plan = self.best_plan(pose, speed, a, p['keep_clearance_m'])
                if plan['ok']:
                    new_route = self._take(plan, now, '시험 M 운전자 판단: A 움직임 보고 경로 수정(더 바깥/복귀 늦춤)')
                    self.log['replans'] += 1
                else:
                    brake = self.predicted_clearance(self.route, self.arc, s_now, speed, a, 'brake')
                    if brake > go + 0.05:
                        self.braking, self.mode = True, 'BRAKE'
                        self.log['brakes'] += 1
                        self.events.append(dict(event='시험 M 운전자 판단: 비켜 갈 틈 없음 → 급제동', sim_s=now, go_clearance_m=round(go, 3),
                                                brake_clearance_m=round(brake, 3), speed_m_s=round(speed, 2)))
                    else:
                        self.events.append(dict(event='시험 M 운전자 판단: 서는 것보다 빠져나가는 게 나음 → 그대로 진행', sim_s=now,
                                                go_clearance_m=round(go, 3), brake_clearance_m=round(brake, 3)))
            else:
                want = self._return_start(a)
                if want < self.plan['return_start_y'] - 1.0 and pose['y'] > self.plan['return_start_y'] + 2.0:
                    plan = self.best_plan(pose, speed, a, p['keep_clearance_m'])
                    if plan['ok']:
                        new_route = self._take(plan, now, '시험 M 운전자 판단: A 가 앞으로 나와 복귀 지점을 늦춤')
                        self.log['replans'] += 1
            if new_route is not None:
                s_now = 0.0
        if self.braking:
            return dict(desired_m_s=0.0, route=new_route, mode='BRAKE', reason='비켜 갈 틈 없음 → 급제동')
        cap = self.curve_cap(self.route, s_now, speed)
        target = min(v0, cap, speed + p['accel_m_s2'] * 0.6)
        return dict(desired_m_s=max(0.0, target), route=new_route, mode=self.mode,
                    reason='추월 중' if self.mode == 'PASS' else '통과 뒤 주행')

    def _note(self, g):
        if g < 1e8:
            cur = self.log['min_planned_clearance_m']
            self.log['min_planned_clearance_m'] = round(g if cur is None else min(cur, g), 3)

    def pop_events(self):
        ev, self.events = self.events, []
        return ev


def _bisect(arr, x):
    lo, hi = 0, len(arr)
    while lo < hi:
        mid = (lo + hi) // 2
        if arr[mid] < x:
            lo = mid + 1
        else:
            hi = mid
    return lo
