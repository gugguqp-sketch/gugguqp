"""사람이 직접 모는 오토바이(수동 조작) 부품. CARLA 없이도 검사할 수 있게 계산 부분을 나눠 둠.

- 입력: 방향키 ↑ 가속, ↓ 감속(브레이크), ←→ 방향, ESC 끝내기
    PygameInput   : pygame 창(키 누름 상태를 그대로 읽음, 권장)
    TerminalInput : pygame 이 없을 때 터미널에서 방향키(키 반복 신호로 '누르는 중'을 흉내, 조금 끊김)
    ScriptInput   : 검사용(시간별로 정해 둔 키)
- MotoDriver : 키 → VehicleControl. 최고 속도 제한(기본 80 km/h), 속도가 높을수록 조향을 작게·부드럽게.
- Judge      : 결정적인 순간 판정(A 칼치기 = 우리 차 왼쪽 옆에 온 순간, C 트럭 양보 옆 = 북쪽 정지선 통과 순간)
               → 유효 / 속도 미달 / (끝까지 없으면) 불성립
- RealTimePacer : 동기 모드 한 칸(dt)이 실제 시간 dt 보다 빨리 끝나면 기다림(사람이 몰 수 있게)
"""
import math
import os
import select
import sys
import time

KEYS = ('up', 'down', 'left', 'right', 'space', 'esc')


# ---------------------------------------------------------------- 입력
class ScriptInput:
    """검사용 입력. steps = [(시작 s, 끝 s, '키 키 ...'), ...]. 시뮬레이션 시각(sim_s)으로 고름."""

    def __init__(self, steps):
        self.steps = [(float(a), float(b), set(k.split())) for a, b, k in steps]
        self.quit = False

    def read(self, sim_s):
        on = set()
        for a, b, k in self.steps:
            if a <= sim_s < b:
                on |= k
        if 'esc' in on:
            self.quit = True
        return {k: (k in on) for k in KEYS}

    def show(self, frame=None):
        pass

    def close(self):
        pass


class TerminalInput:
    """터미널 방향키. 키를 누르고 있으면 터미널이 같은 키를 반복해 보내는 것을 이용:
    마지막 신호 뒤 hold_s 동안은 '누르는 중'으로 봄. 처음 누를 때 반복 시작까지 약 0.5 초 끊길 수 있음."""

    SEQ = {'\x1b[A': 'up', '\x1b[B': 'down', '\x1b[C': 'right', '\x1b[D': 'left',
           '\x1bOA': 'up', '\x1bOB': 'down', '\x1bOC': 'right', '\x1bOD': 'left'}

    def __init__(self, hold_s=.55):
        import termios
        import tty
        self.fd = sys.stdin.fileno(); self.hold_s = hold_s
        self.old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        self.last = {k: -1e9 for k in KEYS}; self.quit = False; self.buf = ''; self.escape_since = None

    def read(self, sim_s=None):
        now = time.monotonic()
        while select.select([self.fd], [], [], 0)[0]:
            ch = os.read(self.fd, 64).decode(errors='ignore')
            if not ch:
                break
            self.buf += ch
        while self.buf:
            for seq, k in self.SEQ.items():
                if self.buf.startswith(seq):
                    self.last[k] = now; self.buf = self.buf[len(seq):]
                    self.escape_since = None
                    break
            else:
                if self.buf.startswith('\x1b') and len(self.buf) < 3:
                    if self.escape_since is None:
                        self.escape_since = now
                    if now - self.escape_since < .07:
                        break
                self.escape_since = None
                if self.buf[0] == ' ':
                    self.last['space'] = now                # 스페이스 = 오토바이 출발
                if self.buf[0] in ('\x1b', 'q', 'Q'):
                    self.quit = True                        # ESC(단독) 또는 q
                self.buf = self.buf[1:]
        return {k: (now - self.last[k] <= self.hold_s) for k in KEYS}

    def show(self, frame=None):
        pass

    def close(self):
        import termios
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)


class PygameInput:
    """pygame 창. 창을 한 번 눌러(초점) 둔 상태에서 방향키가 먹힘. frame(오토바이 카메라 그림)이 오면 창에 그림."""

    def __init__(self, size=(480, 270), title='오토바이 조작: 방향키, ESC 끝'):
        import pygame
        self.pg = pygame
        pygame.init()
        self.screen = pygame.display.set_mode(size)
        pygame.display.set_caption(title)
        self.quit = False; self.size = size

    def read(self, sim_s=None):
        pg = self.pg
        for e in pg.event.get():
            if e.type == pg.QUIT or (e.type == pg.KEYDOWN and e.key == pg.K_ESCAPE):
                self.quit = True
        k = pg.key.get_pressed()
        return dict(up=bool(k[pg.K_UP]), down=bool(k[pg.K_DOWN]), left=bool(k[pg.K_LEFT]), right=bool(k[pg.K_RIGHT]),
                    space=bool(k[pg.K_SPACE]), esc=self.quit)

    def show(self, frame=None):
        """frame: (너비, 높이, BGRA bytes) 또는 None(검은 화면)."""
        pg = self.pg
        if frame is None:
            self.screen.fill((0, 0, 0))
        else:
            w, h, raw = frame
            try:
                img = pg.image.frombuffer(raw, (w, h), 'BGRA')          # pygame 2.1.3 이상
            except (ValueError, TypeError):
                import numpy as np                                      # 옛 pygame: BGRA → RGB 로 바꿔서
                rgb = np.frombuffer(raw, dtype=np.uint8).reshape(h, w, 4)[:, :, 2::-1].copy()
                img = pg.image.frombuffer(rgb.tobytes(), (w, h), 'RGB')
            if (w, h) != self.size:
                img = pg.transform.scale(img, self.size)
            self.screen.blit(img, (0, 0))
        pg.display.flip()

    def close(self):
        try:
            self.pg.quit()
        except Exception:
            pass


def make_input(kind):
    """kind: 'pygame' | 'terminal' | 'auto'(pygame 있으면 pygame, 없으면 terminal). (입력, 실제 종류, 안내) 반환."""
    if kind in ('pygame', 'auto'):
        try:
            import pygame  # noqa: F401
            return PygameInput(), 'pygame', 'pygame 창을 한 번 클릭한 뒤 방향키로 조작(ESC 끝)'
        except ImportError:
            if kind == 'pygame':
                raise RuntimeError('pygame 이 없습니다. 터미널 방향키로 하려면 --keys terminal')
    if not sys.stdin.isatty():
        raise RuntimeError('터미널 방향키는 터미널에서 직접 실행할 때만 됩니다')
    return TerminalInput(), 'terminal', '이 터미널 창에서 방향키로 조작(누르고 있기, q 또는 ESC 끝). pygame 이 없어 조금 끊길 수 있음'


# ---------------------------------------------------------------- 조작
class MotoDriver:
    """키 상태 → (throttle, brake, steer). 최고 속도 vmax_m_s 를 넘지 않게 가속을 줄이고, 넘으면 살짝 브레이크."""

    def __init__(self, vmax_m_s=80 / 3.6, throttle_max=.85, brake_key=.75, steer_low=.5, steer_high=.12,
                 steer_rate=1.6, steer_return=3.):
        self.vmax = vmax_m_s; self.throttle_max = throttle_max; self.brake_key = brake_key
        self.steer_low, self.steer_high = steer_low, steer_high
        self.steer_rate, self.steer_return = steer_rate, steer_return
        self.steer = 0.

    def steer_limit(self, v):
        """속도별 최대 조향(0~1): 20 km/h 이하 steer_low, 80 km/h 에서 steer_high, 사이는 1/v 로 줄어듦."""
        v_lo = 20 / 3.6
        if v <= v_lo:
            return self.steer_low
        return max(self.steer_high, self.steer_low * v_lo / v)

    def update(self, keys, v, dt):
        lim = self.steer_limit(v)
        want = (-lim if keys.get('left') else 0.) + (lim if keys.get('right') else 0.)
        rate = self.steer_rate if want != 0. else self.steer_return
        self.steer += max(-rate * dt, min(rate * dt, want - self.steer))
        self.steer = max(-lim, min(lim, self.steer))
        throttle = brake = 0.
        if keys.get('down'):
            brake = 1. if v < .3 else self.brake_key            # 멈춘 뒤에는 꽉 잡고 있음(뒤로 안 감)
        elif keys.get('up'):
            throttle = max(0., min(self.throttle_max, (self.vmax - v) / 2.5))   # 80 km/h 가까이 가면 가속을 줄임
        else:
            brake = .03                                          # 키를 떼면 엔진 브레이크처럼 서서히
        if v > self.vmax + .3:
            throttle = 0.; brake = max(brake, .25)
        return dict(throttle=throttle, brake=brake, steer=self.steer)


# ---------------------------------------------------------------- 판정
def a_frame(ax, ay, ayaw_deg, x, y):
    """우리 차 기준 좌표: (앞으로 +, 왼쪽 +). CARLA 는 y 가 남쪽이라 북쪽 진행(yaw -90°)의 왼쪽 = 서쪽(-x)."""
    yr = math.radians(ayaw_deg); dx, dy = x - ax, y - ay
    lon = dx * math.cos(yr) + dy * math.sin(yr)
    left = dx * math.sin(yr) - dy * math.cos(yr)
    return lon, left


class Judge:
    """결정적인 순간 판정(규칙은 docs/TRUCK_OCCLUSION_20261124.md '수동 조작' 참고).

    A(cutin): 오토바이 중심이 우리 차 중심과 앞뒤로 나란해지는 순간(우리 기준 앞뒤 거리가 − → +),
              그때 오토바이가 우리 왼쪽, 우리 왼쪽 면에서 side_m 안. 그 전에 우리 차와 부딪히면 부딪힌 순간.
              성립: 우리 차가 정지선을 넘은 뒤 ~ 서쪽 도로에 다 들어가기 전.
    C(truck_yield): 오토바이 앞끝이 북쪽 정지선을 남쪽으로 넘는 순간.
              성립: 우리 차가 정지선을 넘은 뒤 ~ 맞은편 차로를 빠져나가기 전, 트럭이 정지선에서 양보 중,
                    오토바이가 트럭보다 중앙선 쪽(동쪽).
    그 순간 속도 >= min_kmh → '유효', 아니면 '속도 미달'. 끝까지 순간이 없으면 '불성립'(기록 안 함).
    """

    def __init__(self, kind, min_kmh=50., side_m=3., north_line_y=None):
        self.kind = kind; self.min_kmh = min_kmh; self.side_m = side_m; self.north_line_y = north_line_y
        self.prev_lon = None; self.prev_front_y = None
        self.decision = None                     # dict(정한 뒤 바뀌지 않음)
        self.misses = []                         # 순간은 왔지만 성립 조건이 안 맞았던 기록(이유 설명용)

    def _decide(self, sim_s, v, how, **info):
        kmh = v * 3.6
        self.decision = dict(sim_s=sim_s, kmh=round(kmh, 1), how=how,
                             result='유효' if kmh >= self.min_kmh else '속도 미달', **info)
        return self.decision

    def update_cutin(self, sim_s, A, M, v_m, window_open, collided_with_A=False):
        """A, M: dict(x, y, yaw, ey). window_open: 우리 차가 정지선을 넘었고 아직 서쪽 도로에 다 안 들어감."""
        if self.decision is not None:
            return self.decision
        lon, left = a_frame(A['x'], A['y'], A['yaw'], M['x'], M['y'])
        crossed = self.prev_lon is not None and self.prev_lon < 0. <= lon
        self.prev_lon = lon
        if not (crossed or collided_with_A):
            return None
        side_ok = 0. < left <= A['ey'] + self.side_m
        how = '우리 차와 부딪힘' if collided_with_A and not crossed else '우리 차 왼쪽 옆'
        if window_open and (side_ok or collided_with_A):
            return self._decide(sim_s, v_m, how, left_m=round(left, 2), gap_m=round(left - A['ey'] - M['ey'], 2))
        self.misses.append(dict(sim_s=round(sim_s, 2), left_m=round(left, 2),
                                why='우리 차가 정지선 넘기 전이거나 서쪽 도로 진입 뒤' if not window_open else
                                ('오른쪽으로 지나감' if left <= 0 else '왼쪽으로 %.1f m 넘게 떨어져 지나감' % self.side_m)))
        return None

    def update_yield(self, sim_s, M, v_m, window_open, truck_yielding, truck_x):
        """M: dict(x, y, yaw, ex). 오토바이 앞끝 y 가 북쪽 정지선 y 를 넘는 순간(남쪽 진행이라 y 증가)."""
        if self.decision is not None:
            return self.decision
        yr = math.radians(M['yaw'])
        fy = M['y'] + M['ex'] * math.sin(yr)
        crossed = self.prev_front_y is not None and self.prev_front_y < self.north_line_y <= fy and math.sin(yr) > .3
        self.prev_front_y = fy
        if not crossed:
            return None
        east_ok = truck_x is not None and M['x'] > truck_x + .3
        if window_open and truck_yielding and east_ok:
            return self._decide(sim_s, v_m, '북쪽 정지선 통과', truck_side_m=round(M['x'] - truck_x, 2))
        why = []
        if not window_open:
            why.append('우리 차가 정지선을 넘기 전이거나 맞은편 차로를 빠져나간 뒤')
        if not truck_yielding:
            why.append('트럭이 정지선에서 양보 중이 아님')
        if not east_ok:
            why.append('트럭 중앙선 쪽(옆)으로 나오지 않음')
        self.misses.append(dict(sim_s=round(sim_s, 2), why=', '.join(why)))
        return None

    def outcome(self):
        if self.decision is not None:
            return self.decision['result']
        return '불성립'


# ---------------------------------------------------------------- 스페이스 출발 방식: 한 번 세우고 고정하는 출발 계획
def dist_profile(t, v0, v, a, t_wait=0.):
    """t 초 동안 간 거리: t_wait 동안 v0 유지 → a 로 v 까지 가속 → v 유지."""
    if t <= 0.:
        return 0.
    if t <= t_wait:
        return v0 * t
    d, tr = v0 * t_wait, t - t_wait
    if v <= v0 or a <= 0.:
        return d + v0 * tr
    t1 = (v - v0) / a
    if t1 >= tr:
        return d + v0 * tr + .5 * a * tr * tr
    return d + v0 * t1 + .5 * a * t1 * t1 + v * (tr - t1)


def speed_profile(t, v0, v, a, t_wait=0.):
    if t <= t_wait or v <= v0 or a <= 0.:
        return v0
    return min(v, v0 + a * (t - t_wait))


def arrival_time(D, v0, v, a, t_wait=0., t_max=60.):
    """거리 D 에 닿는 시각(못 닿으면 None)."""
    if D <= 0.:
        return 0.
    if dist_profile(t_max, v0, v, a, t_wait) < D:
        return None
    lo, hi = 0., t_max
    for _ in range(60):
        mid = (lo + hi) / 2
        if dist_profile(mid, v0, v, a, t_wait) < D:
            lo = mid
        else:
            hi = mid
    return hi


def plan_launch(D, T, v0, v, a_min=2., a_max=7., a_nom=None):
    """지금 속도 v0, 목표 속도 v 로, T 초 뒤에 거리 D 를 지나도록 하는 출발 계획(한 번 세우면 바꾸지 않음).

    맞춤      : 바로 출발, 가속 a(a_min~a_max) 를 골라 T 초에 정확히 도착(가능하면 그때 v 에 도달)
    늦음      : a_max 로 바로 출발해도 늦게 도착(키를 늦게 누름/너무 멀리 있음)
    일찍(대기): 바로 가면 일찍 도착 → t_wait 초 기다렸다가 출발(기본 최대 가속으로, 도착 속도를 최대로)
    너무 가까움: 지금 속도로만 가도 일찍 도착
    반환 dict(case, a, t_wait, t_arrive, v_arrive, late_s(+ = 늦게 도착))"""
    T = max(0., T)
    if v > v0 and T > 1e-3:
        a_lo = min(a_max, max(a_min, (v - v0) / T))          # T 안에 v 까지 닿는 가장 약한 가속
    else:
        a_lo = a_min
    d_lo, d_hi = dist_profile(T, v0, v, a_lo), dist_profile(T, v0, v, a_max)
    if D >= d_hi - 1e-9:
        case, a, tw = '늦음', a_max, 0.
    elif D >= d_lo:
        lo, hi = a_lo, a_max
        for _ in range(60):
            mid = (lo + hi) / 2
            if dist_profile(T, v0, v, mid) < D:
                lo = mid
            else:
                hi = mid
        case, a, tw = '맞춤', hi, 0.
    else:
        a = max(a_lo, min(a_max, a_max if a_nom is None else a_nom))   # 기본: 기다렸다 최대 가속(도착 속도 최대)
        lo, hi = 0., T                                        # 기다리는 시간이 길수록 T 까지 간 거리가 줄어듦
        if dist_profile(T, v0, v, a, T) > D:
            case, tw = '너무 가까움', T                         # 지금 속도로만 가도 일찍 도착
        else:
            for _ in range(60):
                mid = (lo + hi) / 2
                if dist_profile(T, v0, v, a, mid) > D:
                    lo = mid
                else:
                    hi = mid
            case, tw = '일찍(기다렸다 출발)', hi
    ta = arrival_time(D, v0, v, a, tw)
    return dict(case=case, a=a, t_wait=tw, t_arrive=ta, v_arrive=speed_profile(ta, v0, v, a, tw) if ta is not None else None,
                late_s=(ta - T) if ta is not None else None)


class RealTimePacer:
    """시뮬레이션 k 칸째가 실제 시간 k*dt 보다 앞서면 그만큼 기다림. 뒤처지면 기다리지 않음(늦은 정도 기록)."""

    def __init__(self, dt, enabled=True):
        self.dt = dt; self.enabled = enabled; self.t0 = None; self.k = 0; self.late_max = 0.

    def wait(self):
        if not self.enabled:
            return
        now = time.monotonic()
        if self.t0 is None:
            self.t0 = now
        self.k += 1
        target = self.t0 + self.k * self.dt
        if target > now:
            time.sleep(target - now)
        else:
            self.late_max = max(self.late_max, now - target)

    def ratio(self):
        """실제 시간 대비 시뮬레이션 진행 비율(1.0 = 실시간, 0.5 = 절반 속도로 느림)."""
        if self.t0 is None or self.k == 0:
            return None
        return round(self.k * self.dt / max(1e-6, time.monotonic() - self.t0), 2)
