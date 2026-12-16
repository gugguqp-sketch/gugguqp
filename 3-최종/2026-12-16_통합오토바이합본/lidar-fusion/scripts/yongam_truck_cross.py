# -*- coding: utf-8 -*-
"""교차로 수동 횡단 시연의 '맞은편 트럭 뒤에서 갑자기 나타나는 오토바이' 장면 계산.

CARLA 없이 계산만 한다(시험 가능). 실제 차량 생성·이동은 yongam_busy_intersection.py 가 한다.

좌표: CARLA 세계 좌표. 북쪽이 -y, 남쪽이 +y. 북쪽 도로의 남쪽 방향 차로 중심 x = -1.65.
  - 트럭: 북쪽 정지선에 남쪽을 보고 서서(우리 좌회전에 양보) 끝까지 서 있음.
  - 오토바이: 트럭 뒤 같은 차로, 앞끝이 정지선에서 run_up_m 북쪽에 서 있음(트럭에 가려지고 LiDAR 거리 밖).
  - Space(보행자 창): 출발 '예약'. 횡단은 하지 않아도 됨. 우리 차가 이미 중앙선을 넘었어도 받아서 바로 출발(최대 가속).
  - 예약 뒤 기다리는 경우: 우리 차 목표 속도가 0(보행자 앞 정지·재출발 대기 등)이면 계산하지 않고,
    트럭 뒤 대기 지점(wait_c, 가려진 곳)까지 천천히 다가가 섬. 보행자 위치 자체는 보지 않음(우리 차가 서는지만 봄).
  - 출발: 우리 차 앞끝이 중앙선을 넘기 |line_offset_s| 초 전에 오토바이 앞끝이 북쪽 정지선을 지나도록,
    필요한 때가 되면 출발(트럭 시험 스페이스 모드 C 와 같은 계획식 plan_launch). 이미 늦었으면 바로 최대 가속으로 출발.
  - 출발 뒤 가림 경계(hold_c, 옆으로 빠지기 직전) 전까지는 칸마다 다시 계획: 우리 차가 예측보다 느리거나 서면
    오토바이도 늦추거나 경계 앞에서 멈춰 기다림. 우리 차가 예측보다 빠르거나 이미 중앙선을 넘었으면 최대 가속으로 감.
    → 보이기 시작한 뒤에는 우리 차를 보지 않고 그대로 감. 시뮬레이터 정답 위치는 출발 시각 맞춤에만 쓰고
      자율차 LiDAR 판단에는 관여하지 않음.
  - 길: 트럭 뒤에서 트럭 왼쪽(중앙선 쪽)으로 빠져나와 트럭 옆을 beside_gap_m 간격으로 지나고,
    정지선 뒤 교차로 안에서 제 차로로 돌아오며 곧게 남쪽으로 → 우리 좌회전 경로를 가로지름.
  - 보행자 배려: 출발 뒤 보행자가 오토바이 앞 차로에 있으면 그 앞에서 멈췄다가 다시 감(우리 차에는 양보하지 않음).
"""
import math
import random

from yongam_manual_moto import arrival_time, plan_launch

LANE_X = -1.65
# 트럭 시험(truck-occlusion-v1 의 C 상황)과 같은 범위
PARAM_RANGES = (
    ('kmh', (50., 80.)),               # 목표 속도
    ('beside_gap_m', (.3, .8)),        # 트럭 옆을 지날 때 차체 사이 간격
    ('pullout_back_m', (4., 12.)),     # 트럭 꼬리 몇 m 뒤에서 옆으로 다 빠져나와 있나
    ('pullout_len_m', (6., 12.)),      # 옆으로 빠지는 데 쓰는 길이
    ('return_len_m', (12., 20.)),      # 정지선을 지난 뒤 제 차로로 돌아오는 길이
    ('line_offset_s', (-1., 0.)),      # 우리 차 앞끝이 중앙선 넘는 순간 대비 오토바이가 정지선을 지나는 시각
)


def sample_params(seed):
    rng = random.Random(seed)
    return {name: round(rng.uniform(lo, hi), 3) for name, (lo, hi) in PARAM_RANGES}


def smoothstep(u):
    u = min(1., max(0., u))
    return u * u * (3. - 2. * u)


def smoothstep_slope(u):
    return 6. * u * (1. - u) if 0. < u < 1. else 0.


def time_to_cover(dist, v0, a, vmax):
    """지금 속도 v0 에서 a 로 vmax 까지 가속하며 dist 를 가는 시간(우리 차 예측용)."""
    if dist <= 0.:
        return 0.
    v0 = max(0., v0)
    if v0 >= vmax or a <= 0.:
        return dist / max(v0, vmax, .1)
    t1 = (vmax - v0) / a
    d1 = (v0 + vmax) / 2. * t1
    if dist <= d1:
        return (-v0 + math.sqrt(v0 * v0 + 2. * a * dist)) / a
    return t1 + (dist - d1) / vmax


def ego_time_to_center(remaining, v, a, vmax, cap_speed=None, cap_left=None):
    """우리 차가 경로를 remaining m 더 가 앞끝이 중앙선에 닿기까지 예상 시간.
    cap_speed: 지금 걸려 있는 속도 상한(횡단보도 보행자 옆 저속 접근 등), cap_left: 그 상한이 풀리는 곳까지 남은 거리.
    상한 구간은 그 속도로(가속은 a), 그 뒤는 a 로 vmax 까지 가속한다고 본다."""
    if remaining <= 0.:
        return 0.
    if cap_speed is None or cap_left is None or cap_left <= 0. or cap_speed >= vmax:
        return time_to_cover(remaining, v, a, vmax)
    d1 = min(cap_left, remaining)
    t1 = time_to_cover(d1, v, a, cap_speed)
    if remaining <= d1:
        return t1
    v1 = v if v >= cap_speed else min(cap_speed, math.sqrt(v * v + 2. * a * d1))
    return t1 + time_to_cover(remaining - d1, v1, a, vmax)


def route_arc(route):
    arc = [0.]
    for a, b in zip(route, route[1:]):
        arc.append(arc[-1] + math.hypot(b['x'] - a['x'], b['y'] - a['y']))
    return arc


def center_line_s(route, arc, body_fn):
    """우리 차 차체(body_fn(경로점) → 꼭짓점들)의 가장 서쪽이 중앙선(x = 0)에 처음 닿는 경로 위치.
    경로점 간격(0.5 m)보다 정확하도록 넘기 직전 점과 넘은 점 사이를 직선 보간."""
    prev = None
    for p, s in zip(route, arc):
        m = min(x for x, _ in body_fn(p))
        if m <= 0.:
            if prev is None or prev[1] <= m:
                return s
            s0, m0 = prev
            return s0 + (s - s0) * m0 / (m0 - m)
        prev = (s, m)
    return None


def nearest_index(route, x, y, hint=0, window=80):
    lo, hi = max(0, hint - window), min(len(route), hint + window)
    return min(range(lo, hi), key=lambda i: (route[i]['x'] - x) ** 2 + (route[i]['y'] - y) ** 2)


def route_position(route, arc, x, y, hint=0):
    """(x, y)를 경로 선분에 수직 투영한 경로 위치(점 간격 0.5 m 로 계단지지 않게)."""
    k = nearest_index(route, x, y, hint)
    best_d2, best_s = math.inf, arc[k]
    for i in (k - 1, k):
        if 0 <= i < len(route) - 1:
            ax, ay = route[i]['x'], route[i]['y']
            dx, dy = route[i + 1]['x'] - ax, route[i + 1]['y'] - ay
            l2 = dx * dx + dy * dy
            u = 0. if l2 <= 0. else max(0., min(1., ((x - ax) * dx + (y - ay) * dy) / l2))
            d2 = (x - ax - u * dx) ** 2 + (y - ay - u * dy) ** 2
            if d2 < best_d2:
                best_d2, best_s = d2, arc[i] + u * (arc[i + 1] - arc[i])
    return best_s


class TruckBikeScene:
    def __init__(self, seed, stop_line_y, truck_len, truck_half_w, moto_len, moto_half_w,
                 run_up_m=45., lane_x=LANE_X, end_center_y=45., a_pred=1.2, a_min=2., a_max=7., a_nom=4.,
                 walker_brake=6., a_dec=4., hold_margin_m=1.5, keep_going_s=.25,
                 a_roll=2., v_roll=6., wait_back_m=6., manual=False, close_start=False):
        # manual: Space를 누른 순간 바로 최대 가속(a_max)으로 출발. 우리 차 시각에 맞추지 않고 다시 계획하지 않음
        self.manual = manual
        self.seed = seed
        self.p = p = sample_params(seed)
        self.vt = p['kmh'] / 3.6
        self.lane_x = lane_x
        self.stop_y = stop_line_y
        self.truck_front_y = stop_line_y - .25
        self.truck_tail_y = self.truck_front_y - truck_len
        self.truck_center_y = self.truck_front_y - truck_len / 2.
        self.offset = truck_half_w + p['beside_gap_m'] + moto_half_w
        self.moto_len, self.moto_half_w = moto_len, moto_half_w
        self.run_up_m = run_up_m
        self.start_c = stop_line_y - run_up_m - moto_len / 2.          # 서 있는 오토바이 중심 y
        out1 = self.truck_tail_y - p['pullout_back_m']
        self.out = (out1 - p['pullout_len_m'], out1)
        self.close_start = manual and close_start
        if self.close_start:
            # 가려진 차로에서 옆으로 빠지는 경로 직전까지 출발 위치를 당겨 둔다.
            self.start_c = self.out[0] - 1.2
            self.run_up_m = stop_line_y - self.start_c - moto_len / 2.
        in0 = stop_line_y + 2.5 - moto_len / 2.
        self.ret = (in0, in0 + p['return_len_m'])
        self.end_c = end_center_y
        self.path_len = end_center_y - self.start_c
        self.a_pred, self.a_min, self.a_max, self.a_nom = a_pred, a_min, a_max, a_nom
        self.walker_brake = walker_brake
        self.a_dec = a_dec                                            # 가려진 동안 늦출 때 최대 감속
        self.keep_going_s = keep_going_s                              # 가속 중엔 이만큼 이른 것은 무시(예측 흔들림)
        # 가림 경계(중심 y): 옆으로 빠지기 hold_margin_m 전. 출발 뒤에도 여기 전까지는 다시 계획·중단 가능
        self.hold_c = self.out[0] - .6 if self.close_start else max(self.out[0] - hold_margin_m, self.start_c + 2.)
        self.reveal_c = self.out[0] + .5*p['pullout_len_m'] if self.close_start else self.hold_c
        # 예약 뒤 기다릴 때 다가가 서는 곳: 가림 경계 wait_back_m 뒤(여기서 출발해도 가려진 채 다시 계획할 거리가 남음)
        self.wait_c = max(self.hold_c - wait_back_m, self.start_c)
        self.a_roll, self.v_roll = a_roll, v_roll                     # 예약 뒤 기다리는 동안 대기 지점까지 다가가는 가속·속도
        self.armed_s = None
        self.release_s = None
        self.halt_s = None                                            # 출발 뒤 두 번째 Space: 오토바이 정지(시연 조작용)
        self.halt_decel = 7.
        self.halt_log = []                                            # 멈춤·재출발 시각 기록
        self.plan = None
        self.requests = []
        self.s, self.v = 0., 0.                                       # 출발 뒤 실제 진행(보행자 배려 포함)
        self.a_run = None                                             # 마지막으로 정한 출발(가속) 가속도
        self.walker_holds = 0                                         # 오토바이 차로 앞 보행자 때문에 늦춘 칸 수
        self.ego_waits = 0                                            # 예약 뒤 우리 차가 서 있으려 해서 기다린 칸 수
        self.preroll_s = None                                         # 기다리며 대기 지점으로 다가가기 시작한 시각
        self.hidden_waits = 0                                         # 출발 뒤 가려진 채 늦추거나 멈춘 칸 수
        self.replans = 0
        self.reveal = None                                            # 대기 지점을 지나 보이기 시작한 순간 기록
        self._waiting = None
        self._last_case = None
        if not (self.start_c < self.hold_c < self.out[0] < self.out[1] < self.truck_tail_y < self.ret[0] < self.ret[1]
                < end_center_y):
            raise ValueError('오토바이 경로 구간 순서가 맞지 않습니다')

    # ---- 경로 ----
    def lateral(self, yc):
        (o0, o1), (i0, i1) = self.out, self.ret
        if yc <= o0 or yc >= i1:
            return 0.
        if yc < o1:
            return self.offset * smoothstep((yc - o0) / (o1 - o0))
        if yc <= i0:
            return self.offset
        return self.offset * (1. - smoothstep((yc - i0) / (i1 - i0)))

    def lateral_slope(self, yc):
        (o0, o1), (i0, i1) = self.out, self.ret
        if o0 < yc < o1:
            return self.offset * smoothstep_slope((yc - o0) / (o1 - o0)) / (o1 - o0)
        if i0 < yc < i1:
            return -self.offset * smoothstep_slope((yc - i0) / (i1 - i0)) / (i1 - i0)
        return 0.

    def center_at(self, s):
        """출발 지점에서 s m 진행했을 때 중심 (x, y, yaw도). 남쪽(+y) 진행이 yaw 90."""
        yc = self.start_c + min(max(s, 0.), self.path_len)
        x = self.lane_x + self.lateral(yc)
        return x, yc, math.degrees(math.atan2(1., self.lateral_slope(yc)))

    def front_y(self, s=None):
        return self.start_c + min(max(self.s if s is None else s, 0.), self.path_len) + self.moto_len / 2.

    # ---- Space 요청과 출발 ----
    def request(self, now, ego_crossed=False):
        """Space 요청. 이미 출발했거나 예약된 경우만 보류. ego_crossed(우리 차가 이미 중앙선을 넘음)는 기록만 함."""
        if self.release_s is not None:
            reason = '오토바이가 이미 출발했습니다'
        elif self.armed_s is not None:
            reason = '이미 출발 대기 중입니다'
        else:
            reason = None
            self.armed_s = now
        self.requests.append(dict(enter_s=round(now, 3), accepted=reason is None, block_reason=reason,
                                  after_center_line=bool(ego_crossed)))
        return reason

    def halt(self, now):
        """출발한 뒤 누른 Space: 달리는 중이면 세우고, 서 있으면 다시 출발(누를 때마다 번갈아). 출발 전이면 아무것도 하지 않음."""
        if self.release_s is None:
            return False
        if self.halt_s is None:
            self.halt_s = round(now, 3)
            self.halt_log.append(dict(stop_s=round(now, 3)))
        else:
            self.halt_s = None
            self.halt_log.append(dict(go_s=round(now, 3)))
        return True

    def need_time(self, t_ego_center):
        return max(0., t_ego_center + self.p['line_offset_s'])

    def _plan(self, T_need):
        """지금 위치·속도에서 T_need 초 뒤에 앞끝이 정지선에 닿는 계획."""
        return plan_launch(self.stop_y - self.front_y(), T_need, self.v, self.vt, self.a_min, self.a_max)

    def _hold_brake(self, only_if_needed=False, target_c=None):
        """target_c(기본: 가림 경계 hold_c) 앞에서 멈추는 데 필요한 감속(음수). only_if_needed 면 급할 때만."""
        if self.v <= 0.:
            return 0.
        d = (self.hold_c if target_c is None else target_c) - (self.start_c + self.s)
        need = self.v * self.v / (2. * max(d, .05)) if d > .05 else self.a_dec * 10.
        if only_if_needed and need < .5 * self.a_dec:
            return 0.
        return -need

    def _set_waiting(self, kind):
        """대기 상태가 바뀐 칸에만 사건을 돌려줌(메시지 반복 방지)."""
        changed = kind != self._waiting
        self._waiting = kind
        return kind if changed and kind else None

    def _preroll_accel(self):
        """예약 뒤 기다리는 동안: 트럭 뒤 대기 지점(wait_c)까지 천천히 다가가 그 앞에서 섬(출발 거리를 줄여 둠)."""
        d = self.wait_c - (self.start_c + self.s)
        if d <= .05:
            return -self.a_dec * 10. if self.v > 0. else 0.
        need = self.v * self.v / (2. * d)
        if need >= self.a_roll:
            return -need
        return self.a_roll if self.v < self.v_roll else 0.

    def _move(self, dt, a, v_cap=None, limit_c=None):
        v0 = self.v
        v1 = min(self.vt, max(0., v0 + a * dt))
        if v_cap is not None:
            v1 = min(v1, v_cap)
        self.s = min(self.path_len, self.s + .5 * (v0 + v1) * dt)
        self.v = v1
        if limit_c is not None and self.start_c + self.s > limit_c - .01:
            self.s = limit_c - .01 - self.start_c              # 기다리는 동안은 그 지점을 넘지 않음(수 cm 보정)
            self.v = 0.

    def update(self, now, dt, t_ego_center, walker_ahead_m=None, ego_holding=False):
        """매 칸 호출. t_ego_center: 우리 차 앞끝이 중앙선을 넘을 때까지 남은 예상 시간(이미 넘었으면 None).
        ego_holding: 우리 차 목표 속도가 0(정지·재출발 대기).
        walker_ahead_m: 출발 뒤 오토바이 앞끝에서 같은 차로 앞 보행자까지 거리(없으면 None).
        반환: 이번 칸에 일어난 일('launch', 'wait_ego', 'hidden_wait', 'walker_hold' 또는 None)."""
        event = None
        if self.release_s is None:
            # ---- 예약 전·예약 뒤 출발 전 ----
            if self.armed_s is None:
                return None
            if self.manual:
                # 사람이 정한 순간 바로 출발: 최대 가속으로 목표 속도까지(정지선 도착 예상은 기록만)
                t_arrive = arrival_time(self.stop_y - self.front_y(), self.v, self.vt, self.a_max)
                self.plan = dict(case='수동', a=self.a_max, t_wait=0., late_s=None, after_center_line=t_ego_center is None,
                                 t_ego_center_pred=None if t_ego_center is None else round(t_ego_center, 3),
                                 target_line_s=None, planned_line_s=None if t_arrive is None else round(now + t_arrive, 3),
                                 start_center_y=round(self.start_c + self.s, 2), start_speed_kmh=round(self.v * 3.6, 1))
                self.release_s = now
                self.a_run = self.a_max
                self.requests[-1].update(launch_s=round(now, 3), case='수동')
                return 'launch'
            crossed = t_ego_center is None                     # 우리 차가 이미 중앙선을 넘음 → 맞출 시각 없음, 바로 출발
            if ego_holding and not crossed:
                # 우리 차가 서 있으려 함(보행자 앞 정지 등) → 예측이 맞지 않으니 계산하지 않고 대기 지점으로 다가감
                self.ego_waits += 1
                event = self._set_waiting('wait_ego')
                a = self._preroll_accel()
                if self.preroll_s is None and a > 0.:
                    self.preroll_s = now
                self._move(dt, a, limit_c=self.wait_c)
                return event
            self._set_waiting(None)
            T_need = 0. if crossed else self.need_time(t_ego_center)
            plan = self._plan(T_need)
            # 지금 출발해야 맞으면(맞춤·늦음, 또는 남은 대기가 한 칸 이하) 출발. 아니면 다음 칸에 다시 계산.
            # 늦음은 몇 초 늦든 바로 최대 가속으로 출발(우리 차가 이미 중앙선을 넘었어도)
            if plan['case'] in ('맞춤', '늦음') or plan['t_wait'] <= dt + 1e-9:
                arrive = None if plan['t_arrive'] is None else round(now + plan['t_arrive'], 3)
                self.plan = dict(plan, T_need=round(T_need, 3), after_center_line=crossed,
                                 t_ego_center_pred=None if crossed else round(t_ego_center, 3),
                                 target_line_s=round(now + T_need, 3), planned_line_s=arrive,
                                 start_center_y=round(self.start_c + self.s, 2), start_speed_kmh=round(self.v * 3.6, 1))
                self.release_s = now
                self.a_run = plan['a']
                self.requests[-1].update(launch_s=round(now, 3), case=plan['case'])
                return 'launch'
            if self.v > 0.:                                    # 다가가던 중 이르면 대기 지점 앞에서 섬
                self._move(dt, min(0., self._hold_brake(target_c=self.wait_c)), limit_c=self.wait_c)
            return None
        # ---- 출발 뒤 ----
        if now <= self.release_s or self.s >= self.path_len:
            return event
        a = self.a_run
        stay_hidden = False                                    # 이번 칸은 가림 경계를 넘지 않음(기다리는 중)
        hidden = self.start_c + self.s < self.hold_c and not self.manual
        if hidden:
            # 아직 트럭 뒤: 우리 차의 최신 예측으로 다시 계획(보이기 전이라 속도를 바꿔도 티 나지 않음)
            self.replans += 1
            waiting = None
            if t_ego_center is None:
                a = self.a_run = self.a_max                    # 우리 차가 이미 중앙선을 넘음 → 기다리지 않고 최대 가속
                self._last_case = '중앙선 넘음'
            elif ego_holding:
                a, waiting = self._hold_brake(), 'ego'
            else:
                plan = self._plan(self.need_time(t_ego_center))
                self._last_case = plan['case']
                if plan['case'] in ('맞춤', '늦음') or plan['t_wait'] <= dt + 1e-9:
                    a = self.a_run = plan['a']
                elif plan['case'] == '일찍(기다렸다 출발)' and self._waiting is None and plan['t_wait'] < self.keep_going_s:
                    a = self.a_run                             # 가속 중 아주 조금 이름 → 그대로(흔들림에 반응하지 않음)
                elif plan['case'] == '일찍(기다렸다 출발)':
                    a, waiting = min(0., self._hold_brake(only_if_needed=True)), 'early'
                else:                                          # 너무 가까움: 지금 속도로도 일찍 → 늦춤
                    a, waiting = min(-.5 * self.a_dec, self._hold_brake()), 'early'
            if waiting:
                self.hidden_waits += 1
                stay_hidden = True
                event = event or self._set_waiting('hidden_wait')
            else:
                self._set_waiting(None)
        v_cap = None
        if walker_ahead_m is not None:
            v_stop = math.sqrt(max(0., 2. * self.walker_brake * (walker_ahead_m - 2.)))   # 보행자 2 m 앞에서 서기
            if v_stop < self.v + a * dt:
                v_cap = max(0., max(v_stop, self.v - self.walker_brake * dt)) if walker_ahead_m > 2. else 0.
                self.walker_holds += 1
                event = event or 'walker_hold'
        if self.halt_s is not None:
            a, v_cap = -self.halt_decel, (0. if self.v < .3 else v_cap)   # 두 번째 Space: 그 자리에서 강하게 감속해 멈춤
        self._move(dt, a, v_cap, limit_c=self.hold_c if stay_hidden else None)
        if self.reveal is None and self.start_c + self.s >= self.reveal_c:
            # 보이기 시작한 순간의 목표(오토바이 정지선 통과 목표 시각, 우리 차 중앙선 도달 예상 시각)
            self.reveal = dict(sim_s=round(now, 3), speed_kmh=round(self.v * 3.6, 1), last_case=self._last_case,
                               t_ego_center_pred=None if t_ego_center is None else round(t_ego_center, 3),
                               ego_center_pred_s=None if t_ego_center is None or self.manual else round(now + t_ego_center, 3),
                               target_line_s=None if t_ego_center is None or self.manual else
                               round(now + self.need_time(t_ego_center), 3))
        return event

    def summary(self):
        return dict(seed=self.seed, manual=self.manual, close_start=self.close_start, params=self.p,
                    target_kmh=self.p['kmh'], stop_line_y=round(self.stop_y, 3),
                    truck_front_y=round(self.truck_front_y, 3), truck_tail_y=round(self.truck_tail_y, 3),
                    moto_start_front_y=round(self.front_y(0.), 3), pass_offset_m=round(self.offset, 3),
                    pullout_y=[round(v, 2) for v in self.out], return_y=[round(v, 2) for v in self.ret],
                    hold_center_y=round(self.hold_c, 2), wait_center_y=round(self.wait_c, 2),
                    armed_s=self.armed_s, release_s=self.release_s,
                    plan=self.plan, requests=self.requests, replans=self.replans, reveal=self.reveal,
                    preroll_s=self.preroll_s, ego_wait_frames=self.ego_waits, hidden_wait_frames=self.hidden_waits,
                    walker_hold_frames=self.walker_holds)


def polygon_center(poly):
    return sum(x for x, _ in poly) / len(poly), sum(y for _, y in poly) / len(poly)


def step_inputs(scene, prev, route, route_s, s_center, hint, free_speed):
    """직전 칸 상태(prev: ego=dict(x, y, speed), ego_poly, walker_poly, 선택: cap_speed·cap_until_s·ego_target)로
    이번 칸 판단 재료. cap_speed 는 우리 차에 지금 걸린 속도 상한(횡단보도 저속 접근), cap_until_s 는 그 상한이 풀리는
    경로 위치, ego_target 은 우리 차 목표 속도(0 이면 서 있으려 함). walker_poly 가 None 이면 오토바이 차로에
    보행자가 없는 장면(서쪽 도로 보행자 장면 등).
    반환 (우리 차가 이미 중앙선 넘음?, 우리 차 중앙선까지 예상 시간, 오토바이 앞 보행자 거리, 우리 차가 서 있으려 함?)."""
    walker_poly = prev.get('walker_poly')
    ego_crossed = min(x for x, _ in prev['ego_poly']) <= 0.
    t_ego = None
    if not ego_crossed and s_center is not None:
        s_now = route_position(route, route_s, prev['ego']['x'], prev['ego']['y'], hint)
        cap_until = prev.get('cap_until_s')
        t_ego = ego_time_to_center(max(0., s_center - s_now), prev['ego']['speed'], scene.a_pred, free_speed,
                                   prev.get('cap_speed'), None if cap_until is None else cap_until - s_now)
    walker_ahead = None
    if scene.release_s is not None and walker_poly is not None:
        wx, wy = polygon_center(walker_poly)
        front = scene.front_y()
        if wy > front and abs(wx - (scene.lane_x + scene.lateral(wy))) < 1.4:
            walker_ahead = wy - .35 - front
    ego_holding = prev.get('ego_target') is not None and prev['ego_target'] <= 0.
    return ego_crossed, t_ego, walker_ahead, ego_holding


def truck_step(scene, now, dt, space_pressed, prev, route, route_s, s_center, hint, free_speed):
    """시연 한 칸 처리(Space 요청 → 출발 예약, 대기·출발). 반환 dict(request, reason, event, messages)."""
    ego_crossed, t_ego, walker_ahead, ego_holding = step_inputs(scene, prev, route, route_s, s_center, hint, free_speed)
    out = dict(request=bool(space_pressed), reason=None, event=None, messages=[])
    if space_pressed:
        out['reason'] = scene.request(now - dt, ego_crossed)
        out['messages'].append(f"출발 보류 · {out['reason']}" if out['reason'] else
                               'Space · 트럭 뒤 오토바이 바로 출발' if scene.manual else
                               '출발 · 우리 차가 이미 중앙선을 넘어 바로 출발' if ego_crossed else
                               '출발 예약 · 우리 차가 다시 움직이면 맞춰 출발' if ego_holding else
                               '출발 예약 · 우리 차가 중앙선에 들어가는 때에 맞춰 출발')
    out['event'] = scene.update(now, dt, t_ego, walker_ahead, ego_holding)
    if out['event'] == 'launch':
        plan = scene.plan
        late = (' · 중앙선 넘은 뒤 출발' if plan['after_center_line'] else
                f" · {plan['late_s']:.1f}초 늦음" if plan['case'] == '늦음' and plan['late_s'] else '')
        arrive = '' if plan['planned_line_s'] is None else f" · 정지선 예정 {plan['planned_line_s']:.2f}초"
        if scene.manual and plan['planned_line_s'] is not None and plan['t_ego_center_pred'] is not None:
            # 사람이 정한 출발 시각이 어땠는지 바로 알려 줌(우리 차 중앙선 도착 예상과 비교, 예상은 지금 속도·가속 기준)
            ego_c = now + plan['t_ego_center_pred']
            d = plan['planned_line_s'] - ego_c
            arrive += f" · 우리 차 중앙선 예상 {ego_c:.2f}초(오토바이가 {abs(d):.1f}초 {'늦게' if d > 0 else '먼저'})"
        out['messages'].append(f"트럭 뒤 오토바이 출발 · {plan['case']} · 목표 {scene.p['kmh']:.0f} km/h{arrive}{late}")
    elif out['event'] == 'wait_ego':
        out['messages'].append('오토바이 대기 · 우리 차가 다시 움직이면 출발 시각 계산')
    elif out['event'] == 'hidden_wait':
        out['messages'].append('오토바이가 트럭 뒤에서 속도 조절 · 우리 차가 예측보다 늦거나 멈춤')
    return out


# ---- 맞은편 트럭 우회전(서쪽 도로 바깥 차로로) ----
# 앞차축 경로: 북쪽 차로(x=-1.65)를 남쪽으로 → turn_y 에서 회전 시작 → 서쪽 도로 바깥 차로(y=-4.95) turn_end_x 에서 직선.
# 큰 트럭(길이 7.94 m·폭 2.89 m)이 반지름 4 m 모서리 보도를 밟지 않으려면 교차로 안쪽으로 크게 돌아야 한다
# (회전 중 서쪽 도로 안쪽 차로를 일부 지남). 실제 대형차 우회전과 같은 모양. 값은 보도 침범 0, 곡률 0.23 이하로 고름.
TURN_PATH = dict(turn_y=-10., turn_end_x=-18., k_south=12., k_west=4., lane_y=-4.95, end_x=-45.)
NW_CORNER = (-7.3, -10.6)          # 북서 모서리 보도 원호 중심(연결로 107, 반지름 4.0)


def sidewalk_depth(x, y):
    """북서 모서리 보도 침범 깊이(m, 0 = 차도). 지도: 북쪽 도로 서쪽 끝 x=-3.3, 서쪽 도로 북쪽 끝 y=-6.6,
    교차로 안 모서리는 (-7.3, -10.6) 중심 반지름 4.0 원호(연결로 107 의 보도 차선 경계)."""
    d = 0.
    if y < -10.6 and x < -3.3:
        d = max(d, min(-3.3 - x, -10.6 - y) if x > -7.3 else -3.3 - x)
    if x < -7.3 and y < -6.6:
        d = max(d, -6.6 - y if x < -10.3 else min(-6.6 - y, -7.3 - x))
    r = math.hypot(x - NW_CORNER[0], y - NW_CORNER[1])
    if r < 4. and x > NW_CORNER[0] and y > NW_CORNER[1]:
        d = max(d, 4. - r)
    return d


def _bezier(p0, p1, p2, p3, n=240):
    pts = []
    for i in range(n + 1):
        t = i / n
        u = 1. - t
        pts.append((u ** 3 * p0[0] + 3 * u * u * t * p1[0] + 3 * u * t * t * p2[0] + t ** 3 * p3[0],
                    u ** 3 * p0[1] + 3 * u * u * t * p1[1] + 3 * u * t * t * p2[1] + t ** 3 * p3[1]))
    return pts


def turn_front_path(front_axle_y0, lane_x=LANE_X, turn_y=-10., turn_end_x=-18., k_south=12., k_west=4.,
                    lane_y=-4.95, end_x=-45., ds=.05):
    """트럭 앞차축이 따라갈 점들(ds 간격)과 누적 거리. (x, y) 목록, 거리 목록."""
    raw = []
    y = front_axle_y0
    while y < turn_y:
        raw.append((lane_x, y))
        y += ds
    raw += _bezier((lane_x, turn_y), (lane_x, turn_y + k_south), (turn_end_x + k_west, lane_y), (turn_end_x, lane_y))
    x = turn_end_x
    while x > end_x:
        x -= ds
        raw.append((x, lane_y))
    pts, arc = [raw[0]], [0.]
    for p in raw[1:]:
        d = math.hypot(p[0] - pts[-1][0], p[1] - pts[-1][1])
        if d >= ds * .5:
            pts.append(p)
            arc.append(arc[-1] + d)
    return pts, arc


def _seg_point(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    u = 0. if l2 == 0. else max(0., min(1., ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2))
    return math.hypot(p[0] - a[0] - u * dx, p[1] - a[1] - u * dy)


def _inside_convex(p, poly):
    sign = 0
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        c = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if abs(c) < 1e-12:
            continue
        if sign == 0:
            sign = 1 if c > 0 else -1
        elif (c > 0) != (sign > 0):
            return False
    return True


def _segments_cross(p1, p2, q1, q2):
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    d1, d2, d3, d4 = orient(q1, q2, p1), orient(q1, q2, p2), orient(p1, p2, q1), orient(p1, p2, q2)
    return (d1 > 0) != (d2 > 0) and (d3 > 0) != (d4 > 0)


def convex_gap(a, b):
    """두 볼록 다각형 사이 최소 거리(겹치면 0)."""
    if any(_inside_convex(p, b) for p in a) or any(_inside_convex(p, a) for p in b):
        return 0.
    if any(_segments_cross(a[i], a[(i + 1) % len(a)], b[j], b[(j + 1) % len(b)])
           for i in range(len(a)) for j in range(len(b))):
        return 0.
    return min(min(_seg_point(p, b[i], b[(i + 1) % len(b)]) for i in range(len(b)) for p in a),
               min(_seg_point(p, a[i], a[(i + 1) % len(a)]) for i in range(len(a)) for p in b))


def _turn_box(front, rear, front_oh, rear_oh, half_w):
    hx, hy = front[0] - rear[0], front[1] - rear[1]
    n = math.hypot(hx, hy)
    hx, hy = hx / n, hy / n
    fb = (front[0] + front_oh * hx, front[1] + front_oh * hy)
    rb = (rear[0] - rear_oh * hx, rear[1] - rear_oh * hy)
    lx, ly = -hy * half_w, hx * half_w            # 진행 방향 오른쪽/왼쪽(부호만 다름, 꼭짓점 4개면 충분)
    return [(fb[0] + lx, fb[1] + ly), (fb[0] - lx, fb[1] - ly), (rb[0] - lx, rb[1] - ly), (rb[0] + lx, rb[1] + ly)]


class TruckTurn:
    """맞은편 트럭이 오토바이를 보내고, 우리 좌회전 차가 지나간 뒤 서쪽 도로(바깥 차로)로 우회전.

    - 트럭은 북쪽 정지선에서 우리 좌회전에 양보한다(기존 장면과 같은 설정). 그래서 오토바이 뒤끝이 트럭 앞끝을
      bike_clear_m 넘게 지나고, 우리 차 차체 전체가 트럭 차체보다 gap_x 이상 서쪽으로 간 뒤에 출발한다.
    - 움직이는 동안에도 트럭의 가장 서쪽 점이 우리 차의 가장 동쪽 점보다 gap_x 이상 동쪽에 있게 속도를 줄인다
      (우리 차 뒤를 따라가며 옆에 나란히 서지 않음).
    - 앞차축은 turn_front_path 를 따라가고 뒤차축은 끌려온다(자전거 모형). 물리는 끄고 위치만 옮긴다.
    - 시뮬레이터 정답 위치로 움직이는 교통 참가자이며 자율차 LiDAR 판단에는 관여하지 않는다."""

    def __init__(self, truck_front_y, truck_len, truck_half_w, lane_x=LANE_X, front_oh=None, rear_oh=None,
                 bike_clear_m=2., gap_x=3., a_acc=1.2, a_brake=2.5, v_turn=4., v_straight=6., stop_front_x=-31., clear_m=2.5,
                 path=None):
        self.front_oh = .15 * truck_len if front_oh is None else front_oh
        self.rear_oh = .2 * truck_len if rear_oh is None else rear_oh
        self.wheelbase = truck_len - self.front_oh - self.rear_oh
        self.half_w = truck_half_w
        self.front_y0 = truck_front_y
        self.lane_x = lane_x
        self.path_params = dict(TURN_PATH if path is None else path)
        axle_y = truck_front_y - self.front_oh
        self.pts, self.arc = turn_front_path(axle_y, lane_x, **{k: v for k, v in self.path_params.items()})
        self.front = self.pts[0]
        self.rear = (lane_x, axle_y - self.wheelbase)
        self.s, self.v = 0., 0.
        self.k = 0                                                     # 경로 점 위치(뒤로 가지 않음)
        self.bike_clear_m, self.gap_x = bike_clear_m, gap_x
        self.a_acc, self.a_brake, self.v_turn, self.v_straight = a_acc, a_brake, v_turn, v_straight
        # 멈출 곳: 앞범퍼가 stop_front_x(서쪽 바깥 차로에 선 차량 뒤, 서쪽 보행자 장면은 밴 3 m 뒤)
        self.stop_front_x = stop_front_x
        self.s_stop = next((a for p, a in zip(self.pts, self.arc) if p[0] - self.front_oh <= stop_front_x), self.arc[-1])
        self.turn_end_x = self.path_params['turn_end_x']
        self.bike_cleared_s = self.start_s = self.turned_s = self.stopped_s = None
        self.start_ego_east_x = None
        self.follow_frames = 0                                         # 우리 차와 간격 때문에 속도를 줄인 칸 수
        self.other_hold_frames = 0                                     # 보행자 등 다른 물체 때문에 속도를 줄인 칸 수
        self.clear_m = clear_m
        self.wait_ego_frames = 0                                       # 오토바이는 지났지만 우리 차를 기다린 칸 수
        self.max_speed = 0.
        self.min_gap_x = None                                          # 움직이는 동안 (트럭 서쪽 끝 - 우리 차 동쪽 끝) 최소
        self.check = self.path_check()

    # ---- 자세 ----
    def heading(self):
        return math.atan2(self.front[1] - self.rear[1], self.front[0] - self.rear[0])

    def polygon(self, front=None, rear=None):
        return _turn_box(self.front if front is None else front, self.rear if rear is None else rear,
                         self.front_oh, self.rear_oh, self.half_w)

    def center_yaw(self):
        """차체 중심 (x, y)와 방향(도). CARLA 위치 지정용."""
        h = self.heading()
        hx, hy = math.cos(h), math.sin(h)
        fb = (self.front[0] + self.front_oh * hx, self.front[1] + self.front_oh * hy)
        rb = (self.rear[0] - self.rear_oh * hx, self.rear[1] - self.rear_oh * hy)
        return (fb[0] + rb[0]) / 2., (fb[1] + rb[1]) / 2., math.degrees(h)

    def _front_at(self, s):
        k = self.k
        while k + 1 < len(self.arc) and self.arc[k + 1] <= s:
            k += 1
        self.k = k
        if k + 1 >= len(self.arc):
            return self.pts[-1]
        u = (s - self.arc[k]) / (self.arc[k + 1] - self.arc[k])
        p, q = self.pts[k], self.pts[k + 1]
        return p[0] + u * (q[0] - p[0]), p[1] + u * (q[1] - p[1])

    def _advance(self, ds):
        """앞차축을 ds 만큼 경로를 따라 옮기고 뒤차축을 끌어옴(0.05 m 이하로 나눠 계산)."""
        n = max(1, int(math.ceil(ds / .05)))
        for _ in range(n):
            self.s = min(self.arc[-1], self.s + ds / n)
            fx, fy = self._front_at(self.s)
            dx, dy = fx - self.rear[0], fy - self.rear[1]
            d = math.hypot(dx, dy)
            self.front = (fx, fy)
            self.rear = (fx - self.wheelbase * dx / d, fy - self.wheelbase * dy / d)

    def path_check(self):
        """경로 전체를 미리 움직여 보고 보도 침범 깊이·서쪽 도로 안쪽 차로로 들어가는 정도를 잼(기록·시험용)."""
        saved = (self.front, self.rear, self.s, self.k)
        worst, inner = 0., -9.
        while self.s < self.s_stop:
            self._advance(.2)
            for x, y in self.polygon():
                worst = max(worst, sidewalk_depth(x, y))
                if x < -10.3:
                    inner = max(inner, y)                              # 서쪽 도로에서 트럭 남쪽 면(우리 쪽) y
        self.front, self.rear, self.s, self.k = saved
        return dict(sidewalk_intrusion_m=round(worst, 3), inner_lane_reach_y=round(inner, 3),
                    inner_lane_overlap_m=round(max(0., inner + 3.3), 3), wheelbase_m=round(self.wheelbase, 3))

    # ---- 매 칸 ----
    def gap_to(self, ego_poly):
        """(트럭 가장 서쪽 x) - (우리 차 가장 동쪽 x) - gap_x. 0 이상이면 우리 차가 충분히 앞(서쪽)에 있음."""
        return min(x for x, _ in self.polygon()) - max(x for x, _ in ego_poly) - self.gap_x

    def update(self, now, dt, bike_rear_y, ego_poly, others=()):
        """bike_rear_y: 오토바이 뒤끝 y(남쪽 +). ego_poly: 직전 칸 우리 차 차체.
        others: 트럭이 clear_m 보다 가까이 가지 않을 다른 물체 차체(예: 서쪽 도로 보행자). 반환: 'wait', 'start', 'move', 'stop'."""
        gap = self.gap_to(ego_poly)
        if self.start_s is None:
            if self.bike_cleared_s is None and bike_rear_y is not None and bike_rear_y >= self.front_y0 + self.bike_clear_m:
                self.bike_cleared_s = now
            if self.bike_cleared_s is None:
                return 'wait'
            if gap < 0.:
                self.wait_ego_frames += 1
                return 'wait'
            self.start_s = now
            self.start_ego_east_x = round(max(x for x, _ in ego_poly), 3)
            event = 'start'
        else:
            event = 'move'
        self.min_gap_x = gap if self.min_gap_x is None else min(self.min_gap_x, gap)
        straight = self.front[0] < self.turn_end_x and abs((math.degrees(self.heading()) - 180. + 180.) % 360. - 180.) < 4.
        target = self.v_straight if straight else self.v_turn
        cap_follow = math.sqrt(2. * self.a_brake * max(0., gap))
        cap_stop = math.sqrt(2. * self.a_brake * max(0., self.s_stop - self.s))
        v_new = min(self.v + self.a_acc * dt, target, cap_stop)
        if cap_follow < v_new:
            v_new = cap_follow
            self.follow_frames += 1
        if others:
            # 보행자 등과 clear_m 안으로 가까워지지 않게(정답 위치로 움직이는 교통 참가자 양보)
            d = min(convex_gap(self.polygon(), poly) for poly in others)
            cap_other = math.sqrt(2. * self.a_brake * max(0., d - self.clear_m))
            if cap_other < v_new:
                v_new = cap_other
                self.other_hold_frames += 1
        v_new = max(0., v_new)
        ds = .5 * (self.v + v_new) * dt
        self.v = v_new
        if ds > 0.:
            self._advance(ds)
        self.max_speed = max(self.max_speed, self.v)
        if self.turned_s is None and max(x for x, _ in self.polygon()) < -10.5:
            self.turned_s = now                                        # 트럭 전체가 서쪽 도로로 들어감
        if self.stopped_s is None and self.s >= self.s_stop - .02 and self.v < .05:
            self.stopped_s = now
            return 'stop'
        return event

    def summary(self):
        return dict(path=self.path_params, check=self.check, bike_cleared_s=self.bike_cleared_s, start_s=self.start_s,
                    start_ego_east_x=self.start_ego_east_x, turned_s=self.turned_s, stopped_s=self.stopped_s,
                    wait_ego_frames=self.wait_ego_frames, follow_frames=self.follow_frames,
                    other_hold_frames=self.other_hold_frames, stop_front_x=round(self.stop_front_x, 3),
                    max_speed_m_s=round(self.max_speed, 3),
                    min_gap_x_m=None if self.min_gap_x is None else round(self.min_gap_x + self.gap_x, 3),
                    gap_rule_m=self.gap_x, front_overhang_m=round(self.front_oh, 3), rear_overhang_m=round(self.rear_oh, 3))
