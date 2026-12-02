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

from yongam_manual_moto import plan_launch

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
                 a_roll=2., v_roll=6., wait_back_m=6.):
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
        in0 = stop_line_y + 2.5 - moto_len / 2.
        self.ret = (in0, in0 + p['return_len_m'])
        self.end_c = end_center_y
        self.path_len = end_center_y - self.start_c
        self.a_pred, self.a_min, self.a_max, self.a_nom = a_pred, a_min, a_max, a_nom
        self.walker_brake = walker_brake
        self.a_dec = a_dec                                            # 가려진 동안 늦출 때 최대 감속
        self.keep_going_s = keep_going_s                              # 가속 중엔 이만큼 이른 것은 무시(예측 흔들림)
        # 가림 경계(중심 y): 옆으로 빠지기 hold_margin_m 전. 출발 뒤에도 여기 전까지는 다시 계획·중단 가능
        self.hold_c = max(self.out[0] - hold_margin_m, self.start_c + 2.)
        # 예약 뒤 기다릴 때 다가가 서는 곳: 가림 경계 wait_back_m 뒤(여기서 출발해도 가려진 채 다시 계획할 거리가 남음)
        self.wait_c = max(self.hold_c - wait_back_m, self.start_c)
        self.a_roll, self.v_roll = a_roll, v_roll                     # 예약 뒤 기다리는 동안 대기 지점까지 다가가는 가속·속도
        self.armed_s = None
        self.release_s = None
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
        hidden = self.start_c + self.s < self.hold_c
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
        self._move(dt, a, v_cap, limit_c=self.hold_c if stay_hidden else None)
        if self.reveal is None and self.start_c + self.s >= self.hold_c:
            # 보이기 시작한 순간의 목표(오토바이 정지선 통과 목표 시각, 우리 차 중앙선 도달 예상 시각)
            self.reveal = dict(sim_s=round(now, 3), speed_kmh=round(self.v * 3.6, 1), last_case=self._last_case,
                               t_ego_center_pred=None if t_ego_center is None else round(t_ego_center, 3),
                               ego_center_pred_s=None if t_ego_center is None else round(now + t_ego_center, 3),
                               target_line_s=None if t_ego_center is None else
                               round(now + self.need_time(t_ego_center), 3))
        return event

    def summary(self):
        return dict(seed=self.seed, params=self.p, target_kmh=self.p['kmh'], stop_line_y=round(self.stop_y, 3),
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
    경로 위치, ego_target 은 우리 차 목표 속도(0 이면 서 있으려 함).
    반환 (우리 차가 이미 중앙선 넘음?, 우리 차 중앙선까지 예상 시간, 오토바이 앞 보행자 거리, 우리 차가 서 있으려 함?)."""
    walker_poly = prev['walker_poly']
    ego_crossed = min(x for x, _ in prev['ego_poly']) <= 0.
    t_ego = None
    if not ego_crossed and s_center is not None:
        s_now = route_position(route, route_s, prev['ego']['x'], prev['ego']['y'], hint)
        cap_until = prev.get('cap_until_s')
        t_ego = ego_time_to_center(max(0., s_center - s_now), prev['ego']['speed'], scene.a_pred, free_speed,
                                   prev.get('cap_speed'), None if cap_until is None else cap_until - s_now)
    walker_ahead = None
    if scene.release_s is not None:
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
                               '출발 · 우리 차가 이미 중앙선을 넘어 바로 출발' if ego_crossed else
                               '출발 예약 · 우리 차가 다시 움직이면 맞춰 출발' if ego_holding else
                               '출발 예약 · 우리 차가 중앙선에 들어가는 때에 맞춰 출발')
    out['event'] = scene.update(now, dt, t_ego, walker_ahead, ego_holding)
    if out['event'] == 'launch':
        plan = scene.plan
        late = (' · 중앙선 넘은 뒤 출발' if plan['after_center_line'] else
                f" · {plan['late_s']:.1f}초 늦음" if plan['case'] == '늦음' and plan['late_s'] else '')
        arrive = '' if plan['planned_line_s'] is None else f" · 정지선 예정 {plan['planned_line_s']:.2f}초"
        out['messages'].append(f"트럭 뒤 오토바이 출발 · {plan['case']} · 목표 {scene.p['kmh']:.0f} km/h{arrive}{late}")
    elif out['event'] == 'wait_ego':
        out['messages'].append('오토바이 대기 · 우리 차가 다시 움직이면 출발 시각 계산')
    elif out['event'] == 'hidden_wait':
        out['messages'].append('오토바이가 트럭 뒤에서 속도 조절 · 우리 차가 예측보다 늦거나 멈춤')
    return out
