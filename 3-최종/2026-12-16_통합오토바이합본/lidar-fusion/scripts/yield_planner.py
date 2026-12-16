"""12/15 늦은 출발 (2): 맞은편 고속 물체를 미리 보고 '서행 양보'한다.

clear_through.py(서기 / 빠져나가기 둘 중 하나)를 속도 계획으로 바꾼 것이다. 매 틱 다음 순서로 고른다.
1) 계획 속도로 가도 겹치지 않으면 그대로 간다(먼저 지나가기 또는 물체가 지나간 뒤 도착).
2) 맞은편 물체가 교차 띠를 다 지나간 뒤(+여유)에 내 차가 띠에 닿도록 속도를 낮춘다(서행).
   가능한 서행 속도 중 가장 빠른 값을 쓰고, 물체 속도가 바뀌면 매 틱 다시 계산한다.
   띠에 가까워질수록 '띠 앞에서 설 수 있는 속도'를 넘지 않는다.
3) 서행 속도는 0.6 m/s 아래로 내리지 않고, 물체가 아직 안 지나갔으면 띠 앞에서 선다. 띠 = 맞은편 차로.
   정지 지점 0.5 m 안에서는 물체가 곧 지나갈 때(필요 속도 0.3 m/s 이상)까지 조금씩 끌지 않고 기다린다.
4) 이미 띠 안이면(띠 앞에서 설 수 없으면) 계속 가기 → 서도 맞은편 차로 몫 밖이면 정지 → 가속해 빠져나가기 순.
맞은편 물체는 잠깐 안 보여도 1.5초 동안 마지막 속도로 예측을 이어 간다(추적 ID가 바뀌면 새 ID로 넘긴다).

조기 위협(12/15 추가): 추적기의 속도 확정(관측 4회 이상, 0.25초 넘게)을 기다리지 않는다. 북쪽 도로에서 새로 관측된
상자들의 앞끝(우리 쪽 끝)을 추적 ID와 상관없이 이어(사슬), 세 번의 관측(LiDAR 한 바퀴 0.1초 간격, 0.2초) 동안
매번 비슷한 속도로 남쪽으로 5 m/s 이상 움직이면 바로 위협으로 본다. 빠른 오토바이는 추적 ID가 0.1~0.2초마다 바뀌고 트럭 앞을 지날 때 트럭 상자에
묻히기도 해서 속도 확정이 1초 넘게 늦어질 수 있기 때문이다. 조기 위협은 0.8초 동안 마지막 속도로 예측을 이어 간다.
판단은 확정 위협과 똑같이 한다(띠 앞 서행·정지, 띠 안 계속 가기·정지·빠져나가기). 조기 위협에 묶인 추적 ID는
경로 장애물 판단기가 따로 세우지 않으므로, 확정을 기다리는 동안 아무도 맡지 않는 틈이 생기지 않게 하기 위해서다.

가림 접근 서행(12/15 추가): 위협이 안 보여도 맞은편 도로가 트럭 등에 가려 있으면(NorthOcclusion의 LiDAR 시선 검사),
교차 띠(맞은편 차로) 앞까지 1 m/s²로 줄여 띠 앞에서 1 m/s가 되게 다가간다. 띠 안에서는 제한하지 않는다(가려진 차로에
오래 머물지 않게). 가려진 곳에서 빠른 물체가 늦게 나타나도 띠 앞에서 서행·정지할 여유를 남기려는 것이다.

이 판단기가 맡은 물체(남쪽으로 4 m/s 이상 달리는 남북 도로 위 물체)는 경로 장애물 판단기(route_obstacle_guard)가
따로 정지시키지 않는다. 둘이 같은 물체로 각각 서기/가기를 정하면 너무 일찍 서기 때문이다.

가정(용암 교차로 남북 도로 전용): 맞은편 물체는 +y로 달리고, 교차 지점에서는 지도상 맞은편 차로(x -3.4~-0.6)를
지난다. 트럭을 추월하며 우리 차로에 나온 물체도 교차로 전에 제 차로로 돌아온다고 본다. 단, 1초 안에 내 차 높이에
닿는데 아직 우리 차로 쪽에 있고 돌아오는 움직임이 없으면 그 가로 범위를 그대로 쓴다(정면 충돌 대비).
입력은 LiDAR 추적 후보와 내 차 상태·경로뿐이다(정답 위치를 쓰지 않는다).
"""
import math

from yongam_routes import rectangle

OPP_LANE = (-3.4, -0.6)
# 맞은편 물체가 교차 지점에서 실제로 달리는 차로 몫(차로 중심 -1.645 ± 0.45 m). 띠 안에서 서도 될지 볼 때 쓴다.
OPP_CORE = (-2.1, -1.2)
HALF = (2.4, 1.08)
# 맞은편 차로 + 우리 차로(추월 중인 물체 포함). 이 밖의 물체는 맡지 않는다.
CORRIDOR_X = (-4.8, 2.4)


def clipped_y(corners, lo, hi):
    """차체 다각형을 lo <= x <= hi 로 자른 부분의 y 범위. 걸치지 않으면 None."""
    poly = list(corners)
    for bound, keep_ge in ((lo, True), (hi, False)):
        out = []
        for i, (x1, y1) in enumerate(poly):
            x0, y0 = poly[i - 1]
            in0 = x0 >= bound if keep_ge else x0 <= bound
            in1 = x1 >= bound if keep_ge else x1 <= bound
            if in1 != in0 and x1 != x0:
                out.append((bound, y0 + (y1 - y0) * (bound - x0) / (x1 - x0)))
            if in1:
                out.append((x1, y1))
        poly = out
        if not poly:
            return None
    ys = [y for _, y in poly]
    return min(ys), max(ys)


class YieldPlanner:
    def __init__(self, *, accel=1.5, soft_decel=1.5, cap_decel=2.5, max_decel=4.0, go_speed=7.0, go_accel=3.0,
                 first_margin_s=1.0, clear_margin_s=.3, after_margin_s=.3, front_margin_s=.3, speed_factor=1.2,
                 min_crawl=.6, memory_s=1.5, min_vy=4.0, edge_buffer=.3, headon_s=1.0,
                 early=True, early_min_vy=5.0, early_points=3, early_span_s=.15, early_memory_s=.8,
                 early_north_y=-8., occluded_approach=True, occluded_speed=1.0, occluded_decel=1.0, hold_zone_m=.5):
        self.accel, self.soft_decel, self.cap_decel, self.max_decel = accel, soft_decel, cap_decel, max_decel
        self.go_speed, self.go_accel = go_speed, go_accel
        self.first_margin_s, self.clear_margin_s, self.after_margin_s = first_margin_s, clear_margin_s, after_margin_s
        self.front_margin_s, self.speed_factor = front_margin_s, speed_factor
        self.min_crawl, self.memory_s, self.min_vy = min_crawl, memory_s, min_vy
        self.edge_buffer, self.headon_s = edge_buffer, headon_s
        self.early, self.early_min_vy, self.early_points = early, early_min_vy, early_points
        self.early_span_s, self.early_memory_s, self.early_north_y = early_span_s, early_memory_s, early_north_y
        self.occluded_approach, self.occluded_speed, self.occluded_decel = occluded_approach, occluded_speed, occluded_decel
        self.hold_zone_m = hold_zone_m
        self.chains, self.chain_seq, self.early_boxes = [], 0, {}   # 조기 위협 사슬(ID 무관)
        self.debug = []            # 북쪽 도로 회랑 후보 기록(분석용, 최대 400개)
        self.threats = {}          # 추적 ID → 마지막 관측(lo, hi, vx, vy, seen, early)
        self.clearing = None       # 띠 안에서 계속 가기/빠져나가기를 고른 뒤: (시각, 띠, 속도, 종류)
        self.events = []
        self.last_mode = None
        self.last_early = None
        self.stats = dict(first_crawl_s=None, first_stop_s=None, first_go_s=None, first_keep_s=None,
                          min_yield_speed_m_s=None, crawl_s=0., stop_s=0., handed_over=0,
                          first_early_s=None, first_confirmed_s=None, early_only_s=0., first_caution_s=None, caution_s=0.)

    def params(self):
        return dict(accel_m_s2=self.accel, soft_decel_m_s2=self.soft_decel, cap_decel_m_s2=self.cap_decel,
                    max_decel_m_s2=self.max_decel, go_speed_m_s=self.go_speed, go_accel_m_s2=self.go_accel,
                    first_margin_s=self.first_margin_s, clear_margin_s=self.clear_margin_s,
                    after_margin_s=self.after_margin_s, front_margin_s=self.front_margin_s,
                    speed_factor=self.speed_factor, min_crawl_m_s=self.min_crawl, memory_s=self.memory_s,
                    min_vy_m_s=self.min_vy, edge_buffer_m=self.edge_buffer, headon_s=self.headon_s,
                    early=self.early, early_min_vy_m_s=self.early_min_vy, early_points=self.early_points,
                    early_span_s=self.early_span_s, early_memory_s=self.early_memory_s, early_north_y=self.early_north_y,
                    occluded_approach=self.occluded_approach, occluded_speed_m_s=self.occluded_speed,
                    occluded_decel_m_s2=self.occluded_decel, hold_zone_m=self.hold_zone_m)

    # ---------- 맡을 물체와 기억 ----------
    def owns(self, t):
        """남북 도로 위에서 남쪽(+y)으로 빠르게 달리는 실측 후보."""
        if not (t.get('velocity_confirmed') and t.get('observed', True) and t.get('hits', 0) >= 3):
            return False
        vx, vy = t.get('vx', 0.), t.get('vy', 0.)
        if not (self.min_vy <= vy <= 30.) or abs(vx) > .6 * vy + .5:
            return False
        lo, hi = t['lo'], t['hi']
        width, length = hi[0] - lo[0], hi[1] - lo[1]
        # 트럭 옆면처럼 도로와 나란한 얇은 면 조각은 제외한다.
        if width < .2 or width > 3. or length > 7.:
            return False
        if len(lo) > 2 and hi[2] - lo[2] < .3:
            return False
        return CORRIDOR_X[0] <= lo[0] and hi[0] <= CORRIDOR_X[1]

    def _early_shape(self, t):
        """속도 확정 전 조기 위협 후보 모양: 관측 중, 회랑 안, 북쪽 도로, owns와 같은 크기 조건."""
        if t.get('velocity_confirmed') or not t.get('observed', True):
            return False
        lo, hi = t['lo'], t['hi']
        width, length = hi[0] - lo[0], hi[1] - lo[1]
        if width < .2 or width > 3. or length > 7. or (len(lo) > 2 and hi[2] - lo[2] < .3):
            return False
        return CORRIDOR_X[0] <= lo[0] and hi[0] <= CORRIDOR_X[1] and hi[1] < self.early_north_y

    def handled_ids(self, tracks):
        ids = {t['id'] for t in tracks if self.owns(t)} | {k for k in self.threats if not isinstance(k, str)}
        for th in self.threats.values():
            ids.update(th.get('ids', ()))   # 조기 위협 사슬에 묶인 추적 ID
        return ids

    def _remember(self, now, tracks):
        fresh = set()   # 이번 틱에 다시 본 '속도 확정' 위협
        for t in tracks:
            if len(self.debug) < 400 and t['hi'][1] < self.early_north_y and t['lo'][0] > CORRIDOR_X[0] \
                    and t['hi'][0] < CORRIDOR_X[1] and t.get('observed', True) and t.get('hits', 0) <= 12:
                self.debug.append((round(now, 2), t['id'], [round(v, 2) for v in t['lo']], [round(v, 2) for v in t['hi']],
                                   t.get('hits'), bool(t.get('velocity_confirmed')), round(t.get('vy', 0.), 2)))
            if self.owns(t):
                self.threats[t['id']] = dict(lo=tuple(t['lo'][:2]), hi=tuple(t['hi'][:2]), vx=t.get('vx', 0.),
                                             vy=t['vy'], seen=now, early=False)
                fresh.add(t['id'])
                if self.stats['first_confirmed_s'] is None:
                    self.stats['first_confirmed_s'] = round(now, 2)
        for tid in list(self.threats):
            th = self.threats[tid]
            if tid in fresh or th.get('early'):
                continue
            if now - th['seen'] > self.memory_s:
                del self.threats[tid]
                continue
            # 추적 ID가 바뀐 경우: 예측 위치 근처(같은 차로, 조금 앞)에 새로 맡은 후보가 있으면 넘긴다.
            age = now - th['seen']
            cx = (th['lo'][0] + th['hi'][0]) / 2
            cy = (th['lo'][1] + th['hi'][1]) / 2 + th['vy'] * age
            for fid in fresh:
                f = self.threats[fid]
                fx, fy = (f['lo'][0] + f['hi'][0]) / 2, (f['lo'][1] + f['hi'][1]) / 2
                if abs(fx - cx) <= 1.8 and -2.5 <= fy - cy <= 9.:
                    del self.threats[tid]
                    self.stats['handed_over'] += 1
                    break
        if self.early:
            self._early_update(now, tracks)

    def _near_confirmed(self, now, cx, front):
        """조기 사슬이 이미 '속도 확정' 위협과 같은 물체인지(예측 앞끝 근처)."""
        for th in self.threats.values():
            if th.get('early'):
                continue
            age = now - th['seen']
            tx = (th['lo'][0] + th['hi'][0]) / 2
            tf = th['hi'][1] + th['vy'] * age
            if abs(tx - cx) <= 1.8 and -4. <= front - tf <= 4.:
                return True
        return False

    def _early_update(self, now, tracks):
        """조기 위협(ID 무관 사슬): 북쪽 도로 회랑에서 새로 관측된 상자의 앞끝(우리 쪽 끝)을 이어,
        남쪽으로 빠르게 다가오는 물체를 속도 확정 전에 찾는다. 빠른 오토바이는 추적 ID가 0.1~0.2초마다 바뀌고
        트럭 앞을 지날 때는 트럭 상자에 묻히기도 해서, ID별 이력으로는 늦거나 끊긴다(12/15 CARLA 기록).
        추적기는 LiDAR 한 바퀴(0.1초)마다 갱신되므로 판단 틱(0.05초)에 같은 상자가 다시 오면 새 관측으로 보지 않는다."""
        boxes = {}
        for t in tracks:
            if self.owns(t) or not self._early_shape(t):
                continue
            boxes[t['id']] = (tuple(round(v, 3) for v in t['lo'][:2]), tuple(round(v, 3) for v in t['hi'][:2]))
        new = [(tid, box) for tid, box in boxes.items() if self.early_boxes.get(tid) != box]
        self.early_boxes = boxes
        for tid, (lo, hi) in new:
            cx, front = (lo[0] + hi[0]) / 2, hi[1]
            best = None
            for chain in self.chains:
                t0, x0, f0 = chain['obs'][-1]
                gap = now - t0
                if not (.04 < gap <= self.early_memory_s) or abs(cx - x0) > 1.5:
                    continue
                dy = front - f0
                if not (.2 <= dy <= 25. * gap + .5):
                    continue
                err = abs(front - (f0 + chain['vy'] * gap)) if chain.get('vy') else dy
                if best is None or err < best[0]:
                    best = (err, chain)
            if best is None:
                self.chain_seq += 1
                chain = dict(key=f'early-{self.chain_seq}', obs=[], ids=set())
                self.chains.append(chain)
            else:
                chain = best[1]
            chain['obs'] = [o for o in chain['obs'] if now - o[0] <= .5][-4:] + [(now, cx, front)]
            chain['ids'].add(tid)
            chain['lo'], chain['hi'], chain['seen'] = lo, hi, now
            obs = chain['obs']
            span = obs[-1][0] - obs[0][0]
            if len(obs) >= self.early_points and span >= self.early_span_s:
                vy = (obs[-1][2] - obs[0][2]) / span
                vx = (obs[-1][1] - obs[0][1]) / span
                # 매 관측 사이 속도가 전체 평균과 비슷해야 한다(정지한 조각 둘을 잇는 우연한 '빠른 물체'를 막음).
                steps = [(b[2] - a[2]) / (b[0] - a[0]) for a, b in zip(obs, obs[1:])]
                steady = all(.4 * vy <= v <= 2.5 * vy for v in steps)
                if steady and self.early_min_vy <= vy <= 25. and abs(vx) <= .6 * vy + .5:
                    chain['vy'], chain['vx'] = vy, vx
        self.chains = [c for c in self.chains if now - c['seen'] <= self.early_memory_s]
        live = set()
        for chain in self.chains:
            if not chain.get('vy') or self._near_confirmed(now, (chain['lo'][0] + chain['hi'][0]) / 2,
                                                            chain['hi'][1] + chain['vy'] * (now - chain['seen'])):
                continue
            live.add(chain['key'])
            self.threats[chain['key']] = dict(lo=chain['lo'], hi=chain['hi'], vx=chain['vx'], vy=chain['vy'],
                                              seen=chain['seen'], early=True, ids=sorted(chain['ids']))
            if self.stats['first_early_s'] is None:
                self.stats['first_early_s'] = round(now, 2)
        for key in [k for k, th in self.threats.items() if th.get('early') and k not in live]:
            del self.threats[key]

    # ---------- 내 차 경로 ----------
    @staticmethod
    def _footprints(route, index, ego, s_max=30.):
        """경로를 따라 간 거리 s마다 내 차 차체의 x, y 범위."""
        poses, dist, last = [(0., ego)], 0., (ego['x'], ego['y'])
        hx, hy = math.cos(math.radians(ego['yaw'])), math.sin(math.radians(ego['yaw']))
        ahead = False
        for p in route[max(0, index):]:
            # 경로 추종 지점이 내 차보다 뒤에 남아 있으면(빠르게 지날 때) 그 점은 건너뛴다.
            # 뒤쪽 점을 앞으로 갈 자세로 보면, 이미 빠져나간 띠를 다시 지나는 것으로 잘못 본다(12/15 고침).
            if not ahead and (p['x'] - ego['x']) * hx + (p['y'] - ego['y']) * hy <= 0.:
                continue
            ahead = True
            dist += math.dist(last, (p['x'], p['y']))
            last = (p['x'], p['y'])
            poses.append((dist, p))
            if dist > s_max:
                break
        out = []
        for s, p in poses:
            corners = rectangle(p, HALF, margin=.1)
            xs, ys = zip(*corners)
            out.append((s, min(xs), max(xs), min(ys), max(ys), corners))
        return out

    @staticmethod
    def _fp_at(fp, s):
        for row in fp:
            if row[0] >= s:
                return row
        return fp[-1]

    @staticmethod
    def _crossing(fp, band):
        """차체가 띠에 들어가는 거리, 빠져나오는 거리, 띠 안에 있는 동안 차체 가운데 띠에 걸친 부분의 y 범위."""
        lo, hi = band
        s_in = s_out = None
        y_lo, y_hi = math.inf, -math.inf
        prev = None
        for row in fp:
            s, x0, x1, y0, y1, corners = row
            inside = x1 >= lo and x0 <= hi
            if inside:
                part = clipped_y(corners, lo, hi)
                if part is not None:
                    y0, y1 = part
                if s_in is None:
                    if prev is None:
                        s_in = 0.
                    else:
                        px0 = prev[1]
                        frac = (px0 - hi) / (px0 - x0) if px0 > hi >= x0 and px0 > x0 else 1.
                        s_in = prev[0] + (s - prev[0]) * min(1., max(0., frac))
                y_lo, y_hi = min(y_lo, y0), max(y_hi, y1)
            elif s_in is not None:
                px1 = prev[2]
                frac = (px1 - lo) / (px1 - x1) if px1 >= lo > x1 and px1 > x1 else 1.
                s_out = prev[0] + (s - prev[0]) * min(1., max(0., frac))
                break
            prev = row
        if s_in is None:
            return None
        if s_out is None:
            s_out = fp[-1][0] + 5.
        return s_in, s_out, (y_lo, y_hi)

    # ---------- 속도 모형 ----------
    def _time_to(self, s, v0, vt, a_up=None, a_dn=None):
        """v0에서 vt까지 일정 가감속 후 vt 유지로 거리 s에 닿는 시간."""
        a_up, a_dn = a_up or self.accel, a_dn or self.soft_decel
        if s <= 0.:
            return 0.
        if vt >= v0:
            t_r = (vt - v0) / a_up
            s_r = (v0 + vt) / 2 * t_r
            if s <= s_r:
                return (-v0 + math.sqrt(v0 * v0 + 2 * a_up * s)) / a_up
            return t_r + (s - s_r) / max(vt, 1e-6)
        t_r = (v0 - vt) / a_dn
        s_r = (v0 + vt) / 2 * t_r
        if s <= s_r:
            return (v0 - math.sqrt(max(0., v0 * v0 - 2 * a_dn * s))) / a_dn
        if vt <= 1e-6:
            return math.inf
        return t_r + (s - s_r) / vt

    def _s_at(self, t, v0, vt, a_up, a_dn):
        if vt >= v0:
            t_r = (vt - v0) / a_up
            if t <= t_r:
                return v0 * t + .5 * a_up * t * t
            return v0 * t_r + .5 * a_up * t_r * t_r + vt * (t - t_r)
        t_r = (v0 - vt) / a_dn
        if t <= t_r:
            return v0 * t - .5 * a_dn * t * t
        return v0 * t_r - .5 * a_dn * t_r * t_r + vt * (t - t_r)

    def _crawl_speed(self, s_in, v0, plan, t_b):
        """t_b 뒤에 띠에 닿는 가장 빠른 목표 속도(계획 속도 이하)."""
        if self._time_to(s_in, v0, plan) >= t_b:
            return plan
        if self._time_to(s_in, v0, 0.) < t_b:
            return 0.
        lo, hi = 0., plan
        for _ in range(18):
            mid = (lo + hi) / 2
            if self._time_to(s_in, v0, mid) >= t_b:
                lo = mid
            else:
                hi = mid
        return lo

    # ---------- 맞은편 물체 예측 ----------
    def _propagated(self, th, now):
        age = now - th['seen']
        return th['lo'][1] + th['vy'] * age, th['hi'][1] + th['vy'] * age

    def _window(self, th, now, ys):
        """물체가 내 차 y 범위(±0.4 m)를 차지하는 시간 [t_a, t_b]. 이미 지나갔으면 None."""
        lo_y, hi_y = self._propagated(th, now)
        vy = th['vy']
        near, far = ys[0] - .4, ys[1] + .4
        if lo_y > far:
            return None
        t_a = 0. if hi_y >= near else max(0., (near - hi_y) / (self.speed_factor * vy) - self.front_margin_s)
        t_b = (far - lo_y) / vy + self.after_margin_s
        return t_a, t_b

    def _front_arrival_fast(self, th, now, near, accel=3., v_max=22.):
        """먼저 지나갈지 볼 때만 쓴다: 물체가 지금부터 계속 가속한다고 보고 앞끝이 near에 닿는 시각."""
        _, hi_y = self._propagated(th, now)
        gap = near - hi_y
        if gap <= 0.:
            return 0.
        v = max(th['vy'], .1)
        t_cap = max(0., (v_max - v) / accel)
        s_cap = v * t_cap + .5 * accel * t_cap * t_cap
        if gap <= s_cap:
            return (-v + math.sqrt(v * v + 2 * accel * gap)) / accel
        return t_cap + (gap - s_cap) / v_max

    def _headon(self, th, now, ego_ys):
        """아직 우리 차로 쪽에 있고 1초 안에 내 차 높이에 닿으면 그 가로 범위도 띠에 넣는다."""
        if th['lo'][0] <= OPP_LANE[1] or th['vx'] < -.5:
            return False
        _, hi_y = self._propagated(th, now)
        return (ego_ys[0] - .4 - hi_y) / (self.speed_factor * th['vy']) <= self.headon_s

    def _conflict(self, body_at, band, th, now, horizon=4.):
        """body_at(t) → 차체 (xmin, xmax, ymin, ymax). 물체 앞·뒤 끝이 차체 y 범위에 걸리는 동안 차체가 띠 안이면 충돌."""
        lo_y, hi_y = self._propagated(th, now)
        vy = th['vy']
        for k in range(int(horizon / .05) + 1):
            t = k * .05
            _, x0, x1, _, _, corners = body_at(t)
            if x1 < band[0] or x0 > band[1]:
                continue
            part = clipped_y(corners, band[0], band[1])
            if part is None:
                continue
            y0, y1 = part
            front = hi_y + self.speed_factor * vy * (t + self.front_margin_s)
            rear = lo_y + vy * max(0., t - self.front_margin_s)
            if front >= y0 - .4 and rear <= y1 + .4:
                return t
        return None

    # ---------- 판단 ----------
    def _cmd(self, now, mode, speed, reason, detail):
        if mode != self.last_mode or detail.get('early') != self.last_early or len(self.events) < 2:
            if len(self.events) < 300:
                self.events.append(dict(sim_s=round(now, 2), mode=mode, speed_m_s=round(speed, 2),
                                        **{k: (round(v, 2) if isinstance(v, float) else v) for k, v in detail.items()}))
        self.last_mode, self.last_early = mode, detail.get('early')
        key = dict(crawl='first_crawl_s', stop='first_stop_s', go='first_go_s', keep='first_keep_s',
                   caution='first_caution_s').get(mode)
        if key and self.stats[key] is None:
            self.stats[key] = round(now, 2)
        if mode in ('crawl', 'stop', 'both'):
            low = self.stats['min_yield_speed_m_s']
            self.stats['min_yield_speed_m_s'] = round(speed if low is None else min(low, speed), 2)
        ids = set()
        for key, th in self.threats.items():
            if isinstance(key, str):
                ids.update(th.get('ids', ()))   # 조기 위협 사슬에 묶인 추적 ID
            else:
                ids.add(key)
        return dict(mode=mode, speed=speed, reason=reason, ids=sorted(ids))

    def _caution(self, now, cross, plan, view_blocked, dt):
        """가림 접근 서행: 위협은 안 보이지만 맞은편 도로가 가려 있으면 띠 앞까지 천천히 다가간다(띠 안에서는 제한 없음)."""
        d = None if cross is None else cross[0] - self.edge_buffer
        cap = None if d is None or d <= 0. else math.sqrt(self.occluded_speed ** 2 + 2 * self.occluded_decel * d)
        if not (self.occluded_approach and view_blocked) or cap is None or cap >= plan:
            self.last_mode = None
            return None
        self.stats['caution_s'] += dt
        return self._cmd(now, 'caution', cap, f'맞은편 도로 가림 · 교차 띠 앞까지 서행 {cap:.1f} m/s',
                         dict(s_in=cross[0], early=None))

    def update(self, now, ego, tracks, route, index, plan_speed, dt=.05, view_blocked=False):
        """None: 맡은 물체 없음(원래 판단 유지). 그 밖에는 dict(mode, speed, reason, ids).
        view_blocked: 맞은편 도로가 가려 있는지(가림 접근 서행에만 씀)."""
        self._remember(now, tracks)
        v0, plan = ego['speed'], max(.1, plan_speed)
        fp = self._footprints(route, index, ego)
        lane_band = (OPP_LANE[0] - .2, OPP_LANE[1] + .2)
        cross = self._crossing(fp, lane_band)
        if self.clearing is not None:
            since, band, speed, kind = self.clearing
            if fp[0][2] < band[0] - .2 or now - since > 5.:
                self.clearing = None
                self.events.append(dict(sim_s=round(now, 2), mode='cleared'))
            else:
                # 띠 안에서 빠져나가는 중에는 서지 않는다. 계획 속도가 위험해지면 가속으로 바꾼다.
                if kind == 'keep' and cross is not None and self.threats:
                    body = lambda t: self._fp_at(fp, self._s_at(t, v0, speed, self.accel, self.soft_decel))
                    if any(self._conflict(body, self._band(th, now, cross[2]), th, now) is not None
                           for th in self.threats.values()):
                        self.clearing = (since, band, self.go_speed, 'go')
                        speed, kind = self.go_speed, 'go'
                mode = 'go' if kind == 'go' else 'keep'
                return self._cmd(now, mode, speed, '맞은편 고속 물체 · 교차 구간을 빠져나감', dict(kind=kind))
        if not self.threats or cross is None:
            return self._caution(now, cross, plan, view_blocked, dt)
        s_in, s_out, ys = cross
        windows = []
        for tid, th in list(self.threats.items()):
            w = self._window(th, now, ys)
            if w is None:
                del self.threats[tid]      # 내 차 y 범위를 이미 지나감
                continue
            windows.append((tid, th, *w))
        if not windows:
            return self._caution(now, cross, plan, view_blocked, dt)
        early_only = all(th.get('early') for _, th, _, _ in windows)
        if early_only:
            self.stats['early_only_s'] += dt
        headon = any(self._headon(th, now, ys) for _, th, _, _ in windows)
        t_a = min(w[2] for w in windows)
        t_b = max(w[3] for w in windows)
        d = s_in - self.edge_buffer
        stop_ok = s_in > .05 and not headon and v0 * v0 <= 2 * self.max_decel * max(0., d) + .05
        detail = dict(v0=v0, s_in=s_in, s_out=s_out, t_a=t_a, t_b=t_b, ids=[w[0] for w in windows], early=early_only)
        if stop_ok:
            # 1) 충분한 여유로 먼저 지나가기(물체가 계속 가속한다고 보고 도착 시각을 잡는다)
            t_first = min(self._front_arrival_fast(th, now, ys[0] - .4) for _, th, _, _ in windows)
            detail.update(t_first=t_first)
            if self._time_to(s_out, v0, plan) + self.first_margin_s <= t_first:
                return self._cmd(now, 'keep', plan, '맞은편 고속 물체 · 도착 전에 교차 구간을 지남', detail)
            # 2) 지나간 뒤 닿도록 서행(띠 앞에서 설 수 있는 속도 이하)
            v_c = self._crawl_speed(s_in, v0, plan, t_b)
            cap = math.sqrt(2 * self.cap_decel * max(0., d))
            detail.update(crawl_m_s=v_c, cap_m_s=cap)
            if v_c >= plan - 1e-6 and cap >= plan:
                return self._cmd(now, 'keep', plan, '맞은편 고속 물체 · 지나간 뒤 도착(속도 유지)', detail)
            # 서행 속도가 너무 낮으면 최소 서행 속도로 가다가, 물체가 아직 안 지나갔으면 띠 앞에서 선다(cap이 0으로 줄어듦).
            if d <= self.hold_zone_m and v_c < .3:
                # 정지 지점 바로 앞(0.5 m 안)에서는 최소 서행으로 몇 cm씩 끌고 서기를 되풀이하지 않고 기다린다.
                speed = 0.
            else:
                speed = min(plan, max(v_c, self.min_crawl), cap)
            if speed > .05:
                self.stats['crawl_s'] += dt
                return self._cmd(now, 'crawl', speed, f'맞은편 고속 물체 · 지나간 뒤 닿도록 서행 {speed:.1f} m/s', detail)
            # 3) 띠 앞에 닿았는데 아직 안 지나갔으면 선다.
            self.stats['stop_s'] += dt
            return self._cmd(now, 'stop', 0., '맞은편 고속 물체 · 맞은편 차로 앞에서 정지 대기', detail)
        # 4) 이미 띠 안(또는 띠 앞에서 설 수 없음)
        keep_body = lambda t: self._fp_at(fp, self._s_at(t, v0, max(v0, plan), self.accel, self.soft_decel))
        go_body = lambda t: self._fp_at(fp, self._s_at(t, v0, self.go_speed, self.go_accel, self.soft_decel))
        stop_row = self._fp_at(fp, v0 * v0 / (2 * self.max_decel) + .1)
        keep_hit = go_hit = None
        stop_in_core = stop_row[1] < OPP_CORE[1] and stop_row[2] > OPP_CORE[0]
        stop_hit = None
        for _, th, _, _ in windows:
            band = self._band(th, now, ys)
            hit = self._conflict(keep_body, band, th, now)
            keep_hit = hit if keep_hit is None or (hit is not None and hit < keep_hit) else keep_hit
            if headon or stop_in_core:
                hit = self._conflict(lambda t: stop_row, band, th, now)
                stop_hit = hit if stop_hit is None or (hit is not None and hit < stop_hit) else stop_hit
            hit = self._conflict(go_body, band, th, now)
            go_hit = hit if go_hit is None or (hit is not None and hit < go_hit) else go_hit
        detail.update(keep_hit_s=keep_hit, stop_hit_s=stop_hit, go_hit_s=go_hit, stop_in_core=stop_in_core,
                      headon=headon)
        band = (min(lane_band[0], min(th['lo'][0] for _, th, _, _ in windows) - .2),
                max(lane_band[1], max(th['hi'][0] for _, th, _, _ in windows) + .2))
        if keep_hit is None:
            self.clearing = (now, band, max(v0, plan), 'keep')
            return self._cmd(now, 'keep', max(v0, plan), '맞은편 고속 물체 · 계획 속도로 먼저 빠져나감', detail)
        if stop_hit is None:
            self.stats['stop_s'] += dt
            return self._cmd(now, 'stop', 0., '맞은편 고속 물체 · 서도 물체 차로 밖이라 정지', detail)
        if go_hit is None:
            self.clearing = (now, band, self.go_speed, 'go')
            return self._cmd(now, 'go', self.go_speed, '맞은편 고속 물체 · 서면 길을 막아 가속해 빠져나감', detail)
        return self._cmd(now, 'both', 0., '맞은편 고속 물체 · 피할 시간 부족 · 정지', detail)

    def _band(self, th, now, ego_ys):
        """띠 안 판단용 가로 범위: 맞은편 차로 + 물체의 현재 가로 범위(정면 충돌이 아니면 우리 차로 쪽은 넣지 않음)."""
        lo = min(OPP_LANE[0], th['lo'][0]) - .2
        hi = OPP_LANE[1] + .2
        if self._headon(th, now, ego_ys) or th['lo'][0] <= OPP_LANE[1]:
            hi = max(hi, th['hi'][0] + .2)
        return lo, hi
