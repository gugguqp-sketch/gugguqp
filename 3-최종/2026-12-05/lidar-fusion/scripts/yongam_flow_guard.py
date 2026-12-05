"""실제 자율차형 교차로 판단 (선택 실험, 설정 'flow_turn' 이 있을 때만 사용).

v29 기본 판단(EntryGuard, ResponsiveTurnGuard)과 같은 입력만 쓴다:
  일반 라이다 추적 후보(rear_perception.tracks), 자기 위치·속도, 자기 예정 경로(지도).
  다른 차의 정답 위치·시험 시각은 받지 않는다. 라이다 처리 값(속도 상한 10 m/s 등)은 바꾸지 않는다.

바뀌는 판단
  1. 초입(FlowEntryGuard): 맞은편 차로 후보의 도착 시간과 내 좌회전 통과 시간을 비교(간격 수용).
     충분하면 정지선에서 서지 않고 들어가고, 모자라거나 속도를 모르는 후보가 있으면 v29 처럼 정지선에서 양보.
  2. 좌회전 중(FlowTurnGuard): 뒤에서 오는 후보와의 미래 겹침을 여러 속도로 계산해,
     간격이 남는 가장 빠른 속도로 줄인다. 어떤 속도로도 간격이 안 남거나 이미 가까우면 정지.
     위협이 지나가면 다시 회전 속도로 올린다.
  라이다 속도 상한(회전 구간 10 m/s)에 걸린 후보는 실제로 더 빠를 수 있으므로 판단에서 최대 2.2배까지 가정한다.
"""
import math

from yongam_entry_guard import EntryGuard, ResponsiveTurnGuard
from yongam_quick_entry import QuickPassEntryGuard
from yongam_motorcycle import predicted_gap, predicted_clear
from yongam_routes import rectangle
from t_junction_fixture import polygon_distance

A_HALF_LEN, A_HALF_WID = 2.4, 1.08          # v29 회전 판단과 같은 자기 차체 크기
OPP_LANE = (-3.4, -0.6)                     # v29 EntryGuard 의 맞은편 차로 범위 (x)
SATURATION_M_S = 9.5                        # 회전 구간 라이다 속도 상한(10)에 걸린 것으로 보는 값
SATURATION_SCALE = 2.2                      # 상한에 걸린 후보는 최대 22 m/s 까지 가정


def _speed_scales(t, speed_cap_m_s=10.0):
    v = math.hypot(t['vx'], t['vy'])
    return (1.0, SATURATION_SCALE) if max(abs(t['vx']),abs(t['vy'])) >= .95*speed_cap_m_s else (1.0,)


def _scaled(t, k):
    if k == 1.0:
        return t
    return dict(t, vx=t['vx'] * k, vy=t['vy'] * k)


def conflict_window(route, index, ego, v_plan):
    """내 좌회전이 맞은편 차로를 가로지르는 구간의 y 범위와, 들어가는·빠져나오는 시각."""
    dist, last = 0.0, (ego['x'], ego['y'])
    t_in = t_out = None
    ys = []
    for p in route[max(0, index):]:
        q = (p['x'], p['y'])
        dist += math.dist(last, q)
        last = q
        in_lane = p['x'] - A_HALF_WID < OPP_LANE[1] and p['x'] + A_HALF_WID > OPP_LANE[0]
        if in_lane:
            ys.append(p['y'])
            if t_in is None:
                t_in = max(0.0, dist - A_HALF_LEN) / v_plan
        elif t_in is not None:
            t_out = (dist + A_HALF_LEN) / v_plan
            break
        if dist > 60:
            break
    if not ys:
        return None
    return dict(y_min=min(ys) - A_HALF_LEN, y_max=max(ys) + A_HALF_LEN, t_in=t_in, t_out=t_out if t_out is not None else t_in + 6.0)


class FlowEntryGuard(QuickPassEntryGuard):   # 맞은편 직진 차가 지나가는 즉시 출발 + (시야가 충분하면) 간격 수용
    """v29 EntryGuard 위에 간격 수용(gap acceptance)을 더한다. 한 번 들어가기로 하면 되돌리지 않는다."""

    def __init__(self, cfg=None):
        super().__init__(dict(turn_m_s=(cfg or {}).get('turn_m_s', 4.0)))
        c = cfg or {}
        self.margin_s = c.get('entry_gap_margin_s', 1.5)        # 내가 빠져나온 뒤 맞은편 차가 도착하기까지 최소 여유
        self.before_margin_s = c.get('entry_before_margin_s', 1.0)  # 맞은편 차가 먼저 지나간 뒤 내가 들어가기까지 최소 여유
        self.decide_within_m = c.get('entry_decide_within_m', 10.0)
        self.unknown_look_m = c.get('entry_unknown_look_m', 35.0)
        self.turn_m_s = c.get('turn_m_s', 4.0)
        self.track_speed_cap_m_s = c.get('track_speed_cap_m_s',10.0)
        # 센서가 실제로 볼 수 있는 거리 안에서만 '간격 충분'을 말할 수 있음 (안 보임 ≠ 없음)
        self.sight_range_m = c.get('entry_sight_range_m', 45.0)          # v29 라이다 range 45 m
        self.sight_north_y = c.get('entry_sight_north_y', -55.0)         # v29 교차로 추적 영역 북쪽 끝
        self.assumed_oncoming_m_s = c.get('entry_assumed_oncoming_m_s', 8.33)  # 안 보이는 맞은편 차는 30 km/h 로 온다고 가정
        self.route = None
        self.route_index = 0
        self.gap_accepted = False
        self.gap_detail = None

    def gap_ok(self, ego, tracks):
        if self.route is None:
            return False, '경로 없음'
        v_plan = max(1.5, min(self.turn_m_s, (ego['speed'] + self.turn_m_s) / 2))
        win = conflict_window(self.route, self.route_index, ego, v_plan)
        if win is None:
            return False, '맞은편 차로 교차 구간 없음'
        # 내가 다 지나갈 때까지(+여유) 안 보이는 곳에서 차가 오면 닿을 수 있는 거리까지 보여야 함
        need = self.assumed_oncoming_m_s * (win['t_out'] + self.margin_s)
        far_y = win['y_min'] - need
        lane_x = (OPP_LANE[0] + OPP_LANE[1]) / 2
        sight = math.hypot(lane_x - ego['x'], far_y - ego['y'])
        if sight > self.sight_range_m or far_y < self.sight_north_y:
            return False, '센서 시야 부족: 맞은편 %.0f m 까지 봐야 하나 라이다는 %.0f m' % (win['y_min'] - far_y, self.sight_range_m)
        worst = None
        for t in tracks:
            cx = (t['lo'][0] + t['hi'][0]) / 2
            if not OPP_LANE[0] < cx < OPP_LANE[1] or not t['observed']:
                continue
            if t['lo'][1] > win['y_max']:          # 이미 교차 구간 남쪽으로 지나감
                continue
            if t['hi'][1] < win['y_min'] - self.unknown_look_m:
                continue
            inside = t['hi'][1] >= win['y_min'] and t['lo'][1] <= win['y_max']
            if t['hits'] < 5:                       # 속도는 4회 이상 관측해야 확인됨(그 전엔 0) -> 모르는 후보는 들어가지 않음
                return False, '맞은편 차로 후보 속도 미확인'
            if inside and t['vy'] <= 0.5:
                return False, '맞은편 차로 교차 구간에 정지 후보'
            if t['vy'] <= 0.5:
                continue                            # 북쪽으로 멀어지는 후보
            for k in _speed_scales(t,self.track_speed_cap_m_s):
                vy = t['vy'] * k
                arrive = 0.0 if inside else (win['y_min'] - t['hi'][1]) / vy
                leave = (win['y_max'] - t['lo'][1]) / vy
                ok = arrive > win['t_out'] + self.margin_s or leave < win['t_in'] - self.before_margin_s
                if not ok:
                    return False, '맞은편 후보 %.1f초 뒤 도착, 내 통과 %.1f초' % (arrive, win['t_out'])
                worst = arrive if worst is None else min(worst, arrive)
        self.gap_detail = dict(t_in=win['t_in'], t_out=win['t_out'], earliest_arrival_s=worst)
        return True, '맞은편 간격 충분(내 통과 %.1f초)' % win['t_out']

    def update(self, now, ego, tracks, free_speed, observation_valid=True):
        base = super().update(now, ego, tracks, free_speed, observation_valid)
        if base['allowed']:
            return base
        front_y = ego['y'] - A_HALF_LEN
        remaining = front_y - self.stop_front_y
        if remaining <= self.decide_within_m and observation_valid:
            ok, why = self.gap_ok(ego, tracks)
            if ok:
                self.allowed = True
                self.allow_at = now
                self.gap_accepted = True
                return dict(target_m_s=free_speed, allowed=True, reason='간격 수용: ' + why, approaching_ids=base['approaching_ids'])
            base['reason'] = base['reason'] + ' / ' + why
        return base


class FlowTurnGuard(ResponsiveTurnGuard):
    """좌회전 중: 평소엔 감속 우선, 오토바이가 급정거 거리 안에 들어오면 급정거, 빠져나간 걸 확인하면 재출발.

    v29 결과 기록과 맞추려고 stop_at=처음 개입(감속 또는 정지), resume_at=회전 속도 복귀.
    1. 위험 기억: 한 번 위험으로 본 후보(뒤에서 북쪽으로 오는 후보)는 A 앞범퍼보다 2.9 m 이상 북쪽으로 빠져나간 것을
       보거나, 3 초(Autoware AEB collision_keeping_sec 기본값과 같은 값) 동안 다시 안 보일 때까지 기억한다.
       안 보이는 동안은 마지막 속도로 움직였다고 보고 위치를 옮겨 쓴다.
    2. 급정거: 후보와 A 예정 차체(지금 + 2·4 m 앞) 사이 거리가 max(8 m, 후보 속도 x 1 초) 이하이면 정지.
       라이다 속도가 상한(10 m/s)에 걸린 후보는 실제로 더 빠를 수 있으므로 72 km/h(20 m/s)로 가정 -> 20 m + 여유 2 m = 22 m.
    3. 코 넣지 않기: 왼쪽 뒤 후보와 겹침이 예상되는데 어떤 감속으로도 간격이 안 남으면, 반대 차로에 들어가기 전에서 멈춘다.
    4. 같은 차로·오른쪽 뒤에서 오는 후보는 서도 피할 수 없으므로 급정거·정지 사유로 쓰지 않는다.
    """

    def __init__(self, cfg=None):
        super().__init__()
        c = cfg or {}
        self.track_speed_cap_m_s = c.get('track_speed_cap_m_s',10.0)
        self.speeds = sorted(set(c.get('turn_speeds_m_s', [3.0, 2.0, 1.2, 0.7])), reverse=True)
        self.moving_margin = c.get('turn_moving_margin_m', 0.8)
        self.static_margin = c.get('turn_static_margin_m', 0.5)
        self.stop_body_gap = c.get('turn_stop_body_gap_m', 0.7)
        self.raise_after_s = c.get('turn_raise_after_s', 0.3)
        self.rear_lane_half_m = c.get('turn_rear_lane_half_m', 0.9)   # 내 뒤에서 왼쪽으로 이 폭 안(또는 오른쪽)이면 '같은 차로 뒤차'
        self.cfg_departure_m_s=c.get('turn_rear_departure_m_s')
        self.threat_min_m_s=c.get('turn_threat_min_m_s',.5)
        self.roi_plane_x=c.get('turn_roi_x_bounds_m')
        self.roi_plane_epsilon=c.get('turn_roi_boundary_plane_m',.02)
        self.static_overlap_m = c.get('turn_static_overlap_m', 0.0)   # 정지 물체는 예정 차체와 실제로 겹칠 때만 막음
        self.stop_min_m = c.get('turn_emergency_min_m', 8.0)          # 급정거 최소 거리
        self.stop_time_s = c.get('turn_emergency_time_s', 1.0)        # 반응·제동에 드는 시간 (Autoware AEB t_response 기본 1.0 s)
        self.saturated_assume_m_s = c.get('turn_saturated_assume_m_s', 20.0)   # 상한에 걸린 후보는 72 km/h 로 가정 (v29 M 최고 71.5 km/h)
        self.saturated_stop_m = c.get('turn_saturated_stop_m', 22.0)          # 그때 급정거 거리 = 20 m/s x 1 초 + 여유 2 m
        self.keep_s = c.get('turn_threat_keep_s', 3.0)
        self.pass_ahead_m = c.get('turn_pass_ahead_m', 2.9)            # v29 재출발 기준과 같은 '앞범퍼 앞 2.9 m'
        self.inherit_s = c.get('turn_inherit_s', 1.0)                 # 새 번호가 속도를 얻는 데 걸리는 시간(회귀 0.8 s·4회 관측)보다 조금 길게
        self.preentry_yield = bool(c.get("turn_preentry_rear_yield",False))
        self.preentry_watch = None
        self.memory = {}
        self.target = None
        self.raise_since = None
        self.full_stop_at = None
        self.emergency_at = None
        self.min_target = None
        self.last_emergency = None

    def _gap(self, ego, t, route, index, v):
        return min(predicted_gap(ego, _scaled(t, k), route, index, v) for k in _speed_scales(t,self.track_speed_cap_m_s))

    @staticmethod
    def _box(t):
        return [(t['lo'][0], t['lo'][1]), (t['hi'][0], t['lo'][1]), (t['hi'][0], t['hi'][1]), (t['lo'][0], t['hi'][1])]

    def _saturated(self, t):
        return max(abs(t['vx']), abs(t['vy'])) >= .95*self.track_speed_cap_m_s

    def _stop_distance(self, t):
        """(급정거 거리, 추정 속도). 느리면 8 m, 빠르면 속도 x 1 초, 속도 상한에 걸리면 72 km/h 가정 22 m."""
        if self._saturated(t):
            assumed=max(self.saturated_assume_m_s,math.hypot(t['vx'],t['vy']))
            return max(self.stop_min_m,self.saturated_stop_m,assumed*self.stop_time_s+2.0),assumed
        v = math.hypot(t['vx'], t['vy'])
        return max(self.stop_min_m, v * self.stop_time_s), v

    def _path_bodies(self, ego, route, index):
        """지금 차체 + 예정 경로 2 m·4 m 앞 차체 (A 가 곧 들어갈 자리까지 포함해 거리를 잼)."""
        bodies = [rectangle(dict(ego, yaw=ego.get("yaw", route[min(index, len(route) - 1)]["yaw"])), (A_HALF_LEN, A_HALF_WID), margin=.1)]
        dist, last, want = 0.0, (ego['x'], ego['y']), [2.0, 4.0]
        for p in route[max(0, index):]:
            dist += math.dist(last, (p['x'], p['y']))
            last = (p['x'], p['y'])
            if want and dist >= want[0]:
                bodies.append(rectangle(p, (A_HALF_LEN, A_HALF_WID), margin=.1))
                want.pop(0)
            if not want:
                break
        return bodies

    @staticmethod
    def _center(t):
        return ((t['lo'][0] + t['hi'][0]) / 2, (t['lo'][1] + t['hi'][1]) / 2)

    def _remember(self, now, ego, live):
        """위험 기억 갱신. 돌려주는 값: 지금 판단에 쓸 위협 후보(실제 관측 + 잠깐 안 보이는 기억 + 새 번호 승계).

        - 위험 후보가 안 보이면: 마지막 속도로 움직였다고 보고 기억 위치(ghost)를 씀 (최대 keep_s).
        - 같은 자리(3 m 안)에 다른 번호 후보가 새로 잡히면: 새 번호는 아직 속도를 모르므로(속도 0)
          기억한 속도를 이어받아 위협으로 계속 봄. 새 번호가 스스로 북쪽 속도를 얻으면 그 값을 씀.
        """
        def unknown_speed(t):                             # 새로 잡혀 아직 속도 회귀(4회 관측)가 안 된 후보
            return not t['velocity_confirmed'] if 'velocity_confirmed' in t else (math.hypot(t['vx'], t['vy']) < 0.5 and t['hits'] <= 10)

        threats, live_by_id = [], {t['id']: t for t in live}
        for t in live:
            if t['vy'] < -self.threat_min_m_s:
                self.memory[t['id']] = dict(track=t, seen=now)
                threats.append(t)
        taken = {t['id'] for t in threats}
        for tid, m in list(self.memory.items()):
            t0 = m['track']
            if tid in taken:
                continue
            if tid in live_by_id:                         # 번호는 보이는데 속도가 사라짐: 승계 중일 때만 유지
                cur = live_by_id[tid]
                if m.get('inherited_at') is not None and now - m['inherited_at'] <= self.inherit_s and unknown_speed(cur):
                    threats.append(dict(cur, vx=t0['vx'], vy=t0['vy'], inherited=True))
                    taken.add(tid)
                else:
                    del self.memory[tid]
                continue
            age = now - m['seen']
            if age > self.keep_s:
                del self.memory[tid]
                continue
            dx, dy = t0['vx'] * age, t0['vy'] * age
            g = dict(t0, lo=[t0['lo'][0] + dx, t0['lo'][1] + dy], hi=[t0['hi'][0] + dx, t0['hi'][1] + dy], ghost=True, ghost_age_s=age)
            near = [t for t in live if math.dist(self._center(g), self._center(t)) < 3.0]
            if any(t['id'] in taken for t in near):
                del self.memory[tid]                      # 다른 번호로 다시 잡혔고 그 번호가 이미 위협 → 새 관측을 씀
                continue
            fresh = [t for t in near if unknown_speed(t)]
            if fresh:
                n = min(fresh, key=lambda t: math.dist(self._center(g), self._center(t)))
                del self.memory[tid]
                self.memory[n['id']] = dict(track=dict(t0, lo=n['lo'], hi=n['hi']), seen=now, inherited_at=now)
                threats.append(dict(n, vx=t0['vx'], vy=t0['vy'], inherited=True))
                taken.add(n['id'])
                continue
            threats.append(g)
        kept = []
        for t in threats:
            if t['hi'][1] < ego['y'] - A_HALF_LEN - self.pass_ahead_m:
                self.memory.pop(t['id'], None)            # A 앞범퍼보다 2.9 m 앞으로 빠져나감 -> 기억 해제
                self.passed = True
                continue
            kept.append(t)
        return kept

    def _live_tracks(self, tracks):
        live=[]
        for t in tracks:
            if t['hits']<3 or not t['observed']:continue
            # 긴급정지 뒤 위험 해소를 확인한 이후: ROI 경계에 잘린 긴 평면의 길이 변화를 이동 속도로 외삽하지 않는다.
            # 점유 상자는 그대로 검사하며, 경계 안쪽에서 폭이 관측되는 물체의 속도는 유지한다.
            if self.roi_plane_x and self.full_stop_at is not None and self.resume_at is not None and self.resume_at>=self.full_stop_at and t['hi'][1]-t['lo'][1]>2. and any(
                    abs(t['lo'][0]-edge)<self.roi_plane_epsilon and abs(t['hi'][0]-edge)<self.roi_plane_epsilon for edge in self.roi_plane_x):
                t=dict(t,vx=0.,vy=0.)
            live.append(t)
        return live

    def update(self, now, ego, tracks, route, index, free_speed):
        if ego['x'] < -6:
            self.memory.clear()
            return dict(stop=False, target_m_s=free_speed, reason='회전 구간 지남', threat_id=self.threat_id, passage_observed=self.passed)
        live = self._live_tracks(tracks)
        threats = self._remember(now, ego, live)
        threat_ids = {t['id'] for t in threats}
        others = [t for t in live if t['id'] not in threat_ids]
        cands = [free_speed] + [v for v in self.speeds if v < free_speed - 1e-6]
        chosen, why, tid = free_speed, '회전 위험 관측 없음', None
        self.last_emergency = None
        if threats:
            yaw = math.radians(route[min(index, len(route) - 1)]['yaw'])

            def rear_same(t):
                # 내 차로 바로 뒤·오른쪽 뒤 후보: 내가 서도 피할 수 없으므로(추돌) 정지 사유로 쓰지 않음
                cx, cy = (t['lo'][0] + t['hi'][0]) / 2 - ego['x'], (t['lo'][1] + t['hi'][1]) / 2 - ego['y']
                fwd = cx * math.cos(yaw) + cy * math.sin(yaw)
                lat = -cx * math.sin(yaw) + cy * math.cos(yaw)       # lat>0 은 오른쪽
                side_v=-t['vx']*math.sin(yaw)+t['vy']*math.cos(yaw)
                departure=self.cfg_departure_m_s
                departing=departure is not None and side_v < -departure
                return fwd < -A_HALF_LEN and lat > -self.rear_lane_half_m and not departing

            side = [t for t in threats if not rear_same(t)]
            bodies = self._path_bodies(ego, route, index)
            # 2. 급정거: 거리 <= max(8 m, 추정 속도 x 1 초)
            for t in side:
                d = min(polygon_distance(b, self._box(t)) for b in bodies)
                d_stop, v_est = self._stop_distance(t)
                if d <= d_stop and (self.last_emergency is None or d - d_stop < self.last_emergency['d_m'] - self.last_emergency['d_stop_m']):
                    self.last_emergency = dict(id=t['id'], d_m=d, d_stop_m=d_stop, v_est_m_s=v_est, ghost=bool(t.get('ghost')),
                                               saturated=self._saturated(t), box=self._box(t))
            if self.last_emergency is not None:
                e = self.last_emergency
                chosen, tid = 0.0, e['id']
                why = '급정거: 후보 %s 거리 %.1f m ≤ 급정거 거리 %.1f m (속도 %s%s)' % (
                    e['id'], e['d_m'], e['d_stop_m'], '상한 이상 → %.0f km/h 가정' % (e['v_est_m_s'] * 3.6) if e['saturated'] else '%.0f km/h' % (e['v_est_m_s'] * 3.6),
                    ', 잠깐 안 보여 기억 위치 사용' if e['ghost'] else '')
                if self.emergency_at is None:
                    self.emergency_at = now
            else:
                table = []                               # (속도, 위협별 최소 간격, 정지 물체 통과 여부)
                for v in cands:
                    gaps = {t['id']: self._gap(ego, t, route, index, v) for t in threats}
                    static_ok = all(predicted_clear(ego, t, route, index, v, self.static_overlap_m) for t in others)
                    table.append((v, gaps, static_ok))
                    # 속도 내림차순의 첫 통과가 원래 선택값이다.
                    # 이후 더 느린 속도는 선택/실패 원인에 쓰이지 않는다.
                    if static_ok and min(gaps.values())>=self.moving_margin:break
                chosen = next((v for v, gaps, st in table if st and min(gaps.values()) >= self.moving_margin), None)
                failing = {i for v, gaps, st in table for i, g in gaps.items() if g < self.moving_margin}
                if chosen is None and failing:
                    tid = min(failing, key=lambda i: min(gaps[i] for v, gaps, st in table))
                if chosen is None:
                    failing_t = [t for t in threats if t['id'] in failing]
                    if not any(st for v, gaps, st in table):
                        chosen, why = 0.0, '예정 경로가 다른 관측 후보(맞은편·정지 물체)와 겹침 → 정지'
                    elif all(rear_same(t) for t in failing_t):
                        ok_static = [(v, gaps) for v, gaps, st in table if st]
                        chosen = max(ok_static, key=lambda vg: (round(min(vg[1].values()), 2), vg[0]))[0]
                        why = '뒤 같은 차로 후보는 서도 피할 수 없음 → %.1f m/s 로 진행 유지' % chosen
                    else:
                        # 3. 코 넣지 않기: 반대 차로에 들어가기 전에서 멈출 수 있는 속도까지만
                        win = conflict_window(route, index, ego, 1.0)
                        d_in = win['t_in'] if win else 0.0       # v_plan 1 m/s 로 계산했으므로 = 거리(m)
                        cap = math.sqrt(2 * 2.5 * max(0.0, d_in - 0.3))
                        if cap >= 0.5:
                            chosen = min(cands[-1], cap) if cap < cands[-1] else max(v for v in cands if v <= cap)
                            chosen = min(chosen, cap)
                            why = '왼쪽 뒤 후보와 겹침 예상 → 반대 차로 앞 %.1f m 에서 멈출 속도 %.1f m/s' % (d_in, chosen)
                        else:
                            chosen, why = 0.0, '왼쪽 뒤 후보와 겹침 예상 → 반대 차로 앞에서 정지'
                elif chosen < free_speed - 1e-6:
                    why = '뒤·옆 후보와 간격이 남는 속도 %.1f m/s 로 감속' % chosen
            body = min((polygon_distance(bodies[0], self._box(t)) for t in side), default=1e9)
            if body < self.stop_body_gap and chosen > 0:
                chosen, why = 0.0, '옆 후보가 이미 가까움 → 정지'
        # 선택 보수 옵션: 후방에서 닫혀오는 후보가 있는 동안 좌회전 교차 차로에 코를 넣지 않는다.
        # actor/시험 시드/상대 예정 경로를 쓰지 않으며 현재 관측·자기 경로만 사용한다.
        if self.preentry_yield:
            win=conflict_window(route,index,ego,1.0)
            if self.preentry_watch is None and win is not None and 1.0<win['t_in']<=10.0:
                yaw0=math.radians(ego.get('yaw',route[min(index,len(route)-1)]['yaw']))
                for t in live:
                    cx,cy=self._center(t);dx,dy=cx-ego['x'],cy-ego['y']
                    fwd=dx*math.cos(yaw0)+dy*math.sin(yaw0)
                    lateral=-dx*math.sin(yaw0)+dy*math.cos(yaw0)
                    toward=t['vx']*math.cos(yaw0)+t['vy']*math.sin(yaw0)
                    if t.get('velocity_confirmed',t['hits']>=5) and fwd<-A_HALF_LEN and abs(lateral)<2.2 and toward>ego['speed']+.5 and math.hypot(dx,dy)<28.0:
                        self.preentry_watch=dict(id=t['id'],seen=now,track=t)
                        break
            watch=self.preentry_watch
            if watch is not None:
                t=next((x for x in live if x['id']==watch['id']),None)
                if t is not None:
                    watch.update(seen=now,track=t)
                passed=t is not None and t['hi'][1]<ego['y']-A_HALF_LEN-self.pass_ahead_m
                expired=now-watch['seen']>self.keep_s
                if passed or expired:
                    self.preentry_watch=None
                    if passed:self.passed=True
                else:
                    chosen,tid=0.0,watch['id']
                    why='좌회전 교차 구간 진입 전 후방 접근 후보 관측 대기'
        # 올릴 때만 0.3 초 유지 확인, 내릴 때는 바로
        if self.target is not None and chosen > self.target + 1e-6:
            if self.raise_since is None:
                self.raise_since = now
            if now - self.raise_since < self.raise_after_s:
                chosen = self.target
        else:
            self.raise_since = None
        if chosen < free_speed - 1e-6:
            if self.stop_at is None:
                self.stop_at = now
            self.blocked = True
            if tid is not None:
                self.threat_id = tid
            self.min_target = chosen if self.min_target is None else min(self.min_target, chosen)
            if chosen == 0.0 and self.full_stop_at is None:
                self.full_stop_at = now
        elif self.blocked:
            self.blocked = False
            self.resume_at = now
            self.passed = True
            why = '위험 해소(빠져나감 확인) · 회전 속도 복귀'
        self.evidence = None
        if self.last_emergency is not None and chosen == 0.0:
            e = self.last_emergency
            self.evidence = dict(body=[list(p) for p in self._path_bodies(ego, route, index)[0]], box=[list(p) for p in e['box']], arrival_s=None, gap_m=e['d_m'],
                                 basis='급정거 거리 %.1f m 안 (지금 거리 %.1f m)' % (e['d_stop_m'], e['d_m']))
        elif tid is not None and chosen < free_speed - 1e-6:
            t_lim = next((t for t in threats if t['id'] == tid), None)
            if t_lim is not None:
                faster = [v for v in cands if v > chosen + 1e-6]
                v_show = min(faster) if faster else max(chosen, 0.7)
                best = None
                for k in _speed_scales(t_lim):
                    w = []
                    g = predicted_gap(ego, _scaled(t_lim, k), route, index, v_show, w)
                    if w and (best is None or g < best['gap_m']):
                        best = dict(w[0], scale=k)
                if best is not None:
                    self.evidence = dict(body=best['body'], box=best['box'], arrival_s=best['arrival_s'], gap_m=best['gap_m'],
                                         basis='%.1f m/s 로 가면 예상 간격 %.2f m%s' % (v_show, best['gap_m'], ' (속도 상한 후보를 %.1f배로 가정)' % best['scale'] if best['scale'] > 1 else ''))
        self.target = chosen
        self.reason = why
        return dict(stop=chosen == 0.0, target_m_s=chosen, reason=why, threat_id=self.threat_id, passage_observed=self.passed,
                    emergency=self.last_emergency is not None)
