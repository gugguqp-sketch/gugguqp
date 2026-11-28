"""가려진 구역(LiDAR 그림자) 계산과 '보이지 않으면 없는 것이 아니다' 진입 조건.

입력은 자기 LiDAR 반사점(지도 좌표, 높이 0.3~2.3 m만), 자기 상태, 지도 경로뿐이다.
상대 actor 위치·정답 정보는 쓰지 않는다. 설정 'occlusion_entry'를 켤 때만 사용한다.

그림자 계산: 센서 위치에서 본 방위각을 bin_deg 간격으로 나누고, 각 방향에서 처음 부딪힌
물체까지 거리를 '보이는 거리'로 둔다. 반사점이 없는 방향은 센서 최대 거리까지 보인다고 본다.
그보다 먼 곳은 레이저가 닿지 않은 곳(그림자)이다.
"""
import math

from yongam_flow_guard import conflict_window, OPP_LANE, A_HALF_LEN


def visibility_ranges(sensor_xy, points, max_range_m, bin_deg=1.0, min_range_m=1.0):
    """방위각 칸별로 처음 부딪힌 거리. 반환: (칸 수, {칸: 거리})."""
    bins = int(round(360. / bin_deg))
    ranges = {}
    sx, sy = sensor_xy
    for p in points:
        dx, dy = p[0] - sx, p[1] - sy
        r = math.hypot(dx, dy)
        if r < min_range_m or r > max_range_m:
            continue
        b = int(math.degrees(math.atan2(dy, dx)) % 360. / bin_deg) % bins
        if r < ranges.get(b, 1e9):
            ranges[b] = r
    return bins, ranges


def visible(sensor_xy, xy, max_range_m, bins, ranges, bin_deg=1.0, margin_m=0.5):
    """지점 xy가 센서에서 보이는가. 이웃 칸까지 보수적으로 본다(칸 경계에 걸친 물체 대비)."""
    dx, dy = xy[0] - sensor_xy[0], xy[1] - sensor_xy[1]
    r = math.hypot(dx, dy)
    if r > max_range_m:
        return False
    b = int(math.degrees(math.atan2(dy, dx)) % 360. / bin_deg) % bins
    first_hit = min(ranges.get((b + k) % bins, 1e9) for k in (-1, 0, 1))
    return r <= first_hit - margin_m


def lane_check_points(win, need_m, lane_x=None, offsets=(-0.8, 0.0, 0.8), step_m=1.0):
    """맞은편 차로에서 직접 보고 확인해야 할 지점들. 교차 구간 북쪽 끝(y_min)에서
    북쪽(-y)으로 need_m까지, 차로 중심과 좌우 offsets 줄."""
    lane_x = (OPP_LANE[0] + OPP_LANE[1]) / 2 if lane_x is None else lane_x
    n = max(1, int(math.ceil(need_m / step_m)))
    out = []
    for i in range(n + 1):
        y = win['y_min'] - i * step_m
        for o in offsets:
            out.append((lane_x + o, y, i * step_m))
    return out


def check_stretch(sensor_xy, points, win, need_m, max_range_m, bin_deg=1.0, margin_m=0.5,
                  offsets=(-0.8, 0.0, 0.8), step_m=1.0):
    """확인 구간 판정. 반환 dict: clear(전부 보임), hidden_m(안 보이는 길이), first_hidden_m(교차 구간에서
    가장 가까운 안 보이는 지점까지 거리), need_m."""
    bins, ranges = visibility_ranges(sensor_xy, points, max_range_m, bin_deg)
    hidden_d = set()
    for x, y, d in lane_check_points(win, need_m, offsets=offsets, step_m=step_m):
        if not visible(sensor_xy, (x, y), max_range_m, bins, ranges, bin_deg, margin_m):
            hidden_d.add(d)
    hidden = sorted(hidden_d)
    return dict(clear=not hidden, hidden_m=len(hidden) * step_m,
                first_hidden_m=hidden[0] if hidden else None, need_m=need_m)


class OcclusionEntryGate:
    """기존 진입 판단(EntryGuard 계열)을 감싼다. 기존 판단이 '출발 가능'이라고 해도
    맞은편 차로 확인 구간이 모두 보이고 그 안에 물체가 없는 상태가 hold_s 동안 이어져야 출발한다.

    cfg 키(기본값):
      assumed_m_s 16.7   안 보이는 곳에서 올 수 있다고 가정하는 속도(60 km/h)
      margin_s 1.5       내가 교차 구간을 빠져나온 뒤 여유
      hold_s 0.3         '보임+비어 있음' 유지 시간
      max_range_m 45     LiDAR 측정 거리
      bin_deg 1.0        그림자 계산 방위각 칸
      commit_past_m 0.5  앞 범퍼가 정지선을 이만큼 넘었으면 이미 진입한 것으로 보고 막지 않음
    """

    def __init__(self, inner, cfg=None):
        c = cfg or {}
        self.inner = inner
        self.assumed_m_s = c.get('assumed_m_s', 16.7)
        self.margin_s = c.get('margin_s', 1.5)
        self.hold_s = c.get('hold_s', 0.3)
        self.max_range_m = c.get('max_range_m', 45.0)
        self.bin_deg = c.get('bin_deg', 1.0)
        self.commit_past_m = c.get('commit_past_m', 0.5)
        self.turn_m_s = c.get('turn_m_s', getattr(inner, 'turn_m_s', 4.0))
        # True: 필요한 확인 거리가 LiDAR 거리보다 길면 LiDAR로 볼 수 있는 곳까지만 확인(그 너머는 한계로 기록)
        # False(엄격): 필요한 거리 전부를 직접 못 보면 출발하지 않음
        self.cap_to_range = c.get('cap_to_range', False)
        self.unconfirmed_hits = c.get('unconfirmed_hits', 5)
        self.sensor_xy = None
        self.points = []
        self.scan_time = None
        self.clear_since = None
        self.released = False
        self.release_at = None
        self.last = None            # 마지막 판정(기록용)
        self.history = []           # (시각, clear, hidden_m, need_m)

    # 기존 진입 판단과 같은 이름의 속성은 안쪽 객체로 넘긴다(기록 코드 호환).
    def __getattr__(self, name):
        return getattr(self.inner, name)

    def set_scan(self, timestamp, sensor_xy, points):
        self.scan_time, self.sensor_xy, self.points = timestamp, sensor_xy, points

    def _stop_cap(self, ego, free_speed):
        front_y = ego['y'] - A_HALF_LEN
        remaining = front_y - self.inner.stop_front_y
        cap = math.sqrt(max(0., 2 * 1.8 * remaining))
        if remaining < .15:
            cap = 0.
        return min(free_speed, cap), remaining

    def _checkable_m(self, win, lane_x=None):
        """교차 구간 북쪽 끝에서 북쪽으로, 모든 확인 줄이 LiDAR 거리(-1 m) 안에 드는 최대 길이."""
        lane_x = (OPP_LANE[0] + OPP_LANE[1]) / 2 if lane_x is None else lane_x
        sx, sy = self.sensor_xy
        dx = max(abs(lane_x + o - sx) for o in (-0.8, 0.0, 0.8))
        r = self.max_range_m - 1.0
        if r <= dx:
            return 0.
        return max(0., math.sqrt(r * r - dx * dx) - (sy - win['y_min']))

    def _objects_in_stretch(self, tracks, win, need_m, t_out=None):
        """확인 구간 안의 물체 중 '아직 속도를 모르거나, 내가 빠져나가기 전에 올 수 있는' 것.
        속도가 확인됐고 충분히 늦게 오는(또는 서 있는 먼) 물체는 막지 않는다."""
        y_far = win['y_min'] - need_m
        found = []
        for t in tracks:
            if not t.get('observed', True) or t['hits'] < 2:
                continue
            if t['hi'][0] < OPP_LANE[0] or t['lo'][0] > OPP_LANE[1]:
                continue
            if t['hi'][1] < y_far or t['lo'][1] > win['y_max']:
                continue
            if t['lo'][1] > win['y_max'] - .5 and t.get('vy', 0.) > .5:
                continue                       # 이미 교차 구간을 지나 멀어지는 중
            if t_out is not None and t['hits'] >= self.unconfirmed_hits and t.get('velocity_confirmed', True) \
                    and t['hi'][1] < win['y_min']:
                vy = max(t.get('vy', 0.), 0.)
                arrive = (win['y_min'] - t['hi'][1]) / vy if vy > .5 else 1e9
                if arrive > t_out + self.margin_s:
                    continue                   # 보이고, 속도도 알고, 내가 빠져나간 뒤에 옴
            found.append(t['id'])
        return found

    def update(self, now, ego, tracks, free_speed, observation_valid=True):
        base = self.inner.update(now, ego, tracks, free_speed, observation_valid)
        if self.released or not base['allowed']:
            return base
        cap, remaining = self._stop_cap(ego, free_speed)
        if remaining < -self.commit_past_m:     # 이미 정지선을 넘어 들어간 경우: 되돌리지 않음
            self.released, self.release_at = True, now
            base['occlusion'] = dict(skipped='이미 진입')
            return base
        route = getattr(self.inner, 'route', None)
        if route is None or self.sensor_xy is None:
            return dict(base, allowed=False, target_m_s=cap, reason='가림 확인: 경로·LiDAR 대기')
        v_plan = max(1.5, min(self.turn_m_s, (ego['speed'] + self.turn_m_s) / 2))
        win = conflict_window(route, getattr(self.inner, 'route_index', 0), ego, v_plan)
        if win is None:
            self.released, self.release_at = True, now
            return base
        need_ideal = self.assumed_m_s * (win['t_out'] + self.margin_s)
        need = min(need_ideal, self._checkable_m(win)) if self.cap_to_range else need_ideal
        st = check_stretch(self.sensor_xy, self.points, win, need, self.max_range_m, self.bin_deg)
        objs = self._objects_in_stretch(tracks, win, need, win['t_out'])
        ok = st['clear'] and not objs and observation_valid
        self.last = dict(st, objects=objs, t_out=win['t_out'], sim_s=now, need_ideal_m=need_ideal,
                         unchecked_beyond_m=max(0., need_ideal - need))
        self.history.append((now, ok, st['hidden_m'], need))
        if ok:
            if self.clear_since is None:
                self.clear_since = now
            if now - self.clear_since >= self.hold_s:
                self.released, self.release_at = True, now
                extra = ' (필요 %.0f m 중 LiDAR 한계로 %.0f m 미확인)' % (need_ideal, need_ideal - need) if need < need_ideal - 1e-6 else ''
                return dict(base, reason=base['reason'] + ' + 맞은편 %.0f m 직접 확인' % need + extra, occlusion=self.last)
        else:
            self.clear_since = None
        if objs:
            why = '맞은편 확인 구간에 물체'
        elif st['first_hidden_m'] is not None and need_ideal > self.max_range_m and not self.cap_to_range:
            why = '확인 필요 %.0f m > LiDAR %.0f m' % (need, self.max_range_m)
        elif not st['clear']:
            why = '가려진 구역 %.0f m (교차 구간에서 %.0f m 지점부터)' % (st['hidden_m'], st['first_hidden_m'])
        else:
            why = '보임 확인 유지 중'
        return dict(base, allowed=False, target_m_s=cap, reason='가림 확인 대기: ' + why, occlusion=self.last)
