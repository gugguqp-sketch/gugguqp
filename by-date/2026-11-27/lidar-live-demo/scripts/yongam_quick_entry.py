"""교차로 초입: 맞은편 직진 차가 '내 좌회전 경로'를 지나가는 즉시 출발 (설정 'entry_quick_pass' 가 있을 때만).

v29 EntryGuard 는 맞은편 차가 교차로 남쪽 경계(entry_y+1 m)를 완전히 빠져나간 뒤 0.3 초를 기다린다.
여기서는 같은 라이다 추적 후보로, 그 차의 북쪽 끝이 '내 좌회전이 맞은편 차로를 가로지르는 구간'(지도 경로로 계산)을
지나가면 0.3 초 확인 뒤 바로 출발한다. 그 뒤에 오는 맞은편 후보가 아직 그 구간으로 오고 있으면 계속 양보한다.
맞은편 후보가 내 구간에 닿기 전에 서쪽으로 꺾기 시작하면(맞은편 우회전, 예: B) 내 경로를 가로지르지 않으므로 기다리지 않는다.
(B 는 내가 들어갈 서쪽 도로 앞쪽으로 들어가므로, 출발 뒤에는 기존 앞차 따라가기 판단이 맡는다.)
판단 입력은 v29 와 같다(일반 라이다 추적 후보, 자기 위치·속도, 자기 예정 경로). 라이다 처리 값은 바꾸지 않는다.
"""
from yongam_entry_guard import EntryGuard

OPP_LANE = (-3.4, -0.6)   # v29 EntryGuard 의 맞은편 차로 범위


class QuickPassEntryGuard(EntryGuard):
    def __init__(self, cfg=None, **kw):
        super().__init__(**kw)
        c = cfg or {}
        self.pass_margin_m = c.get('pass_margin_m', 0.5)      # 후보 북쪽 끝이 교차 구간 남쪽 끝보다 이만큼 더 지나야 '지나감'
        self.clear_s = c.get('clear_s', 0.3)                 # v29 와 같은 확인 시간
        self.turn_m_s = c.get('turn_m_s', 4.0)
        self.turn_away_vx = c.get('turn_away_vx_m_s', 0.5)  # 이보다 빠르게 서쪽으로 움직이면 우회전 중으로 봄
        self.turning_away_ids = []
        self.route = None
        self.route_index = 0
        self.quick_since = None
        self.quick_passed_ids = []
        self.quick_window = None

    def update(self, now, ego, tracks, free_speed, observation_valid=True):
        base = super().update(now, ego, tracks, free_speed, observation_valid)
        if base['allowed'] or self.route is None:
            return base
        from yongam_flow_guard import conflict_window
        v_plan = max(1.5, min(self.turn_m_s, (ego['speed'] + self.turn_m_s) / 2))
        win = conflict_window(self.route, self.route_index, ego, v_plan)
        if win is None:
            return base
        self.quick_window = win
        line = win['y_max'] + self.pass_margin_m
        passed, coming = [], []
        for t in tracks:
            cx = (t['lo'][0] + t['hi'][0]) / 2
            if t['hits'] < 3 or not t['observed'] or not OPP_LANE[0] < cx < OPP_LANE[1]:
                continue
            if t['lo'][1] > line and self.origins.get(t['id'], 0.0) < 0:
                passed.append(t['id'])                       # 북쪽에서 와서 내 교차 구간을 다 지나감
            elif t['vy'] > 0.5 and t['hi'][1] > -50:
                # 내 교차 구간에 닿기 전에 서쪽으로 꺾기 시작한 후보(맞은편 우회전, 예: B)는 내 경로를 가로지르지 않음.
                # 라이다 위치·속도로만 판단: 서쪽 속도 성분이 생기고 앞 끝이 아직 구간 북쪽이면 '우회전 중'
                turning_away = t['vx'] < -self.turn_away_vx and t['hi'][1] < win['y_min']
                if turning_away:
                    self.turning_away_ids = sorted(set(self.turning_away_ids) | {t['id']})
                else:
                    coming.append(t['id'])                   # 아직 내 교차 구간으로 오는 중
        if (passed or self.quick_passed_ids) and not coming and observation_valid:
            self.quick_passed_ids = sorted(set(self.quick_passed_ids) | set(passed))
            if self.quick_since is None:
                self.quick_since = now
            if now - self.quick_since >= self.clear_s:
                self.allowed = True
                self.allow_at = now
                self.passed = True
                return dict(target_m_s=free_speed, allowed=True, approaching_ids=[],
                            reason='맞은편 직진 차가 내 좌회전 경로를 지나감 → 바로 출발')
        else:
            self.quick_since = None
        base['reason'] = base['reason'] + (' · 맞은편 후보 %s 가 아직 내 좌회전 경로로 오는 중' % ','.join(map(str, coming)) if coming else '')
        return base
