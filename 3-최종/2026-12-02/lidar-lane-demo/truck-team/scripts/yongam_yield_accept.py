"""양보 수락(시험 C용 판단 옵션): 맞은편 차가 자기 정지선에 서서 기다리면, 그 차가 양보해 준 것으로 보고 들어간다.

왜 필요한가
- 지금 진입 판단(FlowEntryGuard)은 맞은편 초입에 관측되는 차가 있으면 서 있어도 계속 양보한다.
  그래서 "트럭이 서서 양보해 주는" 상황(C)이 아예 생기지 않는다(트럭이 기다리다 먼저 출발).
- 사람 운전자는 보통 "맞은편 차가 서서 기다려 주면 들어간다". 이 옵션은 그 규칙을 LiDAR 관측만으로 흉내 낸다.
  일부러 '서 있는 차 뒤·옆에 가려진 것'은 따지지 않는다(그게 시험 C가 확인하려는 약점).
- 가림 확인(OcclusionEntryGate)으로 감싸면, 이 옵션이 출발을 허락해도 트럭 그림자 때문에 기다린다.

판단 입력: LiDAR 추적 결과(tracks)와 지도에서 아는 맞은편 정지선 위치뿐. 정답 좌표는 쓰지 않는다.
"""
from yongam_flow_guard import OPP_LANE


class YieldAcceptGuard:
    """inner(진입 판단)를 감싸, 맞은편 정지선에 hold_s 이상 서 있는 물체가 있고
    그보다 교차로 쪽에서 다가오는 물체가 없으면 출발을 허락한다."""

    def __init__(self, inner, north_stop_y, hold_s=1.5, still_m_s=.3, zone_back_m=3., zone_front_m=2.5,
                 moving_m_s=.5, conflict_y=None):
        self.inner = inner
        self.north_stop_y = north_stop_y        # 맞은편 정지선 y(남쪽으로 진행, 앞끝이 이 값보다 작거나 같으면 섬)
        self.hold_s, self.still_m_s = hold_s, still_m_s
        self.zone_back_m, self.zone_front_m, self.moving_m_s = zone_back_m, zone_front_m, moving_m_s
        self.conflict_y = conflict_y
        self.still_since = {}
        self.accepted = False
        self.last = None

    def __getattr__(self, name):
        return getattr(self.inner, name)

    def _in_lane(self, t):
        cx = (t['lo'][0] + t['hi'][0]) / 2
        return OPP_LANE[0] - .3 <= cx <= OPP_LANE[1] + .3

    def update(self, now, ego, tracks, free_speed, observation_valid=True):
        base = self.inner.update(now, ego, tracks, free_speed, observation_valid)
        if self.north_stop_y is None:
            return base
        if base['allowed'] or self.accepted:
            if self.accepted and not base['allowed']:
                base = dict(base, allowed=True, reason='맞은편 차 양보 수락(진행 중)')
            return base
        ys, yielders, movers = self.north_stop_y, [], []
        seen = set()
        for t in tracks:
            if not t.get('observed') or not self._in_lane(t):
                continue
            front = t['hi'][1]                                   # 남쪽(우리 쪽) 끝
            speed = (t.get('vx', 0.) ** 2 + t.get('vy', 0.) ** 2) ** .5
            if ys - self.zone_back_m <= front <= ys + self.zone_front_m and speed < self.still_m_s:
                seen.add(t['id'])
                since = self.still_since.setdefault(t['id'], now)
                if now - since >= self.hold_s:
                    yielders.append(t['id'])
            elif front > ys + self.zone_front_m and t.get('vy', 0.) > self.moving_m_s and \
                    (self.conflict_y is None or t['lo'][1] < self.conflict_y + 6.):
                movers.append(t['id'])                           # 정지선을 넘어 다가오는 물체(교차로 안)
        for k in list(self.still_since):
            if k not in seen:
                del self.still_since[k]
        self.last = dict(sim_s=now, yielders=yielders, movers=movers)
        if yielders and not movers:
            self.accepted = True
            return dict(base, allowed=True, reason='맞은편 차가 정지선에 서서 양보 → 진입(양보 수락, 가려진 곳은 안 봄)',
                        yield_accept=self.last)
        return base
