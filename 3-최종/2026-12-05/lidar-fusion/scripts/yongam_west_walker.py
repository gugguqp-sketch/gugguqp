"""서쪽 도로 정차 밴 뒤 사각지대 보행자(--west-walker).

정차 차량 뒤 보행자 시연(random_pedestrian_trial west)과 같은 밴(vehicle.mercedes.sprinter)을 서쪽 도로 바깥 차로
(y = -4.95, 서쪽을 봄)에 세우고, 보행자를 밴 앞끝(서쪽 끝) 바로 앞 보도 턱 쪽에 둔다. 우리 차가 좌회전해 서쪽 도로로
들어와 다가오는 동안 LiDAR에서 보면 밴 몸체에 가려 보이지 않는 자리(사각지대)다. 보행자는 사람이 보행자 창(방향키)으로
차도에 내보냈다가 돌려보낸다.

가림 계산은 평면(2D)이다. 밴 몸체(낮은 앞 보닛은 뺌)를 가리는 상자로 보고, LiDAR(우리 차 중심)에서 보행자 원판 둘레의
모든 점으로 가는 선이 상자를 지나면 가린 것으로 본다. LiDAR 높이 2.2 m가 밴 높이(약 2.6 m)보다 낮아 보행자로 가는 선이
지붕 위로 넘어가지 않는다. 보행자 위치는 우리 차 경로·밴 크기·보닛 길이·보행자 크기를 바꿔 봐도(54가지) 우리 차가
보행자 앞 약 3~6 m 안에 들어오기 전까지 가려지도록 골랐다(기본 약 4.3 m, test_yongam_west_walker 에 같은 시험).
"""
import math

VAN_MODEL = 'vehicle.mercedes.sprinter'
VAN_CENTER_X = -30.           # 밴 중심 x (서쪽 도로 서쪽 방향 바깥 차로)
LANE_Y = -4.95                # 바깥 차로 중심 y
CURB_Y = -6.6                 # 북쪽 보도 턱
WALKER_AHEAD_M = .75          # 밴 앞끝(서쪽 끝)에서 보행자 중심까지(서쪽으로)
WALKER_Y = -6.1               # 보행자 중심 y(보도 턱에서 0.5 m 차도 쪽)
WALKER_YAW = 90.              # 차도 쪽(남쪽)을 봄. 보행자 창 방향키 ↑ = 차도로
HOOD_M = 1.               # 밴 앞 보닛(낮아서 가림에서 뺌)
WALKER_R = .35                # 보행자 원판 반지름(여유 포함)
DONE_X = -40.                 # 우리 차가 이 x 를 지나면 보행자 구간을 지난 것으로 봄
ENTER_M, RETURN_M = 1.5, .55  # 차도 쪽으로 1.5 m 나오면 진입, 처음 자리 0.55 m 안으로 돌아오면 복귀(정차 차량 뒤 보행자 시연과 같음)
EARLY_M = 10.                 # 보행자가 움직이기 전, 우리 차가 이보다 멀리(x 차이) 있을 때 LiDAR에 잡히면 사각지대가 안 된 것


def van_box(center_x, length, width, lane_y=LANE_Y, hood=HOOD_M):
    """가리는 상자 (x0, x1, y0, y1). 밴은 서쪽을 보므로 앞끝 = center_x - length/2. 앞 보닛만큼 뺌."""
    front = center_x - length / 2.
    return (front + hood, center_x + length / 2., lane_y - width / 2. + .05, lane_y + width / 2. - .05)


def walker_spot(center_x, length, ahead=WALKER_AHEAD_M, y=WALKER_Y):
    """보행자 중심 (x, y): 밴 앞끝에서 ahead m 서쪽."""
    return center_x - length / 2. - ahead, y


def segment_hits_box(s, p, box):
    """선분 s→p 가 축 정렬 상자 (x0, x1, y0, y1)를 지나는지(Liang-Barsky)."""
    x0, x1, y0, y1 = box
    dx, dy = p[0] - s[0], p[1] - s[1]
    t0, t1 = 0., 1.
    for pp, qq in ((-dx, s[0] - x0), (dx, x1 - s[0]), (-dy, s[1] - y0), (dy, y1 - s[1])):
        if abs(pp) < 1e-12:
            if qq < 0.:
                return False
            continue
        t = qq / pp
        if pp < 0.:
            t0 = max(t0, t)
        else:
            t1 = min(t1, t)
        if t0 > t1:
            return False
    return True


def hidden(sensor, walker, box, r=WALKER_R, n=16):
    """sensor(LiDAR 평면 위치)에서 walker 중심·반지름 r 원판 둘레가 모두 box 에 가리는지."""
    points = [walker] + [(walker[0] + r * math.cos(2. * math.pi * k / n), walker[1] + r * math.sin(2. * math.pi * k / n))
                         for k in range(n)]
    return all(segment_hits_box(sensor, p, box) for p in points)


def first_visible(sensors, walker, box, r=WALKER_R):
    """sensors(진행 순서의 LiDAR 위치)를 따라가며 보행자가 처음 보이는 곳. 끝까지 가리면 None."""
    for i, s in enumerate(sensors):
        if not hidden(s, walker, box, r):
            return dict(index=i, x=round(s[0], 2), y=round(s[1], 2), dx_to_walker_m=round(s[0] - walker[0], 2))
    return None


class WestWalkerEval:
    """서쪽 보행자 평가: 첫 조작, 차도 진입·복귀, LiDAR 첫 관측(움직이기 전에 멀리서 잡혔는지), 제동·재출발, 최소 간격."""

    def __init__(self, start):
        self.x0, self.y0 = start
        self.first_input_s = self.entered_s = self.returned_s = None
        self.first_seen_s = self.first_seen_ego_x = self.first_seen_dx_m = None
        self.seen_before_input = False            # 움직이기 전에 LiDAR가 잡았나(가까이 오면 밴 옆으로 보이는 것은 정상)
        self.seen_still_frames = 0                # 움직이기 전에 잡힌 칸 수
        self.seen_early_frames = 0                # 움직이기 전, 우리 차가 EARLY_M 보다 멀 때 잡힌 칸 수(0 이면 사각지대 유지)
        self.risk_s = self.brake_s = self.resume_s = None
        self.min_gap = None
        self.max_into_road_m = 0.

    def update(self, now, walker_xy, input_speed, seen, risk, brake, ego_speed, ego_x, gap):
        if input_speed > 0. and self.first_input_s is None:
            self.first_input_s = now
        into = walker_xy[1] - self.y0             # 차도 쪽(남쪽 +)으로 나온 거리
        self.max_into_road_m = max(self.max_into_road_m, into)
        if self.entered_s is None and into >= ENTER_M:
            self.entered_s = now
        if self.entered_s is not None and self.returned_s is None and into <= RETURN_M:
            self.returned_s = now
        if seen:
            if self.first_input_s is None:
                self.seen_still_frames += 1
                self.seen_before_input = True
                if ego_x - self.x0 > EARLY_M:
                    self.seen_early_frames += 1
            if self.first_seen_s is None:
                self.first_seen_s, self.first_seen_ego_x = now, round(ego_x, 2)
                self.first_seen_dx_m = round(ego_x - self.x0, 2)   # 처음 잡혔을 때 우리 차가 보행자보다 동쪽으로 떨어진 거리
        if risk and self.risk_s is None and self.first_input_s is not None:
            self.risk_s = now
        if risk and brake > .1 and self.brake_s is None and self.first_input_s is not None:
            self.brake_s = now
        if (self.brake_s is not None and self.returned_s is not None and self.resume_s is None
                and ego_speed > .5 and brake <= .1):
            self.resume_s = now
        self.min_gap = gap if self.min_gap is None else min(self.min_gap, gap)

    def summary(self):
        r = lambda v: None if v is None else round(v, 3)
        return dict(start=[round(self.x0, 3), round(self.y0, 3)], first_input_s=r(self.first_input_s),
                    entered_road_s=r(self.entered_s), returned_s=r(self.returned_s),
                    max_into_road_m=round(self.max_into_road_m, 3),
                    first_seen_s=r(self.first_seen_s), first_seen_ego_x=self.first_seen_ego_x,
                    first_seen_dx_m=self.first_seen_dx_m, seen_before_input=self.seen_before_input,
                    seen_still_frames=self.seen_still_frames, seen_early_frames=self.seen_early_frames,
                    blind_spot_held=self.seen_early_frames == 0,
                    risk_s=r(self.risk_s), brake_s=r(self.brake_s), resume_s=r(self.resume_s),
                    restart_after_return_s=None if self.resume_s is None or self.returned_s is None
                    else round(self.resume_s - self.returned_s, 3),
                    minimum_gap_m=r(self.min_gap))
