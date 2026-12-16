"""B의 주행 기준 q=100-도로s, 횡좌표=-도로n. 후진이 아닌 반대 방향 전진."""
from path_tracking_geometry import Pursuit as CurvedPursuit, clearances, curve_scale


def shape(q):
    return 2.0, 0.0


class Pursuit(CurvedPursuit):
    def __init__(self, wheelbase, rear_x, max_angle_deg, lookahead=2.0):
        super().__init__(wheelbase, rear_x, max_angle_deg, lookahead)
        self.points = [(10+i*.1+rear_x, 2.0) for i in range(801)]
        self.arc = [i*.1 for i in range(801)]
