"""용암 서쪽 직선의 차선 보정과 녹색 신호 출발 전 교차 흐름 검사."""
from collections import deque
import math
from statistics import median

from paint_lanes import PaintLaneDetector
from yongam_journey import TrafficFlow, returns
from yongam_lidar_follow import world_points, world_points_array


class LaneAssist:
    """직선의 두 경계가 연속으로 맞을 때에만 기준 경로에 작은 보정을 더한다."""
    def __init__(self, paint, target_y):
        self.paint = paint
        self.base = target_y
        self.detector = PaintLaneDetector(memory_s=.45)
        self.history = deque(maxlen=3)
        self.shift = self.target = 0.
        self.last = -math.inf
        self.kind = 'map'
        self.pending = []
        self.calls = 0
        self.peak = self.active = 0
        try:
            import numpy
            self.convert = world_points_array
        except ImportError:
            self.convert = world_points

    def observe(self, now, detection):
        d = detection
        if now-self.last > .22:
            self.history.clear()
        if d.get('status') == 'both' and 3.0 <= d['width_m'] <= 3.75:
            # 서쪽 직선의 월드 좌표에서 앞 5 m의 차로 중심과 기준선 차이를 비교한다.
            a,b = d['center']
            shift = a[1]+(b[1]-a[1])*5/18-self.base
            if abs(shift) <= .30 and abs(b[1]-a[1]) < .65:
                self.history.append(shift)
                self.last = now
                if len(self.history)==3 and max(self.history)-min(self.history)<.10:
                    # 작은 흔들림을 조향으로 증폭하지 않는다. 큰 차이도 한 번에 보정하지 않는다.
                    bias=median(self.history)
                    self.target=math.copysign(min(.12,max(0.,abs(bias)-.08)*.6),bias)
                    self.kind='paint'
                    return
                self.target=0.
                self.kind='map'
                return
        self.history.clear()
        if self.kind=='paint':
            self.kind='memory'

    def step(self, now, dt, gap, packet, pose):
        valid = gap>19 and abs(abs(pose.rotation.yaw)-180)<5 and packet is not None
        if valid:
            p = pose.location
            if hasattr(packet, 'snow_world'):
                raw = [(x,y,z) for x,y,z in packet.snow_world
                       if p.x-19 < x < p.x+4 and p.y-4 < y < p.y+4 and abs(z) < .09]
            else:
                raw = self.convert(packet.transform,packet.raw_data,(p.x-19,p.x+4,p.y-4,p.y+4),0.,(-.09,.09))
            self.pending.extend(raw[::2])
            self.calls += 1
            if self.calls%2==0:
                loc = packet.transform.location
                sensor = loc.x,loc.y,loc.z
                measured = self.paint.measure(self.pending,sensor)
                self.pending.clear()
                d=self.detector.update(now,measured,sensor,dict(x=p.x,y=p.y,yaw=pose.rotation.yaw))
                self.observe(now,d if measured else {})
        else:
            self.pending.clear()
            self.history.clear()
        if not valid or now-self.last>.22:
            self.target=0.
            self.kind='map'
        self.shift+=max(-.12*dt,min(.12*dt,self.target-self.shift))
        self.active+=int(self.kind=='paint')
        self.peak=max(self.peak,abs(self.shift))
        return self.shift


class CrossCheck:
    """수평 LiDAR의 교차 이동은 출발 보류만 가능하다. 자체적으로 녹색을 결정하지 않는다."""
    def __init__(self,stop):
        self.flow=TrafficFlow(stop)
        self.scans=deque(maxlen=2)
        self.last=-math.inf
        self.last_cross=-math.inf
        self.observed=0
        self.current=dict(estimate='unknown',motion=None)

    def update(self,now,packet,ground):
        if now-self.last>.26 or packet is None:
            self.scans.clear()
        self.last=now
        self.scans.append(returns(packet,ground))
        self.current=self.flow.update(now,[p for cloud in self.scans for p in cloud])
        if self.current['estimate']=='red':
            self.last_cross=now
            self.observed+=1

    def hold(self,now):
        return now-self.last_cross<.55
