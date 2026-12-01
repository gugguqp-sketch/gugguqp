"""임의 평면 경로의 앞보기 조향. 서버 호출 없이 차량별 인스턴스로 사용."""
from bisect import bisect_left
import math


class RouteFollower:
    def __init__(self, points, wheelbase=3.0046486203, rear_x=-1.386,
                 max_angle_deg=70, lookahead=2.,steer_limit=.7,steer_rate=.5):
        if len(points)<3 or wheelbase<=0 or lookahead<=0 or not 0<steer_limit<=1 or steer_rate<=0:
            raise ValueError('경로 또는 차축 입력 오류')
        self.points=[]
        self.arc=[0.]
        self.wheelbase,self.rear_x=wheelbase,rear_x
        self.max_angle=math.radians(max_angle_deg)
        self.lookahead=lookahead
        self.steer_limit,self.steer_rate=steer_limit,steer_rate
        for p in points:
            if not all(math.isfinite(p[k]) for k in ['x','y','yaw']):
                raise ValueError('유한하지 않은 경로')
            a=math.radians(p['yaw'])
            q=(p['x']+rear_x*math.cos(a),p['y']+rear_x*math.sin(a))
            if self.points:
                d=math.dist(q,self.points[-1])
                if d<1e-8: continue
                self.arc.append(self.arc[-1]+d)
            self.points.append(q)
        self.index=0
        self.last_time=None
        self.last_steer=0.

    def update(self,x,y,yaw,now,steering_scale=1.):
        if not all(math.isfinite(v) for v in [x,y,yaw,now,steering_scale]) or steering_scale<=0:
            raise ValueError('조향 입력 오류')
        if self.last_time is not None and now<=self.last_time:
            raise ValueError('시간 역행/중복')
        rear=(x+self.rear_x*math.cos(yaw),y+self.rear_x*math.sin(yaw))
        best=None
        for i in range(max(0,self.index-8),min(len(self.points)-1,self.index+50)):
            a,b=self.points[i:i+2]
            dx,dy=b[0]-a[0],b[1]-a[1]
            t=max(0.,min(1.,((rear[0]-a[0])*dx+(rear[1]-a[1])*dy)/(dx*dx+dy*dy)))
            q=(a[0]+t*dx,a[1]+t*dy)
            item=(math.dist(rear,q),i,self.arc[i]+t*(self.arc[i+1]-self.arc[i]))
            if best is None or item<best: best=item
        error,self.index,progress=best
        if error>1: raise ValueError('뒤 차축 경로 오차1m 초과')
        target_arc=min(self.arc[-1],progress+self.lookahead)
        j=max(1,bisect_left(self.arc,target_arc))
        t=(target_arc-self.arc[j-1])/(self.arc[j]-self.arc[j-1])
        a,b=self.points[j-1:j+1]
        dx,dy=a[0]+t*(b[0]-a[0])-rear[0],a[1]+t*(b[1]-a[1])-rear[1]
        lateral=-math.sin(yaw)*dx+math.cos(yaw)*dy
        angle=math.atan2(2*self.wheelbase*lateral,max(1e-6,dx*dx+dy*dy))
        wanted=max(-self.steer_limit,min(self.steer_limit,angle/self.max_angle/steering_scale))
        dt=0 if self.last_time is None else now-self.last_time
        steer=max(self.last_steer-self.steer_rate*dt,min(self.last_steer+self.steer_rate*dt,wanted))
        self.last_time,self.last_steer=now,steer
        return steer,dict(rear_path_error_m=error,path_progress_m=progress,
                          remaining_m=self.arc[-1]-progress)
