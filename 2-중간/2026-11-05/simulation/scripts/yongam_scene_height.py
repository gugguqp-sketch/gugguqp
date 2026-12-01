"""경사 맵의 실제 차로 높이에 맞춘 시각 장식. 차량 제어와 무관."""
import math
import carla


def surface(m,x,y):
    w=m.get_waypoint(carla.Location(x=x,y=y,z=0),project_to_road=True,lane_type=carla.LaneType.Driving)
    if w is None:raise RuntimeError('배경 기준 도로 높이 없음')
    return w.transform.location.z


class HeightDebug:
    def __init__(self,world):self.raw=world.debug;self.m=world.get_map()
    def point(self,p):return carla.Location(x=p.x,y=p.y,z=p.z+surface(self.m,p.x,p.y))
    def draw_line(self,a,b,*args,**kwargs):
        n=max(1,math.ceil(math.hypot(a.x-b.x,a.y-b.y)/2))
        pts=[self.point(carla.Location(x=a.x+(b.x-a.x)*i/n,y=a.y+(b.y-a.y)*i/n,z=a.z+(b.z-a.z)*i/n)) for i in range(n+1)]
        for p,q in zip(pts,pts[1:]):self.raw.draw_line(p,q,*args,**kwargs)
    def draw_point(self,p,*args,**kwargs):self.raw.draw_point(self.point(p),*args,**kwargs)
    def __getattr__(self,key):return getattr(self.raw,key)


class HeightWorld:
    def __init__(self,world):self.raw=world;self.debug=HeightDebug(world)
    def __getattr__(self,key):return getattr(self.raw,key)
