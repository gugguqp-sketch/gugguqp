"""지도에 정의된 갓길 주차 면으로 전진 진입. 정답 상대 정보 입력 없음."""
import math
import xml.etree.ElementTree as ET
import carla
from yongam_extended_routes import chain
from yongam_routes import road_contains


def blend(t):
    t=max(0.,min(1.,t));return 10*t**3-15*t**4+6*t**5


def outer_body_route(m,start_s=88.,end_s=65.,park=True,rear_x=-1.386,inset_m=.3,staging_offset=0.,t_lane_scenario=None):
    """뒤 차축 경로에서 차체 중심을 구해 회전 점유를 일관되게 계획한다.

    rear_x는 기존 Tesla 실측값. 위치는 경로 데이터일 뿐 실제 차량 이동은 제어기로 수행.
    """
    if rear_x>=0 or not 0<=inset_m<.5:raise ValueError('뒤 차축/차체 여유 입력 오류')
    # 첫/끝 차체 중심이 기존 구간과 맞도록 뒤 차축 기준 시작/종료점을 잡는다.
    lane_change=bool(t_lane_scenario)
    points=chain(m,[(4,-2 if lane_change else -1),(201 if lane_change else 207,-1),(8,1)],start_s+rear_x,end_s-rear_x,step=.25)
    for p in points:
        d=0.;p['parking']=False;p['rear_reference_s']=p['s']
        if p['road_id']==4:
            if lane_change:
                s=p['s']-rear_x
                t=max(0.,min(1.,(s-t_lane_scenario['change_start_s'])/(t_lane_scenario['change_end_s']-t_lane_scenario['change_start_s'])))
                d=-3.3*(1-blend(t))
                d+=inset_m*blend((s-t_lane_scenario['change_end_s'])/10.)
                p['right_lane_change']=True
            else:d=inset_m*blend((p['s']-(start_s+rear_x))/12)
        elif p['road_id'] in (201,207):d=inset_m
        elif p['road_id']==8:d=inset_m*(1-blend((105-p['s'])/7))
        if park and p['road_id']==8 and p['s']<98:
            d+=3.15*blend((98-p['s'])/28);p['parking']=True
        if staging_offset and p['road_id']==8 and p['s']<98:
            d+=staging_offset*blend((98-p['s'])/16);p['parking_approach']=True
        a=math.radians(p['yaw']);p['x']-=math.sin(a)*d;p['y']+=math.cos(a)*d
    headings=[math.radians(p['yaw']) for p in points]
    for i in range(1,len(points)-1):headings[i]=math.atan2(points[i+1]['y']-points[i-1]['y'],points[i+1]['x']-points[i-1]['x'])
    for p,a in zip(points,headings):
        p['x']-=rear_x*math.cos(a);p['y']-=rear_x*math.sin(a);p['yaw']=math.degrees(a)
        w=m.get_waypoint(carla.Location(x=p['x'],y=p['y'],z=p['z']),project_to_road=True,lane_type=carla.LaneType.Driving)
        if w is None:raise RuntimeError('차체 중심의 지도 높이 확인 실패')
        p['z']=w.transform.location.z;p['pitch']=w.transform.rotation.pitch
    return points


def exit_route(m,rear_x=-1.386):return outer_body_route(m,rear_x=rear_x)


class ParkingSurface:
    def __init__(self,m):
        self.m=m;root=ET.fromstring(m.to_opendrive());self.road=root.find("road[@id='8']")
        self.lane=self.road.find("./lanes/laneSection/left/lane[@id='2'][@type='parking']")
        if self.lane is None:raise RuntimeError('지도에 주차 차로가 없음')
        self.origin=m.get_waypoint_xodr(8,1,75).transform
        a=math.radians(self.origin.rotation.yaw)
        self.forward=(math.cos(a),math.sin(a));self.right=(-math.sin(a),math.cos(a))

    def width(self,s):
        entries=[w for w in self.lane.findall('width') if float(w.get('sOffset'))<=s]
        if not entries:return 0.
        w=entries[-1];u=s-float(w.get('sOffset'));a,b,c,d=(float(w.get(k)) for k in 'abcd')
        return max(0.,a+b*u+c*u*u+d*u**3)

    def contains(self,x,y):
        if road_contains(self.m,x,y):return True
        dx,dy=x-self.origin.location.x,y-self.origin.location.y
        s=75-dx*self.forward[0]-dy*self.forward[1]
        t=1.65+dx*self.right[0]+dy*self.right[1]
        return 45<=s<=95 and .002<t<3.3+self.width(s)-.002
