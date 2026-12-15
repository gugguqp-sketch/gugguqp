"""용암 후보 맵의 지정 연결로만 사용하는 경로. 기존 Town 좌표를 사용하지 않는다."""
import math
from functools import lru_cache
import xml.etree.ElementTree as ET
import carla
from minimal_drive_stop import pose
from validated_road_surface import boundary_contains,lane_strip_contains

SPECS={'A':(1,1,102,4,-1,50.),'B':(3,1,107,4,-2,50.),'C':(3,1,105,1,-1,24.)}


@lru_cache(maxsize=1)
def lane_endpoints(m):
    points=[]
    for road in ET.fromstring(m.to_opendrive()).findall('road'):
        length=float(road.get('length'));rid=int(road.get('id'))
        for lane in road.findall('.//lane'):
            if lane.get('type')!='driving':continue
            for s in (1e-5,length-1e-5):
                w=m.get_waypoint_xodr(rid,int(lane.get('id')),s)
                if w is not None:points.append(w)
    return points


@lru_cache(maxsize=4)
def continuous_straight_strips(m,include_opposing=False):
    """같은 방향의 인접 차로는 하나의 주행영역. 중앙선/바깥 경계는 축소 유지."""
    strips=[]
    for road in ET.fromstring(m.to_opendrive()).findall('road'):
        rid=int(road.get('id'))
        if rid not in range(1,9):continue
        groups=((-1,-2),(1,2)) if rid in (2,4) else ((-1,1),) if include_opposing else ((-1,),(1,))
        for geometry in road.findall('./planView/geometry'):
            if geometry.find('line') is None:continue
            start=float(geometry.get('s'));length=float(geometry.get('length'))
            if length<.001:continue
            for lanes in groups:
                a=m.get_waypoint_xodr(rid,lanes[0],start+1e-5)
                b=m.get_waypoint_xodr(rid,lanes[0],start+min(1.,length-1e-5))
                q=m.get_waypoint_xodr(rid,lanes[-1],start+1e-5)
                if any(w is None for w in (a,b,q)):continue
                origin=a.transform.location;dx=b.transform.location.x-origin.x;dy=b.transform.location.y-origin.y
                norm=math.hypot(dx,dy);ux,uy=dx/norm,dy/norm
                offset=-(q.transform.location.x-origin.x)*uy+(q.transform.location.y-origin.y)*ux
                lo=min(-a.lane_width/2,offset-q.lane_width/2)+.002
                hi=max(a.lane_width/2,offset+q.lane_width/2)-.002
                strips.append((origin.x-ux*1e-5,origin.y-uy*1e-5,ux,uy,length,lo,hi))

    return strips


def road_contains(m,x,y):
    for ox,oy,ux,uy,length,lo,hi in continuous_straight_strips(m):
        along=(x-ox)*ux+(y-oy)*uy;lateral=-(x-ox)*uy+(y-oy)*ux
        if 0<=along<=length and lo<=lateral<=hi:return True
    if boundary_contains(m,x,y):return True
    # 등간격 샘플이 연결로 마지막 수 mm를 빠뜨리는 경우 실제 끝점에서 재검사.
    # 기존 반폭2mm 축소·포함 기준은 유지하며 도로를 확장하지 않는다.
    return any(math.hypot(x-w.transform.location.x,y-w.transform.location.y)<w.lane_width/2+.5
               and lane_strip_contains(m,w,x,y) for w in lane_endpoints(m))


def straight_lane_axis(road_map, x, y):
    """직선 일반 차로에서만 표시용 차로 방향과 중심을 제공한다."""
    waypoint = road_map.get_waypoint(carla.Location(x, y, .1), project_to_road=False,
                                     lane_type=carla.LaneType.Driving)
    if waypoint is None or waypoint.is_junction or waypoint.road_id not in (1, 2, 3, 4):
        return None
    transform = waypoint.transform
    return transform.rotation.yaw, transform.location.x, transform.location.y


def build_route(m,name,start_s=20.,step=.5,end_s_override=None):
    incoming,lane,connector,outgoing,outlane,end_s=SPECS[name]
    if end_s_override is not None:
        end_s=float(end_s_override)
        if not math.isfinite(end_s) or end_s<=0 or m.get_waypoint_xodr(outgoing,outlane,end_s) is None:raise ValueError('종료 차로 위치 오류')
    current=m.get_waypoint_xodr(incoming,lane,start_s)
    if current is None:raise RuntimeError('초기 차로 없음')
    route=[current]
    for _ in range(600):
        if current.road_id==outgoing and current.lane_id==outlane and current.s>=end_s:break
        choices=[w for w in current.next(step) if
                 (w.road_id==incoming and w.lane_id==lane) or
                 w.road_id==connector or
                 (w.road_id==outgoing and w.lane_id==outlane)]
        if len(choices)!=1:raise RuntimeError(f'{name} 경로 분기 {[(w.road_id,w.lane_id) for w in choices]}')
        current=choices[0];route.append(current)
    else:raise RuntimeError('경로 길이 제한')
    if connector not in {w.road_id for w in route}:raise RuntimeError('지정 연결로 누락')
    points=[dict(pose(w.transform),road_id=w.road_id,lane_id=w.lane_id,s=w.s,lane_width=w.lane_width) for w in route]
    gaps=[math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(points,points[1:])]
    if max(gaps)>.8:raise RuntimeError('경로 틈 초과')
    return points


def build_cutin_route(m,start_s=31.2,end_s=76.,merge_start=9.,merge_end=21.):
    """107 일반 우회전 뒤 바깥→안쪽 연속 경로. 차량 이동 자체는 물리 제어기로 수행."""
    if not 0<merge_start<merge_end<end_s:raise ValueError('차로 변경 구간 오류')
    route=build_route(m,'B',start_s,end_s_override=end_s)
    for p in route:
        if p['road_id']!=4:continue
        inner=m.get_waypoint_xodr(4,-1,p['s']).transform.location
        t=max(0.,min(1.,(p['s']-merge_start)/(merge_end-merge_start)))
        blend=10*t**3-15*t**4+6*t**5
        delta=inner.y-p['y'];p['y']+=delta*blend
        slope=delta*30*t*t*(1-t)*(1-t)/(merge_end-merge_start)
        p['yaw']=math.degrees(math.atan2(slope,-1.))
        if t>=.5:p['lane_id']=-1
    return route


def rectangle(p,extent,offset=(0,0),margin=0):
    yaw=math.radians(p['yaw']);c,s=math.cos(yaw),math.sin(yaw)
    ex,ey=extent[0]+margin,extent[1]+margin
    return [(p['x']+(x+offset[0])*c-(y+offset[1])*s,
             p['y']+(x+offset[0])*s+(y+offset[1])*c) for x,y in [(-ex,-ey),(ex,-ey),(ex,ey),(-ex,ey)]]


def paved_contains_for_overtaker(m,x,y):
    """M의 중앙선 추월은 교통 위반 시험. 실제 포장 경계는 유지, 방향 준수와 구분."""
    for ox,oy,ux,uy,length,lo,hi in continuous_straight_strips(m,True):
        along=(x-ox)*ux+(y-oy)*uy;lateral=-(x-ox)*uy+(y-oy)*ux
        if 0<=along<=length and lo<=lateral<=hi:return True
    return road_contains(m,x,y)
