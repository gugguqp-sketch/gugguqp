"""흰색 진행방향 노면표시. 지도 차로/높이를 검사하고 시각 도색만 한다.

형태 참고: 도로교통법 시행규칙 별표6, 537/538(2024.11.14),
5m 길이/15cm 줄기/직진 화살촉2.2m. 실제 도로 시설 승인에 해당하지 않는다.
"""
import json
import math
from pathlib import Path
import carla

ROOT=Path(__file__).resolve().parents[1]
SOURCE='https://www.law.go.kr/flDownload.do?bylClsCd=110201&flSeq=146448457'


def polygons(kind):
    if kind not in ('straight','left','right','straight_left','straight_right'):
        raise ValueError('지원하지 않는 진행방향 표시')
    result=[]
    straight=kind.startswith('straight')
    if straight:
        result.extend([[(-2.5,-.075),(.3,-.075),(.3,.075),(-2.5,.075)],
                       [(.3,-.6),(2.5,0),(.3,.6)]])
    if kind!='straight':
        side=-1 if 'left' in kind else 1
        # 운전자 기준 좌우. 단독 회전은 전방, 겸용은 줄기 하단에서 분기.
        base=-1.6 if straight else .4
        if not straight:result.append([(-2.5,-.075),(base,-.075),(base,.075),(-2.5,.075)])
        arc=[]
        for radius,angles in ((.825,range(0,91,5)),(.675,range(90,-1,-5))):
            for deg in angles:
                angle=math.radians(deg)
                arc.append((base+radius*math.sin(angle),side*(.75-radius*math.cos(angle))))
        result.append(arc)
        u=base+.75
        result.append([(u-1.1,side*.65),(u,side*1.4),(u+1.1,side*.65)])
    return result


def scanlines(poly,step=.025):
    """다각형을 노면에 평행한 가는 선으로 채운다. 끝점/중간점의 차로도 검사한다."""
    low=min(p[0] for p in poly);high=max(p[0] for p in poly)
    n=max(1,math.ceil((high-low)/step));edges=list(zip(poly,poly[1:]+poly[:1]))
    for i in range(n):
        u=low+(high-low)*(i+.5)/n;cuts=[]
        for (a,b),(c,d) in edges:
            if min(a,c)<=u<max(a,c):cuts.append(b+(d-b)*(u-a)/(c-a))
        cuts.sort()
        for left,right in zip(cuts[::2],cuts[1::2]):yield (u,left),(u,right)


def geometry(m,spec):
    rid,lid,s=spec['road'],spec['lane'],spec['s']
    w=m.get_waypoint_xodr(rid,lid,s)
    if w is None or w.lane_type!=carla.LaneType.Driving or w.is_junction:
        raise ValueError('표시 중심은 교차로 밖 주행 차로여야 함')
    angle=math.radians(w.transform.rotation.yaw);fx,fy=math.cos(angle),math.sin(angle)
    def point(uv):
        u,v=uv;x=w.transform.location.x+u*fx-v*fy;y=w.transform.location.y+u*fy+v*fx
        p=m.get_waypoint(carla.Location(x=x,y=y,z=w.transform.location.z),False,carla.LaneType.Driving)
        if p is None or (p.road_id,p.lane_id)!=(rid,lid) or p.is_junction:
            raise ValueError('노면표시가 주행 차로 경계를 벗어남')
        # 선 두께까지 포함하여 차로 경계/중앙선과 10cm 이상 이격.
        cross=abs((x-p.transform.location.x)*(-fy)+(y-p.transform.location.y)*fx)
        if cross+.025>w.lane_width/2-.1:raise ValueError('노면표시 차로 경계 여유 부족')
        return carla.Location(x=x,y=y,z=p.transform.location.z+.045)
    lines=[]
    for poly in polygons(spec['kind']):
        for a,b in scanlines(poly):
            # 선 중간까지 검사하여 차로/보도 침범을 숨기지 않는다.
            point(((a[0]+b[0])/2,(a[1]+b[1])/2));lines.append((point(a),point(b)))
    return w,lines


def paint(world,config_path):
    cfg=json.loads(Path(config_path).read_text());raw=getattr(world,'raw',world);m=raw.get_map()
    plans=[]
    for spec in cfg['markings']:
        w,lines=geometry(m,spec);plans.append((spec,w,lines))
    # 모든 위치 검사 통과 후 그린다. 이전 표시 중복 실행은 맵 재로딩으로 초기화.
    report=dict(source=SOURCE,color='white',visual_only=True,markings=[],line_calls=0)
    for spec,w,lines in plans:
        for a,b in lines:raw.debug.draw_line(a,b,.03,carla.Color(1,1,1),0,True)
        report['line_calls']+=len(lines)
        report['markings'].append(dict(spec,center=[w.transform.location.x,w.transform.location.y,w.transform.location.z],yaw=w.transform.rotation.yaw,line_calls=len(lines)))
    return report
