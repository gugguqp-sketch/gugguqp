"""외곽 출발·기존 위험 구간·북서쪽 도로의 실제 차로 연결 계획.

도로 높이나 차량 상태를 수정하지 않는다. 갓길 주차 경로는 별도 구현 대상이다.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import carla
from minimal_drive_stop import pose

ROOT=Path(__file__).resolve().parents[1]


def chain(m,segments,start_s,end_s,step=.5):
    """주어진 도로/차로 순서를 따라 waypoint.next로만 연속 경로 생성."""
    if step<=0:raise ValueError('경로 간격 오류')
    w=m.get_waypoint_xodr(*segments[0],start_s)
    if w is None:raise ValueError('출발 차로 없음')
    current=0;points=[]
    for _ in range(4000):
        points.append(dict(pose(w.transform),road_id=w.road_id,lane_id=w.lane_id,s=w.s,lane_width=w.lane_width))
        if current==len(segments)-1 and (w.s>=end_s if w.lane_id<0 else w.s<=end_s):break
        allowed=segments[current:current+2]
        choices=[q for q in w.next(step) if (q.road_id,q.lane_id) in allowed]
        if len(choices)!=1:raise RuntimeError('확정 경로 분기 오류: '+str([(q.road_id,q.lane_id) for q in choices]))
        w=choices[0]
        if (w.road_id,w.lane_id)!=segments[current]:current+=1
    else:raise RuntimeError('경로 생성 길이 제한')
    end=m.get_waypoint_xodr(*segments[-1],end_s)
    points[-1]=dict(pose(end.transform),road_id=end.road_id,lane_id=end.lane_id,s=end.s,lane_width=end.lane_width)
    if max(math.dist((a['x'],a['y'],a['z']),(b['x'],b['y'],b['z'])) for a,b in zip(points,points[1:]))>.8:
        raise RuntimeError('차로 연결 간격 초과')
    return points


def build(m):
    return dict(
        approach=chain(m,[(5,-1),(214,-1),(1,1)],85.,20.),
        existing_hazards=chain(m,[(1,1),(102,-1),(4,-1)],20.,88.),
        after_pedestrian=chain(m,[(4,-1),(207,-1),(8,1)],88.,65.))


def approach_with_body_margin(m,start_s=85.):
    """왼쪽 회전 중 바깥 앞 모서리 여유를 위해 같은 차로 안에서 최대20cm 안쪽 추종."""
    points=build(m)['approach'] if start_s==85. else chain(m,[(5,-1),(214,-1),(1,1)],start_s,20.)
    root=ET.fromstring(m.to_opendrive())
    incoming_length=float(root.find("road[@id='5']").get('length'))
    outgoing_length=float(root.find("road[@id='1']").get('length'))
    def blend(t):
        t=max(0.,min(1.,t));return 10*t**3-15*t**4+6*t**5
    for p in points:
        offset=0.
        if p['road_id']==5:offset=.2*blend((p['s']-incoming_length+12)/12)
        elif p['road_id']==214:offset=.2
        elif p['road_id']==1:offset=.2*(1-blend((outgoing_length-p['s']-6)/8))
        if offset:
            a=math.radians(p['yaw'])
            p['x']+=math.sin(a)*offset;p['y']-=math.cos(a)*offset
    for i in range(1,len(points)-1):
        points[i]['yaw']=math.degrees(math.atan2(points[i+1]['y']-points[i-1]['y'],points[i+1]['x']-points[i-1]['x']))
    return points


def audit(map_path,output):
    output.mkdir(parents=True,exist_ok=False)
    raw=map_path.read_text();m=carla.Map('extended-route-audit',raw);routes=build(m)
    roads=ET.fromstring(raw);road8=roads.find("road[@id='8']")
    geo=road8.findall('./planView/geometry')[-1]
    result=dict(status='차로 연결 정적 확인 완료·실제 주행 미검증',map_sha256=hashlib.sha256(raw.encode()).hexdigest(),
        routes={name:dict(points=len(route),roads=list(dict.fromkeys(p['road_id'] for p in route)),
            length_m=sum(math.dist((a['x'],a['y'],a['z']),(b['x'],b['y'],b['z'])) for a,b in zip(route,route[1:])),
            start=route[0],end=route[-1]) for name,route in routes.items()},
        downhill_candidate=dict(road=8,lane=1,travel='s 감소 방향: 북진',straight_s_start=float(geo.get('s')),straight_s_end=float(road8.get('length')),
            available_straight_m=float(geo.get('length')),height_modified=any(abs(p['z'])>.001 for p in routes['after_pedestrian'])),
        parking='도로8의 대각선 평지에 별도 주차 공간 필요. 현재 도로에는 갓길 주차 면이 정의되지 않음.')
    (output/'routes.json').write_text(json.dumps(routes,ensure_ascii=False))
    (output/'audit.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--map',type=Path,default=ROOT/'maps/yongam-sidewalk-v1/yongam_map.xodr');p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();audit(a.map,a.output)
