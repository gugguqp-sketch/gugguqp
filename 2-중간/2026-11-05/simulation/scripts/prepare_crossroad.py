"""설치 도로 데이터에서 직진 두 경로와 정지/통과 경계를 저장한다. 서버 호출 없음."""
import carla,math,json,argparse
from pathlib import Path
from search_turn_encounter_layout import contained

def prepare(output):
    m=carla.Map('Town05',Path('carla-0.9.15/CarlaUE4/Content/Carla/Maps/OpenDrive/Town05.xodr').read_text())
    j=next(a.get_junction() for a,b in m.get_topology() if a.is_junction and a.junction_id==562)
    d={'map':'Town05_Opt','junction_id':562,'paths':{},'limits':{},'road_description':'각 방향2개 차로의 동폭 도로 교차; 왕복2차로 아님','center':{'x':j.bounding_box.location.x,'y':j.bounding_box.location.y}}
    for n,rid,lane in [('A',607,1),('B',694,1)]:
        a,b=next((a,b) for a,b in j.get_waypoints(carla.LaneType.Driving) if a.road_id==rid and a.lane_id==lane)
        w=a.previous(12)[0]; pts=[];arc=0.;entry=None;exit_s=None;prev=None
        for _ in range(200):
            t=w.transform;l=t.location;p={'x':l.x,'y':l.y,'z':l.z,'yaw':t.rotation.yaw}
            if prev:arc+=math.hypot(p['x']-prev['x'],p['y']-prev['y'])
            pts.append(p);prev=p
            if w.is_junction and w.junction_id==562:
                if w.road_id!=rid:raise RuntimeError('직진 연결 도로 불일치')
                if entry is None:entry=arc
            if entry is not None and not w.is_junction and exit_s is None:exit_s=arc
            if exit_s is not None and arc>=exit_s+9:break
            nxt=w.next(.5)
            if not nxt:raise RuntimeError('경로 끝')
            intended=[q for q in nxt if q.road_id==rid and q.lane_id==lane]
            w=(intended or sorted(nxt,key=lambda q:abs((q.transform.rotation.yaw-t.rotation.yaw+180)%360-180)))[0]
        else:raise RuntimeError('경로 한도')
        if any(abs((p['yaw']-pts[0]['yaw']+180)%360-180)>3 for p in pts):raise RuntimeError('직진 경로가 아님')
        if any(not contained(m,p,dense=True) for p in pts):raise RuntimeError('도로 여유 검사 미달')
        d['paths'][n]=pts;d['limits'][n]={'entry':entry,'exit':exit_s,'stop':entry-6.,'clear':exit_s+3.,'finish':arc-.8}
    with output.open('x') as f:json.dump(d,f,indent=2)
    print(json.dumps(d['limits'],indent=2))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);prepare(p.parse_args().output)
