"""확장 차체 여유를 유지하며 운동 모델로 회전 경로를 재선정한다."""
import hashlib
import itertools
import json
import math
import tempfile
from pathlib import Path

import carla
from check_turn_encounter_geometry import footprint, pose
from search_turn_encounter_layout import contained, shifted, smooth
from t_junction_fixture import polygon_distance
from turn_route_follower import RouteFollower

ROOT=Path(__file__).resolve().parents[1]


def model(m,points,parked,dt=.02,speed=.6,lookahead=2.,coarse=False):
    f=RouteFollower(points,lookahead=lookahead)
    yaw=math.radians(points[0]['yaw'])
    rx=points[0]['x']+f.rear_x*math.cos(yaw)
    ry=points[0]['y']+f.rear_x*math.sin(yaw)
    stats=dict(max_rear_path_error_m=0.,min_parked_gap_m=1e9,
               expanded_body_lane_query_failures=0,checked_poses=0,endpoint_reached=False)
    trajectory=[]
    period=max(1,round(.1/dt))
    for step in range(math.ceil(160/dt)):
        x=rx-f.rear_x*math.cos(yaw);y=ry-f.rear_x*math.sin(yaw)
        steer,info=f.update(x,y,yaw,step*dt)
        stats['max_rear_path_error_m']=max(stats['max_rear_path_error_m'],info['rear_path_error_m'])
        p=dict(x=x,y=y,yaw=math.degrees(yaw))
        if step%period==0 or info['remaining_m']<=.1:
            stats['checked_poses']+=1
            stats['min_parked_gap_m']=min(stats['min_parked_gap_m'],polygon_distance(footprint(p),parked))
            if not contained(m,p,dense=not coarse):stats['expanded_body_lane_query_failures']+=1
            trajectory.append(dict(p,simulation_s=step*dt,steer=steer,**info))
        if info['remaining_m']<=.1:
            stats['endpoint_reached']=True;break
        rx+=speed*dt*math.cos(yaw);ry+=speed*dt*math.sin(yaw)
        yaw+=speed*dt/f.wheelbase*math.tan(steer*f.max_angle)
    stats['pass']=stats['endpoint_reached'] and stats['expanded_body_lane_query_failures']==0 and stats['min_parked_gap_m']>=.3 and stats['max_rear_path_error_m']<=.25
    return stats,trajectory


def offset_b(base,offset):
    out=[];arc=0.
    for i,p in enumerate(base):
        if i:arc+=math.hypot(p['x']-base[i-1]['x'],p['y']-base[i-1]['y'])
        d=offset*smooth((arc-4)/10)*(1-smooth((arc-38)/12))
        a=math.radians(p['yaw'])
        out.append(dict(x=p['x']-d*math.sin(a),y=p['y']+d*math.cos(a)))
    for i,p in enumerate(out):
        a,b=out[max(0,i-1)],out[min(len(out)-1,i+1)]
        p['yaw']=math.degrees(math.atan2(b['y']-a['y'],b['x']-a['x']))
    return out


def main():
    out=Path(tempfile.mkdtemp(prefix='turn-refined-',dir=ROOT/'results'))
    print('결과:',out,flush=True)
    source=ROOT/'carla-0.9.15/CarlaUE4/Content/Carla/Maps/OpenDrive/Town03.xodr'
    m=carla.Map('Town03',source.read_text())
    old=json.loads((ROOT/'results/turn-geometry-sz8fo8ne/geometry.json').read_text())
    base=old['routes']['A']['points'][:161]
    endpoint=m.get_waypoint_xodr(1059,-1,29.977293851992117)
    for i in range(1,93):
        ws=endpoint.next(i*.25)
        if len(ws)!=1 or ws[0].is_junction:raise RuntimeError('연장 경로 모호')
        base.append(pose(ws[0]))
    for i,p in enumerate(base):p['arc']=i*.25
    report=dict(scope='서버 없는 운동 모델 검사; 실제 주행 아님',map_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                criteria=dict(body_margin_m=.3,max_rear_error_m=.25,min_vehicle_gap_m=.3),
                model=dict(speed_m_s=.6,dt_s=.02,lookahead_m=2.,rear_offset_m=-1.386,wheelbase_m=3.0046486203,max_steer_deg=70),
                attempts=[],selected={})
    # 정차 차량 위치는 교차로 직후의 같은 차로 안에서만 조정한다.
    for parked_x,amp,length in itertools.product([186.,188.],[2.6,2.5,2.55],[20.,22.]):
        parked=pose(m.get_waypoint(carla.Location(x=parked_x,y=62.3)))
        if parked['road_id']!=47 or parked['lane_id']!=1:raise RuntimeError('정차 차로 불일치')
        points=shifted(base,16,36,amp,parked_x+3.5,length)
        params=dict(parked=parked,shift_begin=16,shift_end=36,amplitude=amp,return_x=parked_x+3.5,return_length=length)
        stats,_=model(m,points,footprint(parked),dt=.04,coarse=True)
        entry=dict(who='A',parameters=params,coarse=stats);report['attempts'].append(entry)
        if stats['pass']:
            stats,trajectory=model(m,points,footprint(parked));entry['full']=stats
            if stats['pass']:
                report['selected']['A']=dict(parameters=params,points=points,validation=stats)
                with (out/'A-model.json').open('x') as f:json.dump(trajectory,f,ensure_ascii=False,indent=2)
                print('A 모델 검사 통과',json.dumps(stats,ensure_ascii=False),flush=True)
                break
        print('A 후보',parked_x,amp,length,'미달',stats['expanded_body_lane_query_failures'],flush=True)
    if 'A' in report['selected']:
        parked=report['selected']['A']['parameters']['parked']
        for offset in [-.2,-.35,-.5,-.65,.2,.35]:
            points=offset_b(old['routes']['B']['points'],offset)
            stats,_=model(m,points,footprint(parked),dt=.04,coarse=True)
            entry=dict(who='B',offset=offset,coarse=stats);report['attempts'].append(entry)
            if stats['pass']:
                stats,trajectory=model(m,points,footprint(parked));entry['full']=stats
                if stats['pass']:
                    report['selected']['B']=dict(offset=offset,points=points,validation=stats)
                    with (out/'B-model.json').open('x') as f:json.dump(trajectory,f,ensure_ascii=False,indent=2)
                    print('B 모델 검사 통과',json.dumps(stats,ensure_ascii=False),flush=True)
                    break
            print('B 후보',offset,'미달',stats['expanded_body_lane_query_failures'],flush=True)
    report['status']='양쪽 모델 통과' if len(report['selected'])==2 else '모델 미달'
    with (out/'refined.json').open('x') as f:json.dump(report,f,ensure_ascii=False,indent=2)
    for name in ['refine_turn_routes.py','turn_route_follower.py','search_turn_encounter_layout.py']:
        (out/('executed_'+name)).write_bytes((ROOT/'scripts'/name).read_bytes())
    print(report['status'],flush=True)


if __name__=='__main__':main()
