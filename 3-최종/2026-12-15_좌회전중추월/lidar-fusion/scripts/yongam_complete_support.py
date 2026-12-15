"""기존 위험 판단을 유지하는 외곽 출발·속도 제어·주차 보조. A 위치 강제 변경 없음."""
import csv
import json
import math
import time
from pathlib import Path
from minimal_drive_stop import pose
from t_junction_passage_test import steering_geometry
from turn_route_follower import RouteFollower
from yongam_extended_routes import approach_with_body_margin,chain
from yongam_parking import exit_route,ParkingSurface,outer_body_route
from yongam_routes import road_contains,rectangle
from t_junction_fixture import polygon_distance
import carla


def append_route(base,tail):
    base[-1]=tail[0];return base+tail[1:]


def expand(m,name,route,rear_x=-1.386,parallel=None,continuous_b=False,t_lane_scenario=None):
    if t_lane_scenario and name in ('A','B'):
        base=[p for p in route if p['road_id']!=4 or p['s']<78.]
        if name=='B':
            from yongam_t_lane_scenario import left_turn_route
            return append_route(base,left_turn_route(m,rear_x))
        from yongam_parallel import layout
        p=layout(dict(parallel_parking=parallel))
        return append_route(base,outer_body_route(m,start_s=78.,end_s=p['origin_s']-p['stage_u'],park=False,
            rear_x=rear_x,staging_offset=p['stage_v'],t_lane_scenario=t_lane_scenario))
    if name=='A':
        if parallel and parallel.get('enabled'):
            from yongam_parallel import layout
            p=layout(dict(parallel_parking=parallel))
            return append_route(route,outer_body_route(m,end_s=p['origin_s']-p['stage_u'],park=False,rear_x=rear_x,staging_offset=p['stage_v']))
        return append_route(route,exit_route(m,rear_x))
    if name=='B':
        base=[p for p in route if p['road_id']!=4 or p['s']<88.]
        tail=outer_body_route(m,end_s=1. if continuous_b else 35.,park=False,rear_x=rear_x)
        if continuous_b:
            from yongam_background_traffic import continuation
            tail=append_route(tail,continuation(m,rear_x))
        return base+tail
    return route


def outer_target(route,index,name,speeds=None,own_speed=0.):
    i=min(index,len(route)-1);p=route[i]
    b_turn=speeds.get('B_turn_m_s',2.6) if speeds and name=='B' and p['road_id'] in (4,207,8) else 2.6
    distance=5.
    if name=='B' and p['road_id'] in (235,7):distance=max(5.,max(0.,own_speed**2-2.6**2)/4+own_speed*.3+3.)
    if speeds and speeds.get('anticipate_curves'):
        turn=speeds.get('parking_turn_m_s',2.6) if name=='A' else b_turn;distance=max(5.,max(0.,own_speed**2-turn**2)/4+own_speed*.3+3.)
    ahead=route[i:min(i+math.ceil(distance/.25),len(route))]
    if p.get('right_lane_change'):return speeds.get('lane_change_m_s',2.6) if speeds and name=='A' else 2.6
    if speeds and 'late_straight_m_s' in speeds and name=='A' and p['road_id']==4 and 68<=p['s']<=94:return speeds.get('late_straight_m_s',speeds.get('straight_m_s',9.))
    if speeds and name=='A' and p['road_id']==4 and 8<=p['s']<68 and 'west_straight_m_s' in speeds:return speeds['west_straight_m_s']
    if p['road_id'] not in (201,202,207,8,235,7) and not(p['road_id']==4 and p['s']>94):return None
    curve=any(abs((q['yaw']-p['yaw']+180)%360-180)>5 for q in ahead)
    grade=any(abs((q['pitch']+180)%360-180)>.5 for q in ahead)
    if speeds and name=='A':
        if curve or p['road_id'] in (201,207):return speeds.get('parking_turn_m_s',2.6) if p['road_id']==8 else speeds.get('right_turn_m_s',2.6) if p['road_id']==201 else speeds.get('intersection_turn_m_s',2.6)
        if grade:return speeds.get('downhill_m_s',4.5)
        if p['road_id']==8 and p['s']>100:return speeds.get('settle_m_s',2.6)
        if p.get('parking_approach'):
            return speeds.get('parking_entry_m_s',2.5) if p['s']<speeds.get('parking_slow_s',79.) else speeds.get('parking_approach_m_s',5.)
        return speeds.get('straight_m_s',9.)
    return 2.5 if p.get('parking_approach') else 1.5 if p.get('parking') else b_turn if curve or p['road_id']==207 else 4.5 if grade else 8.5 if name=='B' else 6.5


def observed_route_risk(ego,route,index,tracks):
    horizon=ego['speed']*.35+ego['speed']**2/10+2.;distance=0.;previous=(ego['x'],ego['y'])
    for p in route[max(0,index):]:
        distance+=math.dist(previous,(p['x'],p['y']));previous=(p['x'],p['y'])
        if distance>horizon:break
        own=rectangle(p,(2.4,1.08),margin=.08)
        bounds=(min(q[0] for q in own),max(q[0] for q in own),min(q[1] for q in own),max(q[1] for q in own))
        for t in tracks:
            if t['hits']<3:continue
            lo,hi=t['lo'],t['hi']
            # 상자도8cm 이상 떨어졌으면 실제 다각형 거리가8cm 미만일 수 없다.
            if hi[0]<bounds[0]-.08 or lo[0]>bounds[1]+.08 or hi[1]<bounds[2]-.08 or lo[1]>bounds[3]+.08:continue
            poly=[(lo[0],lo[1]),(hi[0],lo[1]),(hi[0],hi[1]),(lo[0],hi[1])]
            if polygon_distance(own,poly)<.08:return t['id']
    return None


def observed_points_risk(ego,route,index,points):
    """기울어진 주차 차량 AABB의 과대 점유 대신 실제 반사점으로 저속 진행 공간 확인."""
    horizon=ego['speed']*.35+ego['speed']**2/10+2.;distance=0.;previous=(ego['x'],ego['y'])
    for p in route[max(0,index):]:
        distance+=math.dist(previous,(p['x'],p['y']));previous=(p['x'],p['y'])
        if distance>horizon:break
        a=math.radians(p['yaw']);c,s=math.cos(a),math.sin(a)
        for q in points:
            dx,dy=q[0]-p['x'],q[1]-p['y']
            if abs(dx*c+dy*s)<2.6 and abs(-dx*s+dy*c)<1.25:return '현재 반사점의 진행 공간 점유'
    return None


def intro(world,a,events,out):
    """비어 있는 출발 구간의 지도 경로 추종. A는 이후 위험 구간에서도 같은 actor다."""
    m=world.get_map();route=approach_with_body_margin(m);rows=[]
    first=world.get_snapshot().timestamp.elapsed_seconds;wall=time.monotonic();low=None
    for _ in range(40):world.tick(10)
    geo=steering_geometry(a.get_physics_control(),a.get_transform(),a.bounding_box)
    follower=RouteFollower(route,geo['wheelbase_m'],geo['rear_x_m'],geo['max_angle_deg'],lookahead=1.5)
    result=dict(status='진행 중',actor_id=a.id,absolute_start_sim_s=first,scope='빈 외곽 구간의 지도 경로 추종·충돌 검사')
    try:
        while time.monotonic()-wall<150:
            world.tick(10);now=world.get_snapshot().timestamp.elapsed_seconds-first;t=a.get_transform();v=a.get_velocity().length()
            steer,info=follower.update(t.location.x,t.location.y,math.radians(t.rotation.yaw),now)
            box=a.bounding_box;poly=rectangle(pose(t),(box.extent.x,box.extent.y),(box.location.x,box.location.y))
            if info['rear_path_error_m']>.5 or not all(road_contains(m,*q) for q in poly):raise RuntimeError('확장 출발 차체/경로 이탈')
            if not events.empty():raise RuntimeError('확장 출발 충돌 이벤트')
            i=min(follower.index,len(route)-1);ahead=route[i:i+18]
            curve=any(abs((p['yaw']-route[i]['yaw']+180)%360-180)>5 for p in ahead)
            target=min(2.6 if curve else 6.,math.sqrt(max(0.,3.*(info['remaining_m']-.25))))
            u=carla.VehicleControl(steer=steer,manual_gear_shift=True,gear=1)
            if now<5 or info['remaining_m']<.35:u.brake=1.
            elif v>target+.1:u.brake=min(.65,max(.06,.3*(v-target)))
            else:u.throttle=max(.05,min(.45,.45*(target-v)))
            if v>7.5:raise RuntimeError('확장 출발 속도 제한')
            a.apply_control(u);rows.append(dict(sim_s=now,**pose(t),speed_m_s=v,throttle=u.throttle,brake=u.brake,steer=u.steer,**info))
            yaw=math.radians(t.rotation.yaw);world.get_spectator().set_transform(carla.Transform(carla.Location(x=t.location.x-9*math.cos(yaw),y=t.location.y-9*math.sin(yaw),z=t.location.z+5),carla.Rotation(yaw=t.rotation.yaw,pitch=-23)))
            if info['remaining_m']<.35 and v<.1:
                if low is None:low=now
                if now-low>=1:
                    result.update(status='외곽 출발 완료',sim_s=now,wall_s=time.monotonic()-wall,final_pose=pose(t));return result
            else:low=None
            time.sleep(.035)
        raise RuntimeError('확장 출발 시간 초과')
    finally:
        with (out/'intro-vehicles.csv').open('x',newline='') as f:
            if rows:
                writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        (out/'intro-summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
