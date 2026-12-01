"""좌회전 뒤 주행 속도 조정·차선까지 나온 어린이의 원래 보도 복귀 대응.

W의 차량 확인/출발은 시험 관리용 동작이며 A는 일반 라이다 후보로 제동과 복귀를
판단한다. 알려진 보행 경사로 접촉은 따로 기록하고 모든 차량/기타 충돌은 실패다.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import queue
import struct
import time
import traceback
import carla
from minimal_drive_stop import pose,destroy_and_confirm
from cross_turn_encounter_trial import settings_values
from turn_route_follower import RouteFollower
from t_junction_passage_test import steering_geometry
from t_junction_fixture import polygon_distance
from yongam_routes import build_route,build_cutin_route,rectangle,road_contains,paved_contains_for_overtaker
from yongam_motorcycle import motorcycle_route,motorcycle_geometry
from yongam_entry_guard import EntryGuard,FastTurnGuard
from carla_trial_cleanup import cleanup_owned
from yongam_pedestrian_guard import OcclusionApproach,RetreatGuard
from yongam_lidar_follow import WestLidar,speed_decision

ROOT=Path(__file__).resolve().parents[1]


def development_clear(states):
    """현재 정답 차로 위치를 이용하는 임시 개발용 통과 확인. 미래 경로는 입력하지 않음."""
    b,c=states['B'],states['C']
    return b['road']==4 and b['lane']==-2 and b['s']>12 and c['road']==1 and c['lane']==-1 and c['s']>10


def following_speed_target(gap,own_speed,leader_speed,standstill=2.,time_gap=.7):
    """시나리오 B의 저속 앞차 추종. 실제 운전의 안전거리 기준을 제안하는 함수가 아님."""
    if not all(math.isfinite(v) for v in (gap,own_speed,leader_speed)) or min(own_speed,leader_speed)<0:raise ValueError('앞차 추종 입력 오류')
    if gap<=standstill:return 0.
    return max(0.,leader_speed+.7*(gap-standstill-time_gap*own_speed))


def run(out,config_path=None):
    out.mkdir(parents=True,exist_ok=False)
    cfg={} if config_path is None else json.loads(config_path.read_text())
    profiles=cfg.get('vehicles',{n:dict(start_s=start,launch_s=launch,cruise_m_s=1.8) for n,start,launch in [('A',20,3),('B',35,4.5),('C',20,3)]})
    result=dict(status='실패',mode='sensor_control_development',sensor_based=True,west_follow_sensor_based=True,
        scope='초입 양보/M 추월/B 차로 변경/정차 차량 뒤 횡단 대응/지정 종료 구간',
        limitations='지정된 평탄 도로의 일반 라이다 후보 기반 판단. 범용 차량 분류/가림 전체/빈 교차로 통과 미검증. 어린이 시각 연출과 경로 대응 포함; 보행자 종류 분류 미구현; 경사로로 원래 보도 복귀',
        errors=[],collisions=[],cleanup={},events=[],resources=[],
        config=dict(fixed_delta_s=.05,target_speed_m_s=1.8,max_speed_m_s=cfg.get('max_speed_m_s',3),
                    min_body_gap_m=.5,max_rear_error_m=.5,wall_limit_s=240))
    result['scenario_config']=cfg;result['profiles']=profiles
    if config_path is not None:result['config_sha256']=hashlib.sha256(config_path.read_bytes()).hexdigest()
    world=None;original=None;camera=None;vehicles={};owned=[];rows=[];collision=queue.Queue();parked={};scans=queue.Queue(maxsize=128);drops=[];observations=[];images=queue.Queue(maxsize=2);saved_images=set();perception=WestLidar(roi=(-116.,-8.,-9.6,3.3));rear_perception=WestLidar(roi=(-8.,8.,-55.,50.),max_velocity=10.,merge_gap=.9);guard=FastTurnGuard();entry_guard=EntryGuard();crossing_guard=RetreatGuard();occlusion=OcclusionApproach(speed_cap=cfg.get('occlusion_speed_m_s',2.5));walker=None;walker_started=False;walker_finished=False;walker_start=None;walker_phase='WAIT';walker_look_at=None;walker_return_at=None;ramp=None;support_contacts=[];eval_scans=queue.Queue();eval_rows=[];W_returns=None;child_minimum=1e9;A_child_minimum=1e9;cross_state=dict(stop=False,passage_observed=False,reason='준비');last_cross_stop=False
    try:
        client=carla.Client('localhost',2000);client.set_timeout(10);world=client.get_world();m=world.get_map()
        expected=(ROOT/cfg.get('map_file','maps/yongam-v1/yongam_map.xodr')).read_text()
        if hashlib.sha256(m.to_opendrive().encode()).hexdigest()!=hashlib.sha256(expected.encode()).hexdigest():raise RuntimeError('새 용암 맵 확인 실패')
        actors=world.get_actors()
        if any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in actors):raise RuntimeError('기존 시험 객체 존재')
        if world.get_settings().synchronous_mode:raise RuntimeError('다른 동기식 작업 확인 필요')
        result.update(map=m.name,server=client.get_server_version(),client=client.get_client_version(),
                      actor_ids_before=sorted(a.id for a in actors),settings_before=settings_values(world),
                      xodr_sha256=hashlib.sha256(expected.encode()).hexdigest(),
                      code_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
        if result['server']!='0.9.15' or result['client']!='0.9.15':raise RuntimeError('버전 불일치')
        original=world.get_settings();camera=world.get_spectator().get_transform()
        settings=world.get_settings();settings.synchronous_mode=True;settings.fixed_delta_seconds=.05
        settings.substepping=True;settings.max_substep_delta_time=.01;settings.max_substeps=10
        world.apply_settings(settings);routes={};followers={};boxes={}
        for name,color in [('C','210,210,210'),('B','255,130,20'),('A','20,120,255'),('M','20,190,50')]:
            route=motorcycle_route(m,approach=True) if name=='M' else (build_cutin_route(m,profiles[name]['start_s'],profiles[name]['end_s'],cfg['merge_start_s'],cfg['merge_end_s']) if name=='B' else build_route(m,name,profiles[name]['start_s'],end_s_override=profiles[name].get('end_s')));routes[name]=route;p=route[0]
            bp=world.get_blueprint_library().find('vehicle.kawasaki.ninja' if name=='M' else 'vehicle.tesla.model3');bp.set_attribute('color',color);bp.set_attribute('role_name','yongam_cutin_'+name)
            tr=carla.Transform(carla.Location(x=p['x'],y=p['y'],z=p['z']+.3),carla.Rotation(yaw=p['yaw']))
            v=world.try_spawn_actor(bp,tr)
            if v is None:raise RuntimeError(name+' 생성 실패')
            owned.append((name,v));vehicles[name]=v;v.apply_control(carla.VehicleControl(brake=1))
            sensor=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=v)
            owned.append((name+'_collision',sensor))
            sensor.listen(lambda e,n=name:collision.put(dict(vehicle=n,frame=e.frame,sim_s=e.timestamp,other=e.other_actor.id,type=e.other_actor.type_id)))
        for index,p in enumerate(cfg['parked_vehicles'],1):
            name='P'+str(index);wp=m.get_waypoint_xodr(4,-2,p['s'])
            if wp is None:raise RuntimeError(name+' 정차 위치 없음')
            tr=wp.transform;tr.location.z+=.3
            bp=world.get_blueprint_library().find(p.get('model','vehicle.tesla.model3'));bp.set_attribute('color',p.get('color','95,95,95'));bp.set_attribute('role_name','yongam_cutin_'+name)
            v=world.try_spawn_actor(bp,tr)
            if v is None:raise RuntimeError(name+' 생성 실패')
            parked[name]=v;owned.append((name,v));v.apply_control(carla.VehicleControl(brake=1,hand_brake=True))
            sensor=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=v)
            owned.append((name+'_collision',sensor));sensor.listen(lambda e,n=name:collision.put(dict(vehicle=n,frame=e.frame,sim_s=e.timestamp,other=e.other_actor.id,type=e.other_actor.type_id)))
        wc=cfg['walker'];rp=m.get_waypoint_xodr(4,-2,cfg['parked_vehicles'][wc['parked_index']]['s']).transform.location
        ramp_bp=world.get_blueprint_library().find('static.prop.mesh');ramp_bp.set_attribute('mesh_path','/Game/Carla/Static/SideWalk/ParkingParts/SM_accessRamp.SM_accessRamp');ramp_bp.set_attribute('scale','1');ramp_bp.set_attribute('role_name','walker_return_ramp')
        ramp=world.spawn_actor(ramp_bp,carla.Transform(carla.Location(x=rp.x-wc['front_offset_m'],y=-6.6,z=.154),carla.Rotation(roll=3.7)));owned.append(('walker_ramp',ramp))
        if cfg['walker']['enabled']:
            wc=cfg['walker'];p=wpoint=m.get_waypoint_xodr(4,-2,cfg['parked_vehicles'][wc['parked_index']]['s']).transform.location
            bp=world.get_blueprint_library().find(wc['model'])
            if not bp.has_attribute('age') or bp.get_attribute('age').as_str()!='child':raise RuntimeError('어린이 모델 속성 불일치')
            if bp.has_attribute('is_invincible'):bp.set_attribute('is_invincible','false')
            walker=world.try_spawn_actor(bp,carla.Transform(carla.Location(x=p.x-wc['front_offset_m'],y=wc['start_y'],z=1.),carla.Rotation(yaw=90)))
            if walker is None:raise RuntimeError('W 생성 실패')
            owned.append(('W',walker));walker.apply_control(carla.WalkerControl(speed=0.))
            result['walker_model']=dict(model=walker.type_id,age=bp.get_attribute('age').as_str(),attributes=dict(walker.attributes))
            sensor=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=walker);owned.append(('W_collision',sensor))
            sensor.listen(lambda e:collision.put(dict(vehicle='W',frame=e.frame,sim_s=e.timestamp,other=e.other_actor.id,type=e.other_actor.type_id)))
            bp=world.get_blueprint_library().find('sensor.lidar.ray_cast_semantic')
            for k,value in dict(channels='32',range='45',points_per_second='64000',rotation_frequency='10',upper_fov='5',lower_fov='-35',sensor_tick='0').items():bp.set_attribute(k,value)
            eval_lidar=world.spawn_actor(bp,carla.Transform(carla.Location(z=2.2)),attach_to=vehicles['A']);owned.append(('evaluation_semantic_lidar',eval_lidar))
            eval_lidar.listen(lambda d:eval_scans.put((d.frame,d.timestamp,bytes(d.raw_data))))
        bp=world.get_blueprint_library().find('sensor.lidar.ray_cast')
        sensor_config=dict(channels='32',range='45',points_per_second='64000',rotation_frequency='10',upper_fov='5',lower_fov='-35',sensor_tick='0',noise_stddev='0',dropoff_general_rate='0.0')
        for k,value in sensor_config.items():bp.set_attribute(k,value)
        lidar=world.spawn_actor(bp,carla.Transform(carla.Location(z=2.2)),attach_to=vehicles['A']);owned.append(('A_lidar',lidar));result['lidar']=sensor_config
        def callback(d):
            try:scans.put_nowait((d.timestamp,d.transform,bytes(d.raw_data)))
            except queue.Full:drops.append(d.frame)
        lidar.listen(callback)
        # 시점은 spectator로 유지. 서버 종료 원인 분리를 위해 추가 RGB 촬영 센서는 이번에 생략.
        low=None
        for _ in range(150):
            world.tick(10);ts=world.get_snapshot().timestamp.elapsed_seconds
            if all(v.get_velocity().length()<.05 for v in vehicles.values()):
                if low is None:low=ts
                if ts-low>=1:break
            else:low=None
        else:raise RuntimeError('초기 안정화 실패')
        for name,v in vehicles.items():
            box=v.bounding_box;boxes[name]=box;geo=motorcycle_geometry(v) if name=='M' else steering_geometry(v.get_physics_control(),v.get_transform(),box)
            result.setdefault('steering_geometry',{})[name]=geo
            followers[name]=RouteFollower(routes[name],geo['wheelbase_m'],geo['rear_x_m'],geo['max_angle_deg'],lookahead=3.5 if name=='M' else 2.7 if name=='B' else 2.)
        result['routes']=routes;result['initial']={n:pose(v.get_transform()) for n,v in vehicles.items()}
        parked_anchor={n:v.get_transform() for n,v in parked.items()}
        result['parked_initial']={n:pose(t) for n,t in parked_anchor.items()}
        result['models']={n:v.type_id for n,v in vehicles.items()}
        if walker is not None:result['initial_W']=pose(walker.get_transform())
        wall=time.monotonic();first=world.get_snapshot().timestamp.elapsed_seconds
        hold=False;released=False;hold_low=None;clear_since=None;done=set();stop_low={}
        minimum=1e9;max_error=0;last_report=-20;last_resource=-2
        entry={};c_rear_clear=None;following_min=1e9;merge_active=False;merge_complete=False;merge_hold=None;last_observed=-1;decision=None;released_at=None;M_launched=False;guard_state=dict(stop=False,reason="준비",threat_id=None,passage_observed=False);last_guard_state=None
        north_line=m.get_waypoint_xodr(3,1,0).transform.location.y
        south_line=m.get_waypoint_xodr(1,-1,0).transform.location.y
        print('통합 시험: A 좌회전 시작 시 M 왼쪽 추월. A는 라이다 경로 겹침 예측으로 정지 후 회전 재개.',flush=True)
        with (out/'vehicles.csv').open('x',newline='') as f:
            writer=None
            while time.monotonic()-wall<240:
                world.tick(10);snap=world.get_snapshot();now=snap.timestamp.elapsed_seconds-first
                if now>240:raise RuntimeError('시뮬레이션 시간 제한')
                while not scans.empty():
                    ts,transform,raw=scans.get_nowait();perception.ingest(ts,transform,raw);rear_perception.ingest(ts,transform,raw)
                while not eval_scans.empty():
                    ef,et,raw=eval_scans.get_nowait();W_returns=sum(p[4]==walker.id for p in struct.iter_unpack('<ffffII',raw))
                    eval_rows.append(dict(frame=ef,sim_s=et-first,W_returns=W_returns,started=walker_started,A_distance_m=vehicles['A'].get_location().distance(walker.get_location()),W_pose=pose(walker.get_transform())))
                if drops:raise RuntimeError('라이다 처리 큐 누락')
                if perception.last_update>last_observed:
                    last_observed=perception.last_update
                    observations.append(dict(sim_s=now,sensor_s=last_observed,tracks=perception.tracks,rear_tracks=rear_perception.tracks))
                states={};infos={};polys={}
                for name,v in vehicles.items():
                    tr=v.get_transform();speed=v.get_velocity().length();w=m.get_waypoint(tr.location)
                    steer,info=followers[name].update(tr.location.x,tr.location.y,math.radians(tr.rotation.yaw),now)
                    states[name]=dict(pose=pose(tr),speed=speed,road=w.road_id,lane=w.lane_id,s=w.s,steer=steer)
                    infos[name]=info;max_error=max(max_error,info['rear_path_error_m'])
                    if info['rear_path_error_m']>.5 or speed>profiles[name].get('max_speed_m_s',result['config']['max_speed_m_s']):raise RuntimeError(name+' 경로/속도 제한 초과')
                    box=boxes[name];poly=rectangle(pose(tr),(box.extent.x,box.extent.y),(box.location.x,box.location.y));polys[name]=poly
                    points=poly+[((a[0]+b[0])/2,(a[1]+b[1])/2) for a,b in zip(poly,poly[1:]+poly[:1])]
                    contains=paved_contains_for_overtaker if name=='M' else road_contains
                    outside=[p for p in points if not contains(m,*p)]
                    if outside:raise RuntimeError(name+' 차체 주행영역 이탈 '+str(outside))
                pairs=[('A','B'),('A','C'),('B','C'),('A','M'),('B','M'),('C','M')]
                for n,v in parked.items():
                    if v.get_location().distance(parked_anchor[n].location)>.1 or v.get_velocity().length()>.1:raise RuntimeError(n+' 정차 유지 실패')
                    box=v.bounding_box;polys[n]=rectangle(pose(v.get_transform()),(box.extent.x,box.extent.y),(box.location.x,box.location.y))
                    pairs += [(name,n) for name in 'ABCM']
                child_gap=None;child_A_gap=None
                if walker is not None:
                    wb=walker.bounding_box;polys['W']=rectangle(pose(walker.get_transform()),(wb.extent.x,wb.extent.y),(wb.location.x,wb.location.y))
                    child_gap=min(polygon_distance(polys['W'],p) for n,p in polys.items() if n!='W');child_A_gap=polygon_distance(polys['W'],polys['A'])
                    child_minimum=min(child_minimum,child_gap);A_child_minimum=min(A_child_minimum,child_A_gap)
                    if child_gap<.3:raise RuntimeError('어린이 차체 간격0.3m 미달')
                gaps={a+b:polygon_distance(polys[a],polys[b]) for a,b in pairs}
                minimum=min(minimum,*gaps.values())
                if minimum<.5:raise RuntimeError('차체 간격0.5m 미달')
                while not collision.empty():
                    hit=collision.get_nowait()
                    if hit['vehicle']=='W' and ramp is not None and hit['other']==ramp.id:support_contacts.append(dict(**hit,classification='알려진 경사로 보행 접촉',W_pose=pose(walker.get_transform())))
                    else:result['collisions'].append(hit)
                if result['collisions']:raise RuntimeError('차량/기타 충돌 이벤트')
                for n in 'CB':
                    if n not in entry and states[n]['pose']['y']>=north_line:
                        entry[n]=now;result['events'].append(dict(event=n+' 중심의 북쪽 교차로 경계 진입',sim_s=now,speed_m_s=states[n]['speed']))
                        print(f'{n} 교차로 진입 {now:.2f}초 / {states[n]["speed"]:.2f}m/s',flush=True)
                if c_rear_clear is None and min(p[1] for p in polys['C'])>south_line:c_rear_clear=now
                entry_decision=entry_guard.update(now,dict(x=states['A']['pose']['x'],y=states['A']['pose']['y'],speed=states['A']['speed']),rear_perception.tracks,profiles['A']['cruise_m_s'])
                hold=not entry_decision['allowed']
                if not released and entry_decision['allowed']:
                    released=True;released_at=now
                    result['events'].append(dict(event='일반 라이다 맞은편 통과 확인·초입 출발',sim_s=now,A_pose=states['A']['pose']))
                    print(f'{now:.1f}초: 센서로 맞은편 통과 확인, 초입에서 좌회전 출발',flush=True)
                bs=states['B'];west_s=max(0.,-bs['pose']['x']-10.3)
                if bs['road']==4 and bs['speed']<.15:merge_hold=now if merge_hold is None else merge_hold
                if not merge_active and bs['road']==4 and west_s>=cfg['merge_start_s']:
                    merge_active=True;result['events'].append(dict(event='시나리오 B 연속 주행 중 차로 변경 시작',sim_s=now,A_pose=states['A']['pose'],B_pose=bs['pose']))
                    print(f'{now:.1f}초: B 정차 대기 없이 차로 변경 시작',flush=True)
                if merge_active and not merge_complete and west_s>cfg['merge_end_s'] and abs(bs['pose']['y']+1.65)<.25:
                    merge_complete=True;result['events'].append(dict(event='평가용 B 차로 변경 완료',sim_s=now));print(f'{now:.1f}초: B 차로 변경 완료',flush=True)
                if walker is not None:
                    wl=walker.get_location();wc=cfg['walker']
                    # 시험 관리: B가 출현 지점에 접근하면 시작 가능. W는 아직 보도에
                    # 있으며 실제 차체 간격은 매 프레임 별도 검사한다. A 판단과 무관.
                    if not walker_started and states['A']['pose']['x']<=wc['trigger_A_x'] and max(p[0] for p in polys['B'])<wl.x+8:
                        walker_started=True;walker_start=now;result['events'].append(dict(event='시험 관리 W 횡단 시작',sim_s=now,W_pose=pose(walker.get_transform())));print(f'{now:.1f}초: P4 뒤 어린이 횡단 시작',flush=True)
                    if walker_started and walker_phase=='WAIT':walker_phase='OUT'
                    if walker_phase=='OUT' and wl.y>=wc['turn_y']:
                        walker_phase='LOOK';walker_look_at=now
                        result['events'].append(dict(event='시험 관리 W가 A 차선에서 차량 쪽을 확인',sim_s=now,W_pose=pose(walker.get_transform()),A_distance_m=vehicles['A'].get_location().distance(wl)))
                    if walker_phase=='LOOK' and now-walker_look_at>=wc['look_s']:
                        walker_phase='RETURN';walker_return_at=now;result['events'].append(dict(event='시험 관리 W 원래 보도 쪽으로 돌아섬',sim_s=now));print(f'{now:.1f}초: 어린이가 A를 보고 원래 보도로 돌아감',flush=True)
                    if walker_phase=='RETURN' and wl.y<=wc.get('return_y',wc['start_y']):walker_phase='DONE'
                    direction=carla.Vector3D(0,1,0) if walker_phase=='OUT' else carla.Vector3D(1,0,0) if walker_phase=='LOOK' else carla.Vector3D(0,-1,0)
                    speed=wc['speed_m_s'] if walker_phase=='OUT' else wc['return_speed_m_s'] if walker_phase=='RETURN' else .25 if walker_phase=='LOOK' else 0.
                    walker.apply_control(carla.WalkerControl(direction=direction,speed=speed))
                    walker_finished=walker_phase=='DONE' and wl.z>.68 and walker.get_velocity().length()<.1
                for name,v in vehicles.items():
                    state=states[name];info=infos[name]
                    permitted=now>=profiles[name]['launch_s']
                    if name=='M':
                        overtaking=min(p[1] for p in polys['C'])>max(p[1] for p in polys['M'])+2.
                        permitted=now>=profiles[name]['launch_s']
                        if overtaking and not M_launched:
                            M_launched=True
                            my=state['pose']['y'];routes['M']=motorcycle_route(m,start_y=my,shift_start_y=my-.5,shift_end_y=my-cfg.get('M_shift_length_m',15.5))
                            geo=result['steering_geometry']['M'];followers['M']=RouteFollower(routes['M'],geo['wheelbase_m'],geo['rear_x_m'],geo['max_angle_deg'],lookahead=3.5)
                            result['M_overtake_route']=routes['M']
                            result['events'].append(dict(event='시험 관리 C 통과 후 M 추월 시작',sim_s=now,M_pose=state['pose']));print(f'{now:.1f}초: C를 보낸 뒤 M 추월 시작',flush=True)
                    # A 초입 속도는 아래 센서 판단으로 정한다.
                    final=info['remaining_m']<1.5
                    phase='완료' if name in done else '최종 제동' if final else '주행' if permitted else '대기'
                    u=carla.VehicleControl(brake=1)
                    desired=0.;following_gap=None;following_target=None;precaution_cap=None;sensor_reason='적용 구간 아님';sensor_gap=None;sensor_lead_speed=None
                    if permitted and not final and name not in done:
                        desired=min(profiles[name]['cruise_m_s'],max(.45,.7*info['remaining_m']))
                        selected=routes[name][min(followers[name].index,len(routes[name])-1)]
                        if name=='A' and 'turn_m_s' in profiles[name]:
                            if selected['road_id']==102 or (selected['road_id']==1 and selected['s']<8) or (selected['road_id']==4 and selected['s']<2):
                                desired=min(desired,profiles[name]['turn_m_s'])
                        if name=='A' and not released:
                            desired=min(desired,entry_decision['target_m_s']);sensor_reason=entry_decision['reason']
                            if desired==0.:phase='초입 센서 양보 정지'
                        if name=='B' and cfg.get('following'):
                            if selected['road_id']==107 or (selected['road_id']==3 and selected['s']<8):
                                desired=min(desired,profiles[name]['turn_m_s'])
                            elif selected['road_id']==4:desired=min(desired,profiles[name].get('exit_m_s',desired))
                            if selected['road_id']==3 and states['C']['pose']['y']>state['pose']['y'] and abs(states['C']['pose']['x']-state['pose']['x'])<2:
                                following_gap=min(p[1] for p in polys['C'])-max(p[1] for p in polys['B'])
                                following_min=min(following_min,following_gap)
                                following_target=following_speed_target(following_gap,state['speed'],states['C']['speed'])
                                desired=min(desired,following_target)
                        if name=='B' and selected['road_id']==4 and west_s<cfg['merge_end_s']:
                            # 시험 B만 P1의 실제 차체 간격을 사용. A 판단에는 이 값을 전달하지 않는다.
                            obstacle_gap=min(p[0] for p in polys['B'])-max(p[0] for p in polys['P1'])
                            desired=min(desired,profiles[name]['merge_m_s'] if obstacle_gap>8. else profiles[name].get('blocked_merge_m_s',profiles[name]['merge_m_s']))
                        if name=='M' and M_launched and state['pose']['y']>result['M_overtake_route'][0]['y']-cfg.get('M_shift_length_m',15.5)-2.:
                            desired=min(desired,profiles[name]['shift_m_s'])
                        if name=='M' and not M_launched:
                            # 시험 객체 M의 앞차 추종 조건. 이 정답 정보는 A 판단으로 전달하지 않는다.
                            following_gap=min(p[1] for p in polys['M'])-max(p[1] for p in polys['A'])
                            desired=min(desired,following_speed_target(following_gap,state['speed'],states['A']['speed'],standstill=8.,time_gap=.6))
                        if name=='A' and state['pose']['x']<-8 and -math.cos(math.radians(state['pose']['yaw']))>.7:
                            age=1e9 if perception.latest is None else snap.timestamp.elapsed_seconds-perception.latest
                            if age>.3:raise RuntimeError('A 추종 구간 라이다 측정 지연')
                            # 상대 정답 상태, B의 출발 조건/경로는 이 함수로 전달하지 않는다.
                            precaution=occlusion.update(now,dict(x=state['pose']['x'],speed=state['speed']),perception.tracks,desired)
                            if precaution['target_m_s']<desired:sensor_reason=precaution['reason']
                            desired=precaution['target_m_s'];precaution_cap=desired
                            decision=speed_decision(dict(x=state['pose']['x'],speed=state['speed']),perception.tracks,desired)
                            desired=decision['target_m_s'];sensor_reason=precaution['reason'] if decision['leader'] is None and precaution['reason']!='가림 사전 감속 구간 아님' else decision['reason']
                            if decision['leader'] is not None:
                                sensor_gap=decision['leader']['gap_m'];sensor_lead_speed=decision['leader']['west_speed_m_s']
                        if name=='A' and state['pose']['x']<-8:
                            cross_state=crossing_guard.update(now,dict(x=state['pose']['x'],speed=state['speed']),perception.tracks)
                            if cross_state['stop']:desired=0.;phase='관측 진입 위험 긴급 정지';sensor_reason=cross_state['reason']
                            if crossing_guard.stop_at is not None and crossing_guard.resume_at is None and now-crossing_guard.stop_at>15:raise RuntimeError('보도 복귀 관측이 확인되지 않아 정지 유지 후 중단')
                            if cross_state['stop']!=last_cross_stop:
                                last_cross_stop=cross_state['stop'];event='일반 라이다 횡단 위험 정지' if cross_state['stop'] else '일반 라이다 원래 보도 복귀 확인·재출발'
                                result['events'].append(dict(event=event,sim_s=now,speed_m_s=state['speed'],**cross_state));print(f'{now:.1f}초: {event}',flush=True)
                        if name=='A' and released and state['pose']['x']>-8:
                            if rear_perception.latest is None or snap.timestamp.elapsed_seconds-rear_perception.latest>.3:raise RuntimeError('회전 위험 구간 라이다 측정 지연')
                            guard_state=guard.update(now,dict(x=state['pose']['x'],y=state['pose']['y'],speed=state['speed']),rear_perception.tracks,routes['A'],followers['A'].index,desired)
                            if guard_state['stop']:
                                desired=0.;phase='관측 위험 정지';sensor_reason=guard_state['reason']
                            if guard_state['stop']!=last_guard_state:
                                last_guard_state=guard_state['stop']
                                if guard.stop_at is not None:
                                    event='라이다 회전 위험 정지' if guard_state['stop'] else '라이다 통과 확인·회전 재개'
                                    result['events'].append(dict(event=event,sim_s=now,speed_m_s=state['speed'],**guard_state));print(f'{now:.1f}초: {event}',flush=True)
                        u=carla.VehicleControl(steer=state['steer'],manual_gear_shift=name!='M',gear=1 if name!='M' else 0)
                        if desired<=0:u.brake=1
                        elif state['speed']>desired+.15:u.brake=min(.35,max(.08,.22*(state['speed']-desired)))
                        else:u.throttle=max(.06,min(.65 if name=='M' else .45,.45*(desired-state['speed'])))
                    else:followers[name].last_steer=0
                    v.apply_control(u)
                    if final and state['speed']<=.1:
                        stop_low.setdefault(name,now)
                        if now-stop_low[name]>=1:done.add(name)
                    else:stop_low.pop(name,None)
                    row=dict(frame=snap.frame,sim_s=now,wall_s=time.monotonic()-wall,vehicle=name,**state['pose'],
                        speed_m_s=state['speed'],throttle=u.throttle,brake=u.brake,steer=u.steer,state=phase,
                        target_speed_m_s=desired,following_gap_m=following_gap,following_cap_m_s=following_target,
                        occlusion_cap_m_s=precaution_cap,W_phase=walker_phase,W_retreat_observed=cross_state.get('retreat_observed',False),W_return_observed=cross_state.get('return_observed',False),W_started=walker_started,W_finished=walker_finished,W_guard_stop=cross_state['stop'],W_passage_observed=cross_state['passage_observed'],eval_W_returns=W_returns,eval_child_gap_m=child_gap,eval_A_child_gap_m=child_A_gap,entry_seen=entry_guard.seen,entry_passed=entry_guard.passed,turn_guard_stop=guard_state['stop'],turn_guard_passage=guard_state['passage_observed'],M_launched=M_launched,sensor_reason=sensor_reason,sensor_gap_m=sensor_gap,sensor_lead_speed_m_s=sensor_lead_speed,lidar_age_s=None if perception.latest is None else snap.timestamp.elapsed_seconds-perception.latest,
                        B_merge_active=merge_active,B_merge_complete=merge_complete,A_released=released,mode='sensor_control_development',**info,**{'gap_'+k+'_m':v for k,v in gaps.items()})
                    if writer is None:writer=csv.DictWriter(f,fieldnames=list(row));writer.writeheader()
                    writer.writerow(row);rows.append(row)
                image=None
                while not images.empty():image=images.get_nowait()
                label=None
                if M_launched and abs(states['M']['pose']['y']-states['A']['pose']['y'])<7 and 'M-side' not in saved_images:label='M-side'
                elif guard.resume_at is not None and 'M-passed' not in saved_images:label='M-passed'
                elif merge_active and not merge_complete and states['A']['pose']['x']<-8 and 'B-cutin' not in saved_images:label='B-cutin'
                if label is not None and image is not None:
                    image.save_to_disk(str(out/(label+'.png')));saved_images.add(label)
                camera_name='A'
                a=states[camera_name]['pose'];yaw=math.radians(a['yaw'])
                back,height,pitch=(18,9,-28) if not M_launched else (14,7,-26) if guard.resume_at is None else (6,3.8,-18) if a['x']<-45 else (10,6,-23)
                world.get_spectator().set_transform(carla.Transform(carla.Location(x=a['x']-back*math.cos(yaw),y=a['y']-back*math.sin(yaw),z=a['z']+height),carla.Rotation(pitch=pitch,yaw=a['yaw'])))
                if now-last_report>=20:
                    last_report=now;print(f'{now:.1f}초: 완료 {sorted(done)}, A대기 {hold and not released}, 최소간격 {minimum:.2f}m',flush=True)
                if now-last_resource>=2:
                    last_resource=now
                    mem={line.split(':')[0]:int(line.split()[1]) for line in Path('/proc/meminfo').read_text().splitlines()}
                    result['resources'].append(dict(sim_s=now,mem_available_kib=mem['MemAvailable'],swap_used_kib=mem['SwapTotal']-mem['SwapFree']))
                if len(done)==4 and (walker is None or walker_finished):
                    result.update(status='차로 변경 통합 주행 완료',sim_s=now,wall_s=time.monotonic()-wall,min_body_gap_m=minimum,max_rear_error_m=max_error,motion_completed=True)
                    if cfg.get('evaluate_tail'):
                        headway=None if set(entry)!=set('BC') else entry['B']-entry['C']
                        overlap=headway is not None and c_rear_clear is not None and entry['B']<c_rear_clear
                        result['tail_metrics']=dict(center_entry_times_s=entry,entry_headway_s=headway,C_rear_clear_s=c_rear_clear,B_entered_before_C_rear_cleared=overlap,min_following_gap_m=None if following_min==1e9 else following_min,criterion_max_headway_s=cfg['max_entry_headway_s'])
                        if headway is None or not 0<headway<=cfg['max_entry_headway_s'] or not overlap:raise RuntimeError('주행은 완료했지만 목표 연속 진입 시간차 기준 미달')
                        result['status']='초입·M·B·어린이 진입 후 원래 보도 복귀 대응·종료 구간 도달' if walker is not None else '보행자 비출현 비교 주행 완료'
                    if not merge_complete:raise RuntimeError('B 차로 변경 미완료')
                    if guard.stop_at is None or guard.resume_at is None:raise RuntimeError('M 관측 위험 정지·재개 미확인')
                    if walker is not None:
                        hidden=[r for r in eval_rows if not r['started'] and 5<r['A_distance_m']<45]
                        result['W_visibility']=dict(hidden_samples=len(hidden),hidden_max_returns=max((r['W_returns'] for r in hidden),default=None),first_visible_sim_s=next((r['sim_s'] for r in eval_rows if r['W_returns']>0),None),labels_usage='정답 ID는 가림 평가에만 사용. A 제어는 일반 라이다 후보.')
                        if not hidden or max(r['W_returns'] for r in hidden)!=0:raise RuntimeError('이동 A의 W 사전 가림 검증 미달')
                        if crossing_guard.stop_at is None or crossing_guard.resume_at is None:raise RuntimeError('횡단 물체 관측 정지·재출발 미확인')
                    elif crossing_guard.stop_at is not None:raise RuntimeError('보행자 없는 조건에서 횡단 위험 오정지')
                    break
                time.sleep(.035)
            else:raise RuntimeError('실제 시간 제한')
    except (Exception,KeyboardInterrupt):
        result['errors'].append(traceback.format_exc());print(result['errors'][-1],flush=True)
    finally:
        result['support_contacts']=support_contacts;result['crossing_guard']=dict(stop_at=crossing_guard.stop_at,resume_at=crossing_guard.resume_at,return_observed=crossing_guard.passed,retreat_observed=crossing_guard.retreat_seen);result['W_trial']=dict(start_at=walker_start,finished=walker_finished,final_pose=None if walker is None else pose(walker.get_transform()),return_at=walker_return_at,look_at=walker_look_at,walk_scope='중앙선을 넘지 않고 원래 보도로 복귀. 경사로 이용.');result['min_child_body_gap_m']=None if child_minimum==1e9 else child_minimum;result['min_A_child_gap_m']=None if A_child_minimum==1e9 else A_child_minimum
        (out/'evaluation-visibility.json').write_text(json.dumps(eval_rows,ensure_ascii=False))
        result['entry_guard']=dict(seen=entry_guard.seen,passed=entry_guard.passed,stop_at=entry_guard.stop_at,allow_at=entry_guard.allow_at)
        (out/'motion-checkpoint.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        server_available=True
        if world is not None and original is not None:
            try:
                for v in vehicles.values():v.apply_control(carla.VehicleControl(brake=1))
                result['cleanup']=cleanup_owned(client,world,owned,original,out/'cleanup-stages.json')
            except Exception:
                server_available=False;result['errors'].append(traceback.format_exc())
        while not collision.empty():result['collisions'].append(collision.get_nowait())
        if world is not None and camera is not None and server_available:
            try:
                world.get_spectator().set_transform(camera)
                result.update(actor_ids_after=sorted(a.id for a in world.get_actors()),settings_after=settings_values(world))
                if result['actor_ids_before']!=result['actor_ids_after'] or result['settings_before']!=result['settings_after']:raise RuntimeError('복원 불일치')
            except Exception:result['errors'].append(traceback.format_exc())
        if result['errors'] or result['collisions']:result['status']='실패'
        result['turn_guard']=dict(stop_at=guard.stop_at,resume_at=guard.resume_at,passage_observed=guard.passed,passage_line=guard.passage_line);result['rows']=len(rows);result['lidar_frames']=perception.frames;result['lidar_dropped']=len(drops)
        (out/'lidar-observations.json').write_text(json.dumps(observations,ensure_ascii=False))
        if config_path is not None:(out/'scenario-config.json').write_text(config_path.read_text())
        (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        for name in ['yongam_retreat_trial.py','yongam_pedestrian_guard.py','carla_trial_cleanup.py','yongam_entry_guard.py','yongam_motorcycle.py','yongam_lidar_follow.py','yongam_routes.py','turn_route_follower.py','lidar_tracking.py']:
            (out/('executed_'+name)).write_bytes((ROOT/'scripts'/name).read_bytes())
    print(result['status'],out,flush=True)
    return int(result['status']=='실패')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--config',type=Path)
    args=p.parse_args();raise SystemExit(run(args.output,args.config))
