"""A/B/C 통합 경로 시험. 정답 상태 기반 개발용이며 센서 자율판단 시험이 아니다.

C 직진·뒤따르는 B 일반 우회전 중 A 접근·정지, 현재 위치로 구간 이탈을
확인한 뒤 A 좌회전. 예정 행동/시간표를 A의 센서 판단으로 포장하지 않는다.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import queue
import time
import traceback
import carla
from minimal_drive_stop import pose,destroy_and_confirm
from cross_turn_encounter_trial import settings_values
from turn_route_follower import RouteFollower
from t_junction_passage_test import steering_geometry
from t_junction_fixture import polygon_distance
from yongam_routes import build_route,rectangle,road_contains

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
    result=dict(status='실패',mode='truth_state_development',sensor_based=False,
        scope='A접근·대기·좌회전/B일반우회전/C직진 통합 경로·간격 시험',
        limitations='A 대기 해제는 상대 현재 정답 위치 사용. 센서 기반 위험 대응·가림·통신 검증 아님',
        errors=[],collisions=[],cleanup={},events=[],resources=[],
        config=dict(fixed_delta_s=.05,target_speed_m_s=1.8,max_speed_m_s=cfg.get('max_speed_m_s',3),
                    min_body_gap_m=.5,max_rear_error_m=.5,wall_limit_s=180))
    result['scenario_config']=cfg;result['profiles']=profiles
    if config_path is not None:result['config_sha256']=hashlib.sha256(config_path.read_bytes()).hexdigest()
    world=None;original=None;camera=None;vehicles={};owned=[];rows=[];collision=queue.Queue();parked=None
    try:
        client=carla.Client('localhost',2000);client.set_timeout(10);world=client.get_world();m=world.get_map()
        expected=(ROOT/'maps/yongam-v1/yongam_map.xodr').read_text()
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
        for name,color in [('C','210,210,210'),('B','255,130,20'),('A','20,120,255')]:
            route=build_route(m,name,profiles[name]['start_s'],end_s_override=profiles[name].get('end_s'));routes[name]=route;p=route[0]
            bp=world.get_blueprint_library().find('vehicle.tesla.model3');bp.set_attribute('color',color);bp.set_attribute('role_name','yongam_three_'+name)
            tr=carla.Transform(carla.Location(x=p['x'],y=p['y'],z=p['z']+.3),carla.Rotation(yaw=p['yaw']))
            v=world.try_spawn_actor(bp,tr)
            if v is None:raise RuntimeError(name+' 생성 실패')
            owned.append((name,v));vehicles[name]=v;v.apply_control(carla.VehicleControl(brake=1))
            sensor=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=v)
            owned.append((name+'_collision',sensor))
            sensor.listen(lambda e,n=name:collision.put(dict(vehicle=n,frame=e.frame,sim_s=e.timestamp,other=e.other_actor.id,type=e.other_actor.type_id)))
        if cfg.get('parked'):
            p=cfg['parked'];wp=m.get_waypoint_xodr(p['road'],p['lane'],p['s'])
            if wp is None:raise RuntimeError('P 정차 위치 없음')
            tr=wp.transform;tr.location.z+=.3
            bp=world.get_blueprint_library().find('vehicle.tesla.model3');bp.set_attribute('color','95,95,95');bp.set_attribute('role_name','yongam_three_P')
            parked=world.try_spawn_actor(bp,tr)
            if parked is None:raise RuntimeError('P 생성 실패')
            owned.append(('P',parked));parked.apply_control(carla.VehicleControl(brake=1,hand_brake=True))
            sensor=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=parked)
            owned.append(('P_collision',sensor));sensor.listen(lambda e:collision.put(dict(vehicle='P',frame=e.frame,sim_s=e.timestamp,other=e.other_actor.id,type=e.other_actor.type_id)))
        low=None
        for _ in range(150):
            world.tick(10);ts=world.get_snapshot().timestamp.elapsed_seconds
            if all(v.get_velocity().length()<.05 for v in vehicles.values()):
                if low is None:low=ts
                if ts-low>=1:break
            else:low=None
        else:raise RuntimeError('초기 안정화 실패')
        for name,v in vehicles.items():
            box=v.bounding_box;boxes[name]=box;geo=steering_geometry(v.get_physics_control(),v.get_transform(),box)
            followers[name]=RouteFollower(routes[name],geo['wheelbase_m'],geo['rear_x_m'],geo['max_angle_deg'])
        result['routes']=routes;result['initial']={n:pose(v.get_transform()) for n,v in vehicles.items()}
        parked_anchor=None if parked is None else parked.get_transform()
        if parked is not None:result['parked_initial']=pose(parked_anchor)
        result['models']={n:v.type_id for n,v in vehicles.items()}
        wall=time.monotonic();first=world.get_snapshot().timestamp.elapsed_seconds
        hold=False;released=False;hold_low=None;clear_since=None;done=set();stop_low={}
        minimum=1e9;max_error=0;last_report=-20;last_resource=-2
        entry={};c_rear_clear=None;following_min=1e9
        north_line=m.get_waypoint_xodr(3,1,0).transform.location.y
        south_line=m.get_waypoint_xodr(1,-1,0).transform.location.y
        print('통합 개발용 시험: C와 A 출발, B가 뒤따름. A는 진입 전 정지 후 B/C 이탈을 확인해 좌회전.',flush=True)
        with (out/'vehicles.csv').open('x',newline='') as f:
            writer=None
            while time.monotonic()-wall<180:
                world.tick(10);snap=world.get_snapshot();now=snap.timestamp.elapsed_seconds-first
                if now>180:raise RuntimeError('시뮬레이션 시간 제한')
                states={};infos={};polys={}
                for name,v in vehicles.items():
                    tr=v.get_transform();speed=v.get_velocity().length();w=m.get_waypoint(tr.location)
                    steer,info=followers[name].update(tr.location.x,tr.location.y,math.radians(tr.rotation.yaw),now)
                    states[name]=dict(pose=pose(tr),speed=speed,road=w.road_id,lane=w.lane_id,s=w.s,steer=steer)
                    infos[name]=info;max_error=max(max_error,info['rear_path_error_m'])
                    if info['rear_path_error_m']>.5 or speed>profiles[name].get('max_speed_m_s',result['config']['max_speed_m_s']):raise RuntimeError(name+' 경로/속도 제한 초과')
                    box=boxes[name];poly=rectangle(pose(tr),(box.extent.x,box.extent.y),(box.location.x,box.location.y));polys[name]=poly
                    points=poly+[((a[0]+b[0])/2,(a[1]+b[1])/2) for a,b in zip(poly,poly[1:]+poly[:1])]
                    outside=[p for p in points if not road_contains(m,*p)]
                    if outside:raise RuntimeError(name+' 차체 주행영역 이탈 '+str(outside))
                pairs=[('A','B'),('A','C'),('B','C')]
                if parked is not None:
                    if parked.get_location().distance(parked_anchor.location)>.1 or parked.get_velocity().length()>.1:raise RuntimeError('P 정차 유지 실패')
                    box=parked.bounding_box;polys['P']=rectangle(pose(parked.get_transform()),(box.extent.x,box.extent.y),(box.location.x,box.location.y))
                    pairs += [(n,'P') for n in 'ABC']
                gaps={a+b:polygon_distance(polys[a],polys[b]) for a,b in pairs}
                minimum=min(minimum,*gaps.values())
                if minimum<.5:raise RuntimeError('차체 간격0.5m 미달')
                if not collision.empty():raise RuntimeError('충돌 이벤트')
                for n in 'CB':
                    if n not in entry and states[n]['pose']['y']>=north_line:
                        entry[n]=now;result['events'].append(dict(event=n+' 중심의 북쪽 교차로 경계 진입',sim_s=now,speed_m_s=states[n]['speed']))
                        print(f'{n} 교차로 진입 {now:.2f}초 / {states[n]["speed"]:.2f}m/s',flush=True)
                if c_rear_clear is None and min(p[1] for p in polys['C'])>south_line:c_rear_clear=now
                if infos['A']['path_progress_m']>=8.5:hold=True
                if hold and states['A']['speed']<=.1:
                    if hold_low is None:hold_low=now
                elif not released:hold_low=None
                clear=development_clear(states)
                if clear:
                    if clear_since is None:clear_since=now
                else:clear_since=None
                if not released and hold_low is not None and now-hold_low>=1 and clear_since is not None and now-clear_since>=.5:
                    released=True;result['events'].append(dict(event='개발용 정답 위치로 통과 확인·A 출발',sim_s=now))
                    print(f'{now:.1f}초: B/C 구간 이탈 확인, A 좌회전 시작 (센서판단 아님)',flush=True)
                for name,v in vehicles.items():
                    state=states[name];info=infos[name]
                    permitted=now>=profiles[name]['launch_s']
                    if name=='A' and hold and not released:permitted=False
                    final=info['remaining_m']<1.5
                    phase='완료' if name in done else '최종 제동' if final else '주행' if permitted else '대기'
                    u=carla.VehicleControl(brake=1)
                    desired=0.;following_gap=None;following_target=None
                    if permitted and not final and name not in done:
                        desired=min(profiles[name]['cruise_m_s'],max(.45,.7*info['remaining_m']))
                        selected=routes[name][min(followers[name].index,len(routes[name])-1)]
                        if name=='A' and 'turn_m_s' in profiles[name]:
                            if selected['road_id']==102 or (selected['road_id']==1 and selected['s']<8) or (selected['road_id']==4 and selected['s']<8):
                                desired=min(desired,profiles[name]['turn_m_s'])
                        if name=='B' and cfg.get('following'):
                            if selected['road_id']==107 or (selected['road_id']==3 and selected['s']<8):
                                desired=min(desired,profiles[name]['turn_m_s'])
                            elif selected['road_id']==4:desired=min(desired,profiles[name].get('exit_m_s',desired))
                            if selected['road_id']==3 and states['C']['pose']['y']>state['pose']['y'] and abs(states['C']['pose']['x']-state['pose']['x'])<2:
                                following_gap=min(p[1] for p in polys['C'])-max(p[1] for p in polys['B'])
                                following_min=min(following_min,following_gap)
                                following_target=following_speed_target(following_gap,state['speed'],states['C']['speed'])
                                desired=min(desired,following_target)
                        u=carla.VehicleControl(steer=state['steer'],manual_gear_shift=True,gear=1)
                        if desired<=0:u.brake=1
                        elif state['speed']>desired+.15:u.brake=.3 if cfg else .2
                        else:u.throttle=max(.06,min(.32 if cfg else .23,.3*(desired-state['speed']) if cfg else .25*(desired-state['speed'])))
                    else:followers[name].last_steer=0
                    v.apply_control(u)
                    if final and state['speed']<=.1:
                        stop_low.setdefault(name,now)
                        if now-stop_low[name]>=1:done.add(name)
                    else:stop_low.pop(name,None)
                    row=dict(frame=snap.frame,sim_s=now,wall_s=time.monotonic()-wall,vehicle=name,**state['pose'],
                        speed_m_s=state['speed'],throttle=u.throttle,brake=u.brake,steer=u.steer,state=phase,
                        target_speed_m_s=desired,following_gap_m=following_gap,following_cap_m_s=following_target,
                        A_released=released,mode='truth_state_development',**info,**{'gap_'+k+'_m':v for k,v in gaps.items()})
                    if writer is None:writer=csv.DictWriter(f,fieldnames=list(row));writer.writeheader()
                    writer.writerow(row);rows.append(row)
                camera_name='B' if cfg.get('show_following') and not released else 'A'
                a=states[camera_name]['pose'];yaw=math.radians(a['yaw'])
                world.get_spectator().set_transform(carla.Transform(carla.Location(x=a['x']-10*math.cos(yaw),y=a['y']-10*math.sin(yaw),z=a['z']+6),carla.Rotation(pitch=-23,yaw=a['yaw'])))
                if now-last_report>=20:
                    last_report=now;print(f'{now:.1f}초: 완료 {sorted(done)}, A대기 {hold and not released}, 최소간격 {minimum:.2f}m',flush=True)
                if now-last_resource>=2:
                    last_resource=now
                    mem={line.split(':')[0]:int(line.split()[1]) for line in Path('/proc/meminfo').read_text().splitlines()}
                    result['resources'].append(dict(sim_s=now,mem_available_kib=mem['MemAvailable'],swap_used_kib=mem['SwapTotal']-mem['SwapFree']))
                if len(done)==3:
                    result.update(status='세 차량 통합 경로·대기·정지 성공',sim_s=now,wall_s=time.monotonic()-wall,min_body_gap_m=minimum,max_rear_error_m=max_error,motion_completed=True)
                    if cfg.get('evaluate_tail'):
                        headway=None if set(entry)!=set('BC') else entry['B']-entry['C']
                        overlap=headway is not None and c_rear_clear is not None and entry['B']<c_rear_clear
                        result['tail_metrics']=dict(center_entry_times_s=entry,entry_headway_s=headway,C_rear_clear_s=c_rear_clear,B_entered_before_C_rear_cleared=overlap,min_following_gap_m=None if following_min==1e9 else following_min,criterion_max_headway_s=cfg['max_entry_headway_s'])
                        if headway is None or not 0<headway<=cfg['max_entry_headway_s'] or not overlap:raise RuntimeError('주행은 완료했지만 목표 연속 진입 시간차 기준 미달')
                        result['status']='짧은 간격 연속 진입·세 차량 주행 성공'
                    break
                time.sleep(.035)
            else:raise RuntimeError('실제 시간 제한')
    except (Exception,KeyboardInterrupt):
        result['errors'].append(traceback.format_exc());print(result['errors'][-1],flush=True)
    finally:
        for v in vehicles.values():
            try:v.apply_control(carla.VehicleControl(brake=1))
            except Exception:pass
        if world is not None and original is not None:
            try:world.apply_settings(original)
            except Exception:result['errors'].append(traceback.format_exc())
        for name,a in reversed(owned):
            item=result['cleanup'][name]={}
            try:
                if a.type_id.startswith('sensor.') and a.is_listening:a.stop()
                destroy_and_confirm(world,a,item,5)
            except Exception:result['errors'].append(traceback.format_exc())
        while not collision.empty():result['collisions'].append(collision.get_nowait())
        if world is not None and camera is not None:
            try:
                world.get_spectator().set_transform(camera)
                result.update(actor_ids_after=sorted(a.id for a in world.get_actors()),settings_after=settings_values(world))
                if result['actor_ids_before']!=result['actor_ids_after'] or result['settings_before']!=result['settings_after']:raise RuntimeError('복원 불일치')
            except Exception:result['errors'].append(traceback.format_exc())
        if result['errors'] or result['collisions']:result['status']='실패'
        result['rows']=len(rows)
        if config_path is not None:(out/'scenario-config.json').write_text(config_path.read_text())
        (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        for name in ['yongam_three_vehicle_trial.py','yongam_routes.py','turn_route_follower.py']:
            (out/('executed_'+name)).write_bytes((ROOT/'scripts'/name).read_bytes())
    print(result['status'],out,flush=True)
    return int(result['status']=='실패')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--config',type=Path)
    args=p.parse_args();raise SystemExit(run(args.output,args.config))
