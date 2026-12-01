"""두 차량 동시 회전 접근→근거리 상대 관측→독립 제동. 통과 협의는 아직 없음."""
import argparse
import csv
import json
import math
from pathlib import Path
import queue
import time
import traceback

import carla
import t_junction_passage_test as baseline
from minimal_drive_stop import destroy_and_confirm, pose
from two_vehicle_sequential_test import server_pid,sensor_listening,ResourceSampler
from t_junction_geometry import curve_scale
from turn_route_follower import RouteFollower
from validated_road_surface import contained
from check_turn_encounter_geometry import footprint
from t_junction_fixture import polygon_distance
from encounter_observation import observe,EncounterStop
from turn_yield_agreement import Offer,propose
from dataclasses import asdict


def settings_values(world):
    s=world.get_settings()
    return {k:getattr(s,k) for k in ('synchronous_mode','no_rendering_mode','fixed_delta_seconds',
                                   'substepping','max_substep_delta_time','max_substeps',
                                   'max_culling_distance','deterministic_ragdolls')}


def run(out,planfile):
    out.mkdir(exist_ok=False)
    result=dict(status='실패',scope='동시 좌회전·우회전 접근·정지 후 차량별 공간 양보 협의·순차 통과',errors=[],cleanup={},
                observation=dict(range_formula='4.7+0.6*(자기속도+상대속도)m',half_fov_deg=90,occlusion='미구현',source='거리·방향 제한 합성 위치·속도'),
                simulator_limits=dict(simulation_s=300,wall_s=360),rows=0)
    world=None;camera=None;owned=[];sensors=[];vehicles={};events=[];q=queue.Queue();rows=[]
    def drain():
        while True:
            try:events.append(q.get_nowait())
            except queue.Empty:break
    try:
        pid=server_pid();client=carla.Client('localhost',2000);client.set_timeout(5)
        world=client.get_world();m=world.get_map();wid=world.get_snapshot().id
        if not m.name.endswith('/Town04_Opt') or world.get_settings().synchronous_mode:raise RuntimeError('맵/시간 모드 불일치')
        actors=world.get_actors()
        if any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in actors):raise RuntimeError('기존 동적 객체 있음')
        plan=json.loads(planfile.read_text())
        if plan['status']!='두 경로 모델 통과':raise RuntimeError('모델 검사 미완료')
        paths={'A':plan['selected']['A']['points'],'B':plan['selected']['B']['points']}
        result.update(pid=pid,map=m.name,server=client.get_server_version(),client=client.get_client_version(),
                      actor_ids_before=sorted(a.id for a in actors),settings_before=settings_values(world),paths=paths,
                      setup='왕복2차로 A좌회전/B우회전; 정지 표지 앞 정지 후 동시 재출발', speed_targets={'A':.6,'B':.52})
        camera=world.get_spectator().get_transform();result['camera_before']=pose(camera)
        sampler=ResourceSampler(pid);result['resources']=[]
        specs=[('A',paths['A'][0],'20,120,255'),('B',paths['B'][0],'255,130,20'),
               ('PARKED',plan['parked'],'100,100,100')]
        for name,p,color in specs:
            w=m.get_waypoint(carla.Location(x=p['x'],y=p['y']))
            t=carla.Transform(carla.Location(x=p['x'],y=p['y'],z=w.transform.location.z+.3),carla.Rotation(yaw=p['yaw']))
            bp=world.get_blueprint_library().find('vehicle.tesla.model3')
            bp.set_attribute('role_name','encounter_'+name);bp.set_attribute('color',color)
            a=world.try_spawn_actor(bp,t)
            if a is None:raise RuntimeError(name+' 생성 실패')
            owned.append((name,a));vehicles[name]=a
            a.apply_control(carla.VehicleControl(brake=1,hand_brake=True,gear=1,manual_gear_shift=True))
            sensor=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=a)
            owned.append((name+'_sensor',sensor));sensors.append(sensor)
            def callback(e,source=name):q.put(dict(source=source,frame=e.frame,sim_time_s=e.timestamp,other_id=e.other_actor.id))
            sensor.listen(callback)
        low=None;deadline=time.monotonic()+15
        while time.monotonic()<deadline:
            snap=world.wait_for_tick(5);now=snap.timestamp.elapsed_seconds
            stable=all(snap.find(a.id) and snap.find(a.id).get_velocity().length()<=.05 for a in vehicles.values())
            low=(now if low is None else low) if stable else None
            if low is not None and now-low>=1:break
        else:raise RuntimeError('초기 정지 안정화 실패')
        followers={};controllers={};policies={};geos={};starts={}
        baseline.CFG.update(cruise_m_s=.6,target_front_s_m=1000,stop_line_s_m=1001)
        for name in ['A','B']:
            a=vehicles[name];geo=baseline.steering_geometry(a.get_physics_control(),a.get_transform(),a.bounding_box)
            if abs(geo['wheelbase_m']-3.0046486203)>.02:raise RuntimeError('차축 불일치')
            followers[name]=RouteFollower(paths[name],geo['wheelbase_m'],geo['rear_x_m'],geo['max_angle_deg'])
            controllers[name]=baseline.StopController(0);policies[name]=EncounterStop();geos[name]=geo;starts[name]=pose(a.get_transform())
        parked_anchor=vehicles['PARKED'].get_transform()
        result.update(starts=starts,geometry=geos)
        world.get_spectator().set_transform(carla.Transform(carla.Location(x=200.9,y=-171.3,z=43),carla.Rotation(pitch=-85,yaw=-90)))
        print('파란 A·주황 B 모두 20초 후 출발. 정지 표지 대기 후 좌회전·우회전 중 거리·속도 기준으로 제동합니다.',flush=True)
        time.sleep(20);drain()
        if events:raise RuntimeError('출발 전 충돌')
        released=False;stop_events={};agreement=None;second_started=False
        trajectories={n:json.loads(planfile.with_name(n+'-trajectory.json').read_text()) for n in ['A','B']}
        result['shared_predicted_paths']=trajectories
        begin=world.get_snapshot().timestamp.elapsed_seconds;wall=time.monotonic();last=-1;report_at=-10;resource_at=-1
        with (out/'vehicles.csv').open('x',newline='') as f:
            writer=None
            while time.monotonic()-wall<360:
                snap=world.wait_for_tick(5)
                if snap.id!=wid:raise RuntimeError('월드 변경')
                now=snap.timestamp.elapsed_seconds-begin
                if now-last<.02:continue
                last=now
                if now>300:raise RuntimeError('시뮬레이션 시간 초과')
                states={}
                for name,a in vehicles.items():
                    st=snap.find(a.id)
                    if st is None:raise RuntimeError('차량 상태 누락')
                    states[name]=dict(pose(st.get_transform()),speed=st.get_velocity().length())
                gap=polygon_distance(footprint(states['A']),footprint(states['B']))
                drain();reason=''
                if events:reason='충돌 이벤트'
                elif gap<.3:reason='차량 간격0.3m 미달'
                elif not all(sensor_listening(s) for s in sensors):reason='센서 수신 중단'
                ps=states['PARKED']
                if ps['speed']>.1 or math.hypot(ps['x']-parked_anchor.location.x,ps['y']-parked_anchor.location.y)>.1:reason='정차 차량 움직임'
                pending={}
                for name,other in [('A','B'),('B','A')]:
                    st=states[name]
                    obs=observe(st,states[other],now,max_range=8.,half_fov_deg=90.)
                    threshold=4.7+.6*(st['speed']+(obs.speed_m_s if obs.visible else 0.))
                    if obs.visible and obs.distance_m>threshold:
                        obs=type(obs)(now,False,None,None)
                    phase=(policies[name].phase if agreement else policies[name].step(now,st['speed'],obs)) if released else 'STOP_SIGN'
                    steer,info=followers[name].update(st['x'],st['y'],math.radians(st['yaw']),now,curve_scale(geos[name]['steering_curve'],st['speed']))
                    pgap=polygon_distance(footprint(st),footprint(ps));road_ok=contained(m,st,dense=True)
                    if not road_ok:reason=name+' 도로 여유 미달'
                    if info['rear_path_error_m']>.25:reason=name+' 경로오차 초과'
                    if pgap<.3:reason=name+' 정차 차량 간격 미달'
                    if st['speed']>1.5:reason=name+' 속도 초과'
                    if phase=='STOP_SIGN':
                        baseline.CFG.update(cruise_m_s=.6,target_front_s_m=6.,stop_line_s_m=6.5)
                        u,_,_=controllers[name].update(now,info['path_progress_m'],st['speed']);u['steer']=steer
                        if controllers[name].phase=='DONE':stop_events.setdefault(name,now)
                    elif phase=='PASS':
                        baseline.CFG.update(cruise_m_s=.6,target_front_s_m=followers[name].arc[-1]-.8,stop_line_s_m=followers[name].arc[-1]-.3)
                        u,_,_=controllers[name].update(now,info['path_progress_m'],st['speed']);u['steer']=steer
                        if controllers[name].phase=='DONE':policies[name].phase=phase='DONE'
                    elif phase=='APPROACH':
                        baseline.CFG.update(cruise_m_s=.6 if name=='A' else .52,target_front_s_m=1000,stop_line_s_m=1001)
                        u,_,_=controllers[name].update(now,info['path_progress_m'],st['speed']);u['steer']=steer
                    else:u=dict(throttle=0.,brake=1.,steer=0.,hand_brake=phase in ('WAIT','YIELD','DONE'))
                    heading_change=abs((st['yaw']-starts[name]['yaw']+180)%360-180)
                    row=dict(vehicle=name,frame=snap.frame,sim_s=now,wall_s=time.monotonic()-wall,x_m=st['x'],y_m=st['y'],
                             yaw_deg=st['yaw'],speed_m_s=st['speed'],phase=phase,visible=obs.visible,observed_distance_m=obs.distance_m,
                             observed_speed_m_s=obs.speed_m_s,detection_threshold_m=threshold,**info,**u,pair_gap_m=gap,parked_gap_m=pgap,
                             road_margin_check=road_ok,heading_change_deg=heading_change,error=reason)
                    pending[name]=(u,row)
                # 양쪽 정책을 같은 상태 표본으로 계산한 후 명령을 보낸다.
                for name,(u,row) in pending.items():
                    if reason:u=dict(throttle=0.,brake=1.,steer=0.,hand_brake=True);row.update(u,error=reason)
                    vehicles[name].apply_control(carla.VehicleControl(**u,manual_gear_shift=True,gear=1))
                    if writer is None:writer=csv.DictWriter(f,fieldnames=list(row));writer.writeheader()
                    writer.writerow(row);rows.append(row)
                if reason:raise RuntimeError(reason)
                if not released and len(stop_events)==2:
                    result['initial_stop_events']=stop_events;released=True
                    controllers={n:baseline.StopController(pending[n][1]['path_progress_m']) for n in ['A','B']}
                    print('양쪽 정지 표지 정지 완료. 동시에 회전 접근 시작.',flush=True)
                if now-resource_at>=1:result['resources'].append(sampler.read(time.monotonic()-wall,now));resource_at=now
                if now-report_at>=10:
                    print(f'{now:.1f}초 A:{policies["A"].phase} B:{policies["B"].phase} 차체간격:{gap:.2f}m',flush=True);report_at=now
                if agreement is None and all(p.phase=='WAIT' for p in policies.values()):
                    if not all(pending[n][1]['heading_change_deg']>=8 for n in ['A','B']):raise RuntimeError('양쪽 회전 조건 미달')
                    offers={}
                    for n,other in [('A','B'),('B','A')]:
                        gap_pass=min(polygon_distance(footprint(states[n]),footprint(q)) for q in trajectories[other])
                        braking=[r for r in rows if r['vehicle']==n and r['phase']=='BRAKE']
                        distance=pending[n][1]['path_progress_m']-braking[0]['path_progress_m']
                        offers[n]=Offer(n,now,gap_pass>=.5,gap_pass,policies[n].approach_speed,distance,'left' if n=='A' else 'right')
                    proposals={n:propose(offers[n],offers[other],now) for n,other in [('A','B'),('B','A')]}
                    result['agreement_messages']={n:asdict(o) for n,o in offers.items()};result['proposals']=proposals
                    if proposals['A'] is None or proposals['A']!=proposals['B']:raise RuntimeError('안전한 양보 합의 없음')
                    agreement=proposals['A'];loser='B' if agreement=='A' else 'A'
                    result['agreement_sim_s']=now
                    policies[agreement].phase='PASS';policies[loser].phase='YIELD'
                    controllers[agreement]=baseline.StopController(pending[agreement][1]['path_progress_m'])
                    print(f'양쪽 제안 일치: {loser} 양보, {agreement} 먼저 통과. 예측 최소간격 {offers[loser].peer_pass_gap_m:.3f}m',flush=True)
                if agreement and not second_started and policies[agreement].phase=='DONE':
                    loser='B' if agreement=='A' else 'A';second_started=True
                    result['first_done_sim_s']=now;policies[loser].phase='PASS'
                    controllers[loser]=baseline.StopController(pending[loser][1]['path_progress_m'])
                    print(f'{agreement} 통과 후 정지 확인. {loser} 재출발.',flush=True)
                if agreement and all(p.phase=='DONE' for p in policies.values()):
                    result.update(status='성공',trial_sim_s=now,trial_wall_s=time.monotonic()-wall,final_states=states)
                    print('두 차량 양보·통과·최종 정지 완료. 15초 후 정리.',flush=True)
                    time.sleep(15);break
            else:raise RuntimeError('실제 시간 초과')
    except (Exception,KeyboardInterrupt):
        result['errors'].append(traceback.format_exc());print(result['errors'][-1],flush=True)
    finally:
        for name,a in vehicles.items():
            try:a.apply_control(carla.VehicleControl(brake=1,hand_brake=True))
            except Exception:result['errors'].append(traceback.format_exc())
        time.sleep(.5);drain()
        for s in sensors:
            try:s.stop()
            except Exception:result['errors'].append(traceback.format_exc())
        for name,a in reversed(owned):
            item=result['cleanup'][name]={}
            try:destroy_and_confirm(world,a,item,5)
            except Exception:result['errors'].append(traceback.format_exc())
        if camera is not None:
            try:
                world.get_spectator().set_transform(camera)
                result['actor_ids_after']=sorted(a.id for a in world.get_actors());result['settings_after']=settings_values(world)
                if result['actor_ids_after']!=result['actor_ids_before'] or result['settings_after']!=result['settings_before']:raise RuntimeError('객체/설정 복원 불일치')
            except Exception:result['errors'].append(traceback.format_exc())
        result.update(rows=len(rows),collisions=events)
        if events or result['errors']:result['status']='실패'
        with (out/'summary.json').open('x') as f:json.dump(result,f,ensure_ascii=False,indent=2)
        for name in ['cross_turn_yield_trial.py','turn_yield_agreement.py','encounter_observation.py','turn_route_follower.py','t_junction_passage_test.py','validated_road_surface.py','search_turn_encounter_layout.py','check_turn_encounter_geometry.py']:
            (out/('executed_'+name)).write_bytes(Path(__file__).with_name(name).read_bytes())
    print(result['status'],out,flush=True)
    return 0 if result['status']=='성공' else 1


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--plan',type=Path,required=True)
    a=p.parse_args();raise SystemExit(run(a.output,a.plan))
