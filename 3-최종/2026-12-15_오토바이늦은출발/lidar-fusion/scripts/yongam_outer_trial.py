"""새 출발/후속 외곽 구간의 단독 물리 주행. 기존 위험 시연과 별도 기록."""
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
from carla_trial_cleanup import cleanup_owned
from cross_turn_encounter_trial import settings_values
from minimal_drive_stop import pose
from t_junction_passage_test import steering_geometry
from turn_route_follower import RouteFollower
from yongam_extended_routes import build,approach_with_body_margin
from yongam_routes import rectangle,road_contains


def run(out,part,park=False,parking_turn_speed=None):
    out.mkdir(parents=True,exist_ok=False)
    result=dict(status='실패',part=part,scope='외곽 단독 주행. 전체 위험 연속 시연/주차 성공이 아님',errors=[],collisions=[])
    world=None;original=None;owned=[];hits=queue.Queue();rows=[];view=None
    try:
        client=carla.Client('localhost',2000);client.set_timeout(10);world=client.get_world();m=world.get_map()
        original=world.get_settings();view=world.get_spectator().get_transform()
        actors=world.get_actors()
        if original.synchronous_mode or any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in actors):
            raise RuntimeError('기존 동기식 작업/시험 객체 존재')
        result.update(server=client.get_server_version(),api=client.get_client_version(),
            map_sha256=hashlib.sha256(m.to_opendrive().encode()).hexdigest(),settings_before=settings_values(world),actor_ids_before=sorted(a.id for a in actors))
        if result['server']!='0.9.15' or result['api']!='0.9.15':raise RuntimeError('버전 불일치')
        from yongam_parking import exit_route,ParkingSurface
        route=exit_route(m) if park else approach_with_body_margin(m) if part=='approach' else build(m)[part];result['route']=route
        if parking_turn_speed is not None:
            from yongam_parking import outer_body_route
            route=outer_body_route(m,end_s=90.,park=False);result['route']=route;result['parking_turn_target_m_s']=parking_turn_speed
        parking_surface=ParkingSurface(m) if park else None
        if park:
            checks=[]
            for ss in (60.,65.,75.,80.):
                loc=m.get_waypoint_xodr(8,2,ss).transform.location
                returns=world.cast_ray(carla.Location(x=loc.x,y=loc.y,z=2),carla.Location(x=loc.x,y=loc.y,z=-3))
                heights=[p.location.z for p in returns]
                checks.append(dict(s=ss,expected_z=loc.z,hits_z=heights))
                if not any(abs(z-loc.z)<.05 for z in heights):raise RuntimeError('주차 면 실제 표면 높이 확인 실패')
            result['parking_surface_rays']=checks
        s=world.get_settings();s.synchronous_mode=True;s.fixed_delta_seconds=.05;s.substepping=True;s.max_substep_delta_time=.01;s.max_substeps=10;world.apply_settings(s)
        p=route[0];bp=world.get_blueprint_library().find('vehicle.tesla.model3');bp.set_attribute('color','20,120,255');bp.set_attribute('role_name','outer_trial_A')
        a=world.try_spawn_actor(bp,carla.Transform(carla.Location(x=p['x'],y=p['y'],z=p['z']+.3),carla.Rotation(yaw=p['yaw'])))
        if a is None:raise RuntimeError('A 생성 실패')
        owned.append(('A',a));a.apply_control(carla.VehicleControl(brake=1))
        sensor=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=a);owned.append(('collision',sensor))
        sensor.listen(lambda e:hits.put(dict(frame=e.frame,other=e.other_actor.id,type=e.other_actor.type_id)))
        for _ in range(40):world.tick(10)
        if a.get_velocity().length()>.1:raise RuntimeError('초기 정지 안정화 미달')
        geo=steering_geometry(a.get_physics_control(),a.get_transform(),a.bounding_box)
        follower=RouteFollower(route,geo['wheelbase_m'],geo['rear_x_m'],geo['max_angle_deg'],lookahead=1.5)
        first=world.get_snapshot().timestamp.elapsed_seconds;wall=time.monotonic();low=None;maximum_error=0.;last_report=-10
        while time.monotonic()-wall<180:
            world.tick(10);now=world.get_snapshot().timestamp.elapsed_seconds-first;t=a.get_transform();v=a.get_velocity().length()
            steer,info=follower.update(t.location.x,t.location.y,math.radians(t.rotation.yaw),now)
            maximum_error=max(maximum_error,info['rear_path_error_m'])
            if maximum_error>.5:raise RuntimeError('뒤 차축 경로 오차0.5m 초과')
            box=a.bounding_box
            poly=rectangle(pose(t),(box.extent.x,box.extent.y),(box.location.x,box.location.y))
            samples=poly+[((poly[i][0]+poly[(i+1)%4][0])/2,(poly[i][1]+poly[(i+1)%4][1])/2) for i in range(4)]
            outside=[(x,y) for x,y in samples if not (parking_surface.contains(x,y) if parking_surface else road_contains(m,x,y))]
            if outside:
                result['road_failure']=dict(sim_s=now,pose=pose(t),outside_points=outside,**info)
                raise RuntimeError('차체 표본 도로 이탈')
            while not hits.empty():result['collisions'].append(hits.get_nowait())
            if result['collisions']:raise RuntimeError('충돌 감지')
            idx=min(follower.index,len(route)-1);ahead=route[idx:min(idx+18,len(route))]
            curved=any(abs((q['yaw']-route[idx]['yaw']+180)%360-180)>5 for q in ahead)
            downhill=any(abs(q['pitch'])>.5 and abs(q['pitch']-360)>.5 for q in ahead)
            target=min(2.6 if curved else 4.5 if downhill else 6.,math.sqrt(max(0.,2.*1.5*max(0.,info['remaining_m']-.25))))
            if parking_turn_speed is not None and route[idx]['road_id']==8 and 108<route[idx]['s']<132:
                target=min(parking_turn_speed,math.sqrt(max(0.,3.*max(0.,info['remaining_m']-.25))))
            if park and route[idx].get('parking'):target=min(target,1.5)
            stopped=now<3 or info['remaining_m']<.35
            u=carla.VehicleControl(steer=steer,manual_gear_shift=True,gear=1)
            if stopped:u.brake=1.
            elif v>target+.1:u.brake=min(.65,max(.06,.3*(v-target)))
            else:u.throttle=max(.05,min(.45,.45*(target-v)))
            if v>7.5:raise RuntimeError('주행 속도7.5m/s 초과')
            a.apply_control(u)
            rows.append(dict(sim_s=now,wall_s=time.monotonic()-wall,**pose(t),speed_m_s=v,target_m_s=target,throttle=u.throttle,brake=u.brake,steer=u.steer,**info))
            yaw=math.radians(t.rotation.yaw);world.get_spectator().set_transform(carla.Transform(carla.Location(x=t.location.x-9*math.cos(yaw),y=t.location.y-9*math.sin(yaw),z=t.location.z+5),carla.Rotation(yaw=t.rotation.yaw,pitch=-23)))
            if now-last_report>=10:print(f'{part}: {now:.1f}초 / {v*3.6:.1f}km/h / 남은 거리 {info["remaining_m"]:.1f}m',flush=True);last_report=now
            if info['remaining_m']<.35 and v<.1:
                if low is None:low=now
                if now-low>=1:
                    result.update(status='외곽 단독 주행 완료',sim_s=now,wall_s=time.monotonic()-wall,max_rear_error_m=maximum_error,final_pose=pose(t),peak_speed_km_h=max(r['speed_m_s'] for r in rows)*3.6);break
            else:low=None
            time.sleep(.035)
        else:raise RuntimeError('시간 제한')
    except Exception:result['errors'].append(traceback.format_exc());print(result['errors'][-1],flush=True)
    finally:
        if world is not None and original is not None:
            try:
                result['cleanup']=cleanup_owned(client,world,owned,original,out/'cleanup-stages.json')
                if view is not None:world.get_spectator().set_transform(view)
                result['settings_restored']=settings_values(world)==result['settings_before'];result['actor_ids_restored']=sorted(a.id for a in world.get_actors())==result['actor_ids_before']
                if not result['settings_restored'] or not result['actor_ids_restored']:raise RuntimeError('종료 복원 불일치')
            except Exception:result['errors'].append(traceback.format_exc())
        while not hits.empty():result['collisions'].append(hits.get_nowait())
        if result['errors'] or result['collisions']:result['status']='실패'
        if rows:
            with (out/'vehicles.csv').open('x',newline='') as f:
                writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        result['code_sha256']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
        (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        for filename in ('yongam_outer_trial.py','yongam_extended_routes.py','carla_trial_cleanup.py'):
            (out/('executed_'+filename)).write_bytes(Path(__file__).with_name(filename).read_bytes())
    print(result['status'],out,flush=True);return int(result['status']=='실패')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--part',choices=['approach','after_pedestrian'],default='approach');p.add_argument('--park',action='store_true')
    p.add_argument('--parking-turn-m-s',type=float)
    a=p.parse_args();raise SystemExit(run(a.output,a.part,a.park,a.parking_turn_m_s))
