"""두 도로의 랜덤 보행자 단독 시험. 기존 발표용 시나리오는 변경하지 않는다."""
import argparse
import csv
import json
import hashlib
import math
from pathlib import Path
import queue
import random
import time
import traceback
import carla
from minimal_drive_stop import pose
from t_junction_passage_test import steering_geometry
from turn_route_follower import RouteFollower
from carla_trial_cleanup import cleanup_owned
from yongam_lidar_follow import WestLidar,world_points
from route_obstacle_guard import RouteObstacleGuard
from yongam_telemetry import Telemetry
from yongam_routes import rectangle
from t_junction_fixture import polygon_distance


def run(out,seed,absent=False,manual=None):
    out.mkdir(parents=True,exist_ok=False);rng=random.Random(seed)
    sources=['random_pedestrian_trial.py','route_obstacle_guard.py','yongam_lidar_follow.py','lidar_tracking.py']
    if manual:sources.append('yongam_manual_walker.py')
    for name in sources:
        source=Path(__file__).with_name(name);(out/('executed_'+name)).write_bytes(source.read_bytes())
    spec=dict(seed=seed,road=rng.choice([3,4]),cross_s=rng.uniform(28,35),side=rng.choice([-1,1]),speed=rng.uniform(1.5,3.5),trigger_gap=rng.uniform(13,18),absent=absent)
    if manual:
        spec.update(road=1 if manual=='crosswalk' else 4, cross_s=3. if manual=='crosswalk' else 58.2)
    result=dict(input_mode='manual' if manual else 'scheduled',spec=spec,status='실패',errors=[],collisions=[],events=[],minimum_gap_m=None if absent else 1e9)
    client=carla.Client('localhost',2000);client.set_timeout(10);world=client.get_world();m=world.get_map();original=world.get_settings();camera=world.get_spectator().get_transform();owned=[];scans=queue.Queue();hits=queue.Queue();rows=[];monitor=None;walker_ui=None
    if original.synchronous_mode or any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in world.get_actors()):raise RuntimeError('다른 주행/센서가 존재함')
    try:
        settings=world.get_settings();settings.synchronous_mode=True;settings.fixed_delta_seconds=1/30;world.apply_settings(settings)
        route=[]
        if manual=='crosswalk':
            lane = 1
            indices = [23. - i*.25 for i in range(92)]
        elif manual=='west':
            lane = -1
            indices = [41. + i*.25 for i in range(115)]
        else:
            lane = -1
            indices = [12 + i*.25 for i in range(193)]
        for distance in indices:
            tr=m.get_waypoint_xodr(spec['road'],lane,distance).transform
            route.append(dict(**pose(tr),road_id=spec['road']))
        bp=world.get_blueprint_library().find('vehicle.tesla.model3');bp.set_attribute('color','20,120,255')
        first=route[0];a=world.spawn_actor(bp,carla.Transform(carla.Location(x=first['x'],y=first['y'],z=first['z']+.4),carla.Rotation(yaw=first['yaw'])));owned.append(('A',a))
        cross=m.get_waypoint_xodr(spec['road'],lane,spec['cross_s']).transform;angle=math.radians(cross.rotation.yaw);normal=(-math.sin(angle),math.cos(angle));offset=spec['side']*5.3
        if manual=='crosswalk':offset=2.30
        if manual=='west':
            offset=4.15
            van_bp=world.get_blueprint_library().find('vehicle.mercedes.sprinter')
            location=m.get_waypoint_xodr(4,-2,54.).transform
            location.location.z+=.3
            van=world.spawn_actor(van_bp,location);owned.append(('van',van))
            van.apply_control(carla.VehicleControl(brake=1.,hand_brake=True))
        w=None
        if not absent:
            bp=world.get_blueprint_library().find('walker.pedestrian.0001');w=world.spawn_actor(bp,carla.Transform(carla.Location(x=cross.location.x+normal[0]*offset,y=cross.location.y+normal[1]*offset,z=cross.location.z+1.),carla.Rotation(yaw=math.degrees(angle)-90 if manual else 0)));owned.append(('W',w))
            w.apply_control(carla.WalkerControl(speed=0.))
        if manual:
            from yongam_manual_walker import ManualWalker
            walker_ui=ManualWalker(world,(w,),owned,8767,initial_yaws=(math.degrees(angle)-90,))
        for name,v in [('A',a)]+([('W',w)] if w else []):
            s=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=v);owned.append((name+'_collision',s));s.listen(lambda e,n=name:hits.put(dict(vehicle=n,frame=e.frame,type=e.other_actor.type_id,other_id=e.other_actor.id)))
        bp=world.get_blueprint_library().find('sensor.lidar.ray_cast')
        for k,v in dict(channels='32',range='45',points_per_second='128000',rotation_frequency='10',upper_fov='5',lower_fov='-35',noise_stddev='0',dropoff_general_rate='0').items():bp.set_attribute(k,v)
        sensor=world.spawn_actor(bp,carla.Transform(carla.Location(z=2.2)),attach_to=a);owned.append(('LiDAR',sensor));sensor.listen(lambda d:scans.put((d.timestamp,d.transform,bytes(d.raw_data))))
        for _ in range(90):world.tick(10)
        geo=steering_geometry(a.get_physics_control(),a.get_transform(),a.bounding_box);follower=RouteFollower(route,geo['wheelbase_m'],geo['rear_x_m'],geo['max_angle_deg'])
        tracker=WestLidar(roi=(-1000,1000,-1000,1000),max_velocity=20.,merge_gap=.65);guard=RouteObstacleGuard();monitor=Telemetry(out);monitor.configure(route=route,sensor=dict(channels=32,range=45,rotation_frequency=10))
        origin=world.get_snapshot().timestamp.elapsed_seconds;started=False;finished=False;last_stop=False;resumed=False;first_stop=None;points=[];visibility_cloud=[];wall=time.monotonic()
        while time.monotonic()-wall<90:
            tick=time.monotonic();world.tick(10);snap=world.get_snapshot();now=snap.timestamp.elapsed_seconds-origin;tr=a.get_transform();speed=a.get_velocity().length();ego=dict(**pose(tr),speed=speed)
            while not scans.empty():
                ts,st,raw=scans.get();points=world_points(st,raw,(-1000,1000,-1000,1000),ground_z=tr.location.z);tracker.ingest_points(ts,points);visibility_cloud=world_points(st,raw,(-1000,1000,-1000,1000),ground_z=tr.location.z,height_band=(-5.,5.))
            # 시험 관리만 보행자 실제 위치/출현 규칙을 사용한다.
            along=(cross.location.x-tr.location.x)*math.cos(angle)+(cross.location.y-tr.location.y)*math.sin(angle)
            if w and not manual and not started and 0<along<spec['trigger_gap']:
                started=True;result['events'].append(dict(event='시험 관리 랜덤 횡단 시작',sim_s=now))
            if w:
                wt=w.get_transform();lateral=(wt.location.x-cross.location.x)*normal[0]+(wt.location.y-cross.location.y)*normal[1]
                finished=started and (lateral < -3. if manual else lateral*spec['side']<-4.4)
                if manual:
                    _,command=next(walker_ui.controls())
                    if command.speed and not started:
                        started=True
                        result['events'].append(dict(event='방향키 보행 시작',sim_s=now))
                    w.apply_control(command)
                else:
                    w.apply_control(carla.WalkerControl(direction=carla.Vector3D(-normal[0]*spec['side'],-normal[1]*spec['side'],0),speed=spec['speed'] if started and not finished else 0.))
                gap=polygon_distance(rectangle(pose(tr),(2.4,1.08)),rectangle(pose(wt),(.35,.35)))
                result['minimum_gap_m']=min(result['minimum_gap_m'],gap)
                if gap<.4:raise RuntimeError('평가용 보행자 간격0.4m 미달')
            while not hits.empty():
                hit=hits.get()
                if hit['vehicle']=='W' and hit['type'].startswith('static.'):
                    result.setdefault('walker_environment_contacts',[]).append(hit)
                else:
                    result['collisions'].append(hit);raise RuntimeError('차량 충돌')
            steer,info=follower.update(tr.location.x,tr.location.y,math.radians(tr.rotation.yaw),now)
            if info['rear_path_error_m']>.5:raise RuntimeError('A 경로 이탈')
            # 관측 후보·자기 경로만 전달. spec/w/started/along은 입력하지 않는다.
            decision=guard.update(now,ego,tracker.tracks,route,follower.index,4.,fresh=tracker.latest is not None and snap.timestamp.elapsed_seconds-tracker.latest<.3,visibility_points=visibility_cloud)
            target=0. if decision['stop'] else min(4.,math.sqrt(max(0.,2*(info['remaining_m']-1))))
            if decision['stop']!=last_stop:
                result['events'].append(dict(event='센서 위험 제동' if decision['stop'] else '센서 경로 해소',sim_s=now,ids=decision['ids']));last_stop=decision['stop']
                if w and decision['stop']:
                    wp=w.get_location();matched=[]
                    for t in tracker.tracks:
                        if t['id'] not in decision['ids']:continue
                        distance=math.hypot(max(t['lo'][0]-wp.x,0,wp.x-t['hi'][0]),max(t['lo'][1]-wp.y,0,wp.y-t['hi'][1]))
                        if distance<.6:matched.append(t['id'])
                    result.setdefault('evaluation_only_candidate_matches',[]).append(dict(sim_s=now,walker_xy=[wp.x,wp.y],matched_ids=matched))
                if decision['stop'] and first_stop is None:first_stop=now
            resumed|=first_stop is not None and not decision['stop'] and speed>.5
            u=carla.VehicleControl(steer=steer,brake=1. if target==0 else min(.5,max(0.,(speed-target)*.3)),throttle=0. if target==0 or speed>target else min(.45,(target-speed)*.45));a.apply_control(u)
            row=dict(frame=snap.frame,sim_s=now,**pose(tr),speed_m_s=speed,target_speed_m_s=target,throttle=u.throttle,brake=u.brake,steer=steer,state='공통 경로 위험 정지' if decision['stop'] else '랜덤 보행자 시험 주행',sensor_reason=decision['reason'],lidar_age_s=None if tracker.latest is None else snap.timestamp.elapsed_seconds-tracker.latest)
            if manual:
                row.update(walker_x=wt.location.x,walker_y=wt.location.y,walker_command_m_s=command.speed,minimum_gap_m=gap)
            rows.append(row);monitor.publish(row,points,tracker.tracks,route,follower.index,decision=dict(active=decision['stop'],ids=decision['ids'],kind='random-path',source='전체 주변 추적'))
            world.get_spectator().set_transform(carla.Transform(carla.Location(x=tr.location.x-12*math.cos(angle),y=tr.location.y-12*math.sin(angle),z=tr.location.z+6),carla.Rotation(yaw=tr.rotation.yaw,pitch=-23)))
            if info['remaining_m']<1.2 and speed<.1:
                result.update(status='완료',sim_s=now,started=started,walker_cleared=finished,sensor_stop=first_stop,resumed=resumed);break
            if now>45:raise RuntimeError('완주 시간 초과')
            time.sleep(max(0.,1/30-(time.monotonic()-tick)))
        else:raise RuntimeError('벽시계 제한')
    except Exception:result['errors'].append(traceback.format_exc())
    finally:
        if walker_ui:walker_ui.close()
        if monitor:result['telemetry']=monitor.close(result['status'],result)
        result['criteria']=dict(route_completed=result['status']=='완료',no_vehicle_collision=not result['collisions'],clearance=absent or result['minimum_gap_m']>=.4,crossed=absent or result.get('walker_cleared',False),responded=absent or any(e['matched_ids'] for e in result.get('evaluation_only_candidate_matches',[])),resumed=absent or result.get('resumed',False),no_false_stop=not absent or not any(e['event']=='센서 위험 제동' for e in result['events']))
        result['all_criteria_passed']=all(result['criteria'].values()) and not result['errors']
        result['cleanup']=cleanup_owned(client,world,owned,original,out/'cleanup.json');world.get_spectator().set_transform(camera)
        if rows:
            with (out/'vehicles.csv').open('w') as f:
                writer=csv.DictWriter(f,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)
        (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(result,ensure_ascii=False,indent=2));return int(not result['all_criteria_passed'])

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--seed',type=int,default=1);p.add_argument('--absent',action='store_true');p.add_argument('--manual',choices=['west','crosswalk']);a=p.parse_args()
    if a.manual and a.absent:p.error('--manual과 --absent는 동시에 쓸 수 없습니다')
    raise SystemExit(run(a.output,a.seed,a.absent,a.manual))
