"""두 도로의 랜덤 보행자 단독 시험. 기존 발표용 시나리오는 변경하지 않는다."""
import argparse
from collections import deque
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
from yongam_route_preview import RoutePreview
from yongam_snow_lidar_trial import ATTENUATION, DEMO_FRACTION
from yongam_snow_scene import FallingSnow, SnowLidar
from t_junction_fixture import polygon_distance

PARKED_SNOW_SPEED_M_S = 4.7

ROI = (-1000., 1000., -1000., 1000.)


def run(out,seed,absent=False,manual=None,native_ui=False,*,snow_mode=None,snow_seed=72,
        parked_speed_m_s=PARKED_SNOW_SPEED_M_S):
    if not math.isfinite(parked_speed_m_s) or not 0 < parked_speed_m_s <= 6.:
        raise ValueError('정차 밴 시험 목표 속도는 0 초과 6m/s 이하여야 합니다')
    out.mkdir(parents=True,exist_ok=False);rng=random.Random(seed)
    manual_input = manual is not None and not absent
    parked_control = manual == 'west' and absent
    sources=['random_pedestrian_trial.py','route_obstacle_guard.py','yongam_lidar_follow.py','lidar_tracking.py']
    if manual_input:sources.append('yongam_manual_walker.py')
    if native_ui:sources.extend(('yongam_walker_native.py','yongam_walker_gtk.py','yongam_route_preview.py','lidar_display_box.py'))
    snow = SnowLidar(out, snow_mode, snow_seed) if snow_mode else None
    if snow:
        sources.extend(('yongam_snow_lidar_trial.py','lidar_snow_optics.py','yongam_snow_scene.py','serve_yongam_monitor.py'))
        if snow.surface_filter:
            sources.append('lidar_neighbor_filter.py')
    for name in sources:
        source=Path(__file__).with_name(name);(out/('executed_'+name)).write_bytes(source.read_bytes())
    spec=dict(seed=seed,road=rng.choice([3,4]),cross_s=rng.uniform(28,35),side=rng.choice([-1,1]),speed=rng.uniform(1.5,3.5),trigger_gap=rng.uniform(13,18),absent=absent)
    if manual:
        spec.update(road=1 if manual=='crosswalk' else 4, cross_s=3. if manual=='crosswalk' else 58.2)
    result=dict(input_mode='parked_control' if parked_control else 'manual' if manual_input else 'scheduled',spec=spec,status='실패',errors=[],collisions=[],events=[],minimum_gap_m=None if absent else 1e9)
    if snow:
        result['snow'] = snow.stats
    client=carla.Client('localhost',2000);client.set_timeout(10);world=client.get_world();m=world.get_map();original=world.get_settings();camera=world.get_spectator().get_transform();owned=[];scans=queue.Queue();hits=queue.Queue();rows=[];monitor=None;walker_ui=None
    if native_ui:result['manual_ui']='gtk'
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
        if native_ui:
            from yongam_walker_native import NativeWalker
            walker_ui = NativeWalker(world, (w,), owned, initial_yaws=(math.degrees(angle)-90,))
        elif manual_input:
            from yongam_manual_walker import ManualWalker
            walker_ui=ManualWalker(world,(w,),owned,8767,initial_yaws=(math.degrees(angle)-90,))
        for name,v in [('A',a)]+([('W',w)] if w else []):
            s=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=v);owned.append((name+'_collision',s));s.listen(lambda e,n=name:hits.put(dict(vehicle=n,frame=e.frame,type=e.other_actor.type_id,other_id=e.other_actor.id)))
        bp=world.get_blueprint_library().find('sensor.lidar.ray_cast')
        lidar_setup=dict(channels=32,range=45,points_per_second=128000,rotation_frequency=10,upper_fov=5,lower_fov=-35,
                         noise_stddev=0,dropoff_general_rate=0)
        if snow:
            lidar_setup.update(points_per_second=96000, dropoff_zero_intensity=0, atmosphere_attenuation_rate=ATTENUATION)
        for k,v in lidar_setup.items():bp.set_attribute(k,str(v))
        sensor=world.spawn_actor(bp,carla.Transform(carla.Location(z=2.2)),attach_to=a);owned.append(('LiDAR',sensor));sensor.listen(lambda d:scans.put((d.frame,d.timestamp,d.transform,bytes(d.raw_data))))
        monitor=Telemetry(out)
        scenario = None
        if parked_control:
            scenario = dict(demo='walker', title='정차 차량만 · 보행자 없음')
        elif manual_input:
            scenario = dict(demo='walker', title='정차 차량 뒤 수동 보행자' if manual=='west' else '교차로 수동 보행자')
        free_speed = (parked_speed_m_s if manual == 'west' else 2.6) if snow else 4.
        if snow:
            scenario.update(snow_mode=snow_mode, snow_fraction=snow.stats['fraction'], optical_profile=snow.profile, snow_point_support=True, snow_switch=True,
                            free_speed_m_s=free_speed,
                            walker_section=manual)
        monitor.configure(route=route,sensor=lidar_setup,scenario=scenario)
        if native_ui:
            monitor.write(dict(run_id=out.name,mode='waiting',phase='보행자 창에서 주행 시작을 눌러주세요',
                               metadata=monitor.metadata))
            a.apply_control(carla.VehicleControl(brake=1.))
            world.get_spectator().set_transform(carla.Transform(
                carla.Location(x=first['x']-12*math.cos(angle), y=first['y']-12*math.sin(angle), z=first['z']+6),
                carla.Rotation(yaw=first['yaw'], pitch=-23)))
            deadline = time.monotonic() + 300
            print('보행자 창의 주행 시작 버튼 또는 Enter 입력 대기 중', flush=True)
            while not walker_ui.ready:
                if time.monotonic() >= deadline:
                    raise RuntimeError('보행자 창 주행 시작 입력 대기 시간 초과')
                tick = time.monotonic()
                world.tick(10)
                while not scans.empty():scans.get_nowait()
                next(walker_ui.controls())
                time.sleep(max(0., .05 - (time.monotonic() - tick)))
            print('수동 보행자 주행 시작', flush=True)
        else:
            for _ in range(90):world.tick(10)
        geo=steering_geometry(a.get_physics_control(),a.get_transform(),a.bounding_box);follower=RouteFollower(route,geo['wheelbase_m'],geo['rear_x_m'],geo['max_angle_deg'])
        tracker=WestLidar(roi=ROI,max_velocity=20.,merge_gap=None if snow else .65,
                          require_edge_motion=manual=='west',point_support=bool(snow),display_tracking=bool(snow))
        guard=RouteObstacleGuard(point_support=bool(snow), roadside_clearance=bool(snow) and manual=='west')
        restart_caution_until = -math.inf
        route_preview = RoutePreview(world) if native_ui else None
        snowflakes = FallingSnow(snow_seed) if snow else None
        result['free_speed_m_s'] = free_speed
        entered_from_van = False
        origin=world.get_snapshot().timestamp.elapsed_seconds;started=False;finished=False;last_stop=False;resumed=False;first_stop=None;points=[];wall=time.monotonic()
        visibility_scans = deque(maxlen=3 if snow or manual=='west' else 1)
        while time.monotonic()-wall<90:
            tick=time.monotonic();world.tick(10);snap=world.get_snapshot();now=snap.timestamp.elapsed_seconds-origin;tr=a.get_transform();speed=a.get_velocity().length();ego=dict(**pose(tr),speed=speed)
            if snow and snap.frame % 3 == 1 and snow.poll(now):
                visibility_scans.clear()
                tracker.window.clear()
                tracker.last_update = -math.inf
            while not scans.empty():
                frame,ts,st,raw=scans.get()
                if snow:
                    cloud = snow.process(frame, st, raw, ROI, ground_z=tr.location.z)
                    points = [p for p in cloud if tr.location.z + .42 < p[2] < tr.location.z + 2.3]
                else:
                    points = world_points(st,raw,ROI,ground_z=tr.location.z)
                    cloud = world_points(st,raw,ROI,ground_z=tr.location.z,height_band=(-5.,5.))
                tracker.ingest_points(ts,points)
                visibility_scans.append((ts, cloud))
            # 30 Hz 측정에서 10 Hz LiDAR 한 바퀴는 세 조각이다.
            # 서쪽의 재출발 판단에는 짧게 남겨둔 세 조각의 실제 반사점을 모두 쓴다.
            stamp = snap.timestamp.elapsed_seconds
            if snow or manual=='west' and speed<.1:
                visibility_cloud = [pt for ts, cloud in visibility_scans if -.001 <= stamp-ts <= .11 for pt in cloud]
            else:
                visibility_cloud = visibility_scans[-1][1] if visibility_scans else []
            # 시험 관리만 보행자 실제 위치/출현 규칙을 사용한다.
            along=(cross.location.x-tr.location.x)*math.cos(angle)+(cross.location.y-tr.location.y)*math.sin(angle)
            if w and not manual and not started and 0<along<spec['trigger_gap']:
                started=True;result['events'].append(dict(event='시험 관리 랜덤 횡단 시작',sim_s=now))
            if w:
                wt=w.get_transform();lateral=(wt.location.x-cross.location.x)*normal[0]+(wt.location.y-cross.location.y)*normal[1]
                finished=started and (lateral < -3. if manual else lateral*spec['side']<-4.4)
                if snow and manual == 'west':
                    entered_from_van |= started and lateral < offset - 1.5
                    finished = entered_from_van and lateral >= offset - .55
                if manual:
                    _,command=next(walker_ui.controls())
                    if command.speed and not started:
                        started=True
                        result['events'].append(dict(event='방향키 보행 시작',sim_s=now))
                        result['first_input_s'] = now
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
            decision=guard.update(now,ego,tracker.tracks,route,follower.index,free_speed,fresh=tracker.latest is not None and snap.timestamp.elapsed_seconds-tracker.latest<.3,visibility_points=visibility_cloud)
            target=min(free_speed,math.sqrt(max(0.,2*(info['remaining_m']-1))))
            if decision['stop']:
                target = min(target, decision.get('inspection_m_s', 0.))
            elif snow and manual == 'west' and parked_speed_m_s > 3.8:
                if last_stop:
                    restart_caution_until = now + .9
                if now < restart_caution_until:
                    target = min(target, 1.8)
            if route_preview is not None:
                route_preview.draw(now, route, follower.index, ego,
                                   'stop' if decision['stop'] and target == 0. else
                                   'slow' if target < free_speed - .1 else 'drive',
                                   tracks=tracker.tracks if snow else (), focus_ids=decision['ids'],
                                   show_context=bool(snow), context_min_hits=3, compact_context=bool(snow),
                                   projection_time=stamp if snow else None)
            changed = decision['stop'] != last_stop
            if changed:
                result['events'].append(dict(event='센서 위험 제동' if decision['stop'] else '센서 경로 해소',sim_s=now,ids=decision['ids']));last_stop=decision['stop']
                if decision['stop'] and first_stop is None:first_stop=now
            check_brake = (changed if snow is None else
                           started and target == 0. and 'walker_brake_s' not in result)
            if w and decision['stop'] and check_brake:
                wp=wt.location;matched=[]
                for t in tracker.tracks:
                    if t['id'] not in decision['ids'] or snow and not t.get('observed'):continue
                    distance=math.hypot(max(t['lo'][0]-wp.x,0,wp.x-t['hi'][0]),max(t['lo'][1]-wp.y,0,wp.y-t['hi'][1]))
                    if distance<.6:matched.append(t['id'])
                if changed or matched:
                    result.setdefault('evaluation_only_candidate_matches',[]).append(dict(sim_s=now,walker_xy=[wp.x,wp.y],matched_ids=matched))
                if snow and matched and target == 0.:
                    result.setdefault('walker_brake_s',now)
            response_at = result.get('walker_brake_s') if snow else first_stop
            if response_at is not None and not decision['stop'] and speed>.5:
                resumed = True
                if snow:
                    result.setdefault('walker_resume_s',now)
            if snow and finished:
                result.setdefault('walker_clear_s',now)
            u=carla.VehicleControl(steer=steer,brake=1. if target==0 else min(.5,max(0.,(speed-target)*.3)),throttle=0. if target==0 or speed>target else min(.45,(target-speed)*.45));a.apply_control(u)
            row=dict(frame=snap.frame,sim_s=now,**pose(tr),speed_m_s=speed,target_speed_m_s=target,throttle=u.throttle,brake=u.brake,steer=steer,state='공통 경로 위험 정지' if decision['stop'] else '랜덤 보행자 시험 주행',sensor_reason=decision['reason'],lidar_age_s=None if tracker.latest is None else snap.timestamp.elapsed_seconds-tracker.latest)
            if manual_input:
                row.update(walker_x=wt.location.x,walker_y=wt.location.y,walker_command_m_s=command.speed,minimum_gap_m=gap)
            rows.append(row)
            evaluation = dict(current_gap_m=gap, min_body_gap_m=result['minimum_gap_m'],
                              gap_threshold_m=.4, walker_command_m_s=command.speed,
                              first_input_s=result.get('first_input_s')) if manual_input else None
            if snow:
                if evaluation is None:
                    evaluation = {}
                evaluation.update(snow.monitor_fields(), walker_brake_s=result.get('walker_brake_s'),
                                  walker_clear_s=result.get('walker_clear_s'), walker_resume_s=result.get('walker_resume_s'))
            monitor.publish(row, visibility_cloud if snow else points, tracker.tracks, route, follower.index,
                            decision=dict(active=decision['stop'], ids=decision['ids'], kind='random-path',
                                          label='예정 경로 겹침', source='전체 주변 추적'),
                            evaluation=evaluation, projection_time=stamp if snow else None)
            view = carla.Transform(carla.Location(x=tr.location.x-12*math.cos(angle),y=tr.location.y-12*math.sin(angle),z=tr.location.z+6),carla.Rotation(yaw=tr.rotation.yaw,pitch=-23))
            world.get_spectator().set_transform(view)
            if snowflakes and snap.frame % 2 == 0:
                snow.stats['visible_snow_samples'] += snowflakes.draw(world.debug, view, now, (snap.frame//2)%2)
            if info['remaining_m']<1.2 and speed<.1:
                result.update(status='완료',sim_s=now,started=started,walker_cleared=finished,sensor_stop=first_stop,resumed=resumed);break
            if now>45:raise RuntimeError('완주 시간 초과')
            time.sleep(max(0.,1/30-(time.monotonic()-tick)))
        else:raise RuntimeError('벽시계 제한')
    except Exception:result['errors'].append(traceback.format_exc())
    finally:
        if walker_ui:walker_ui.close()
        result['criteria']=dict(route_completed=result['status']=='완료',no_vehicle_collision=not result['collisions'],clearance=absent or result['minimum_gap_m']>=.4,crossed=absent or result.get('walker_cleared',False),responded=absent or any(e['matched_ids'] for e in result.get('evaluation_only_candidate_matches',[])),resumed=absent or result.get('resumed',False),no_false_stop=not absent or not any(e['event']=='센서 위험 제동' for e in result['events']))
        if snow:
            result['criteria']['responded'] = absent or 'walker_brake_s' in result
            stats = snow.stats
            if stats['packets']:
                stats['mean_packet_processing_ms'] = stats['processing_total_ms'] / stats['packets']
        result['all_criteria_passed']=all(result['criteria'].values()) and not result['errors']
        if monitor:
            minimum = result['minimum_gap_m']
            if minimum == 1e9:
                minimum = None
            evaluation = dict(min_body_gap_m=minimum, gap_threshold_m=.4,
                              response_verified=result['criteria']['responded'],
                              resumed=result.get('resumed',False)) if manual_input else None
            if snow:
                if evaluation is None:
                    evaluation = {}
                evaluation.update(snow.monitor_fields())
            phase = result['status']
            if phase == '완료':
                if parked_control:
                    phase = '주행 완료 · 불필요한 정지 없음' if result['criteria']['no_false_stop'] else '주행 완료 · 정차 차량 대조에서 제동'
                elif manual_input:
                    phase = '주행 완료 · 보행자 제동 및 재출발 확인' if result['all_criteria_passed'] else '주행 완료 · 평가 기준 미통과'
            result['telemetry']=monitor.close(phase,result,evaluation=evaluation)
        result['cleanup']=cleanup_owned(client,world,owned,original,out/'cleanup.json');world.get_spectator().set_transform(camera)
        if rows:
            with (out/'vehicles.csv').open('w') as f:
                writer=csv.DictWriter(f,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)
        (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(result,ensure_ascii=False,indent=2));return int(not result['all_criteria_passed'])

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--seed',type=int,default=1);p.add_argument('--absent',action='store_true');p.add_argument('--manual',choices=['west','crosswalk']);p.add_argument('--native-ui',action='store_true');p.add_argument('--parked-control',action='store_true',help='서쪽 보행자 시험 위치에 정차 차량만 배치해 불필요한 제동을 점검')
    p.add_argument('--snow-mode', choices=('raw','hybrid'), help='수동 보행자 장면에 합성 눈 적용')
    p.add_argument('--snow-seed', type=int, default=72)
    p.add_argument('--parked-speed-m-s', type=float, help='정차 밴 눈 시연의 목표 접근 속도(m/s)')
    a=p.parse_args()
    if a.parked_speed_m_s is not None and (a.manual != 'west' or not a.snow_mode
                                         or not 0 < a.parked_speed_m_s <= 6.):
        p.error('--parked-speed-m-s는 정차 밴 눈 시연에서 0 초과 6 이하로 입력하세요')
    if a.snow_mode and (not a.manual or not a.native_ui):
        p.error('--snow-mode에는 --manual과 --native-ui를 함께 입력하세요')
    if a.parked_control:
        if a.manual or a.absent or a.native_ui:p.error('--parked-control은 단독으로 사용하세요')
        raise SystemExit(run(a.output,a.seed,absent=True,manual='west'))
    if a.manual and a.absent:p.error('--manual과 --absent는 동시에 쓸 수 없습니다')
    if a.native_ui and not a.manual:p.error('--native-ui에는 --manual을 함께 입력하세요')
    raise SystemExit(run(a.output,a.seed,a.absent,a.manual,a.native_ui,snow_mode=a.snow_mode,snow_seed=a.snow_seed,
                         parked_speed_m_s=PARKED_SNOW_SPEED_M_S if a.parked_speed_m_s is None else a.parked_speed_m_s))
