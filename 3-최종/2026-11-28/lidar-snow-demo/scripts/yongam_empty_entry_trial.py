"""빈 중앙 교차로 단독 폐루프 시험. 전체 시연/맞은편 위험 대응 성공과 구분."""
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
from minimal_drive_stop import pose
from cross_turn_encounter_trial import settings_values
from carla_trial_cleanup import cleanup_owned
from t_junction_passage_test import steering_geometry
from turn_route_follower import RouteFollower
from yongam_routes import build_route,rectangle,road_contains
from yongam_complete_support import expand
from yongam_entry_guard import EntryGuard
from yongam_lidar_follow import WestLidar,world_points
from yongam_telemetry import Telemetry

ROOT=Path(__file__).resolve().parents[1]


def run(out,config):
    out.mkdir(parents=True,exist_ok=False);cfg=json.loads(config.read_text())
    result=dict(status='실패',scope='빈 중앙 교차로 A 한 대 접근·좌회전 단독 시험',scenario_config=cfg,errors=[],collisions=[],motion_completed=False)
    w=None;original=None;camera=None;owned=[];rows=[];monitor=None;maximum_error=0.;scans=queue.Queue(maxsize=128);drops=[];hits=queue.Queue()
    try:
        c=carla.Client('localhost',2000);c.set_timeout(10);w=c.get_world();m=w.get_map()
        text=(ROOT/cfg['map_file']).read_text()
        if hashlib.sha256(m.to_opendrive().encode()).hexdigest()!=hashlib.sha256(text.encode()).hexdigest():raise RuntimeError('맵 불일치')
        if w.get_settings().synchronous_mode or any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in w.get_actors()):raise RuntimeError('다른 시험 실행 중')
        original=w.get_settings();camera=w.get_spectator().get_transform();result.update(actor_ids_before=sorted(a.id for a in w.get_actors()),settings_before=settings_values(w))
        dt=cfg.get('fixed_delta_s',1/30);settings=w.get_settings();settings.synchronous_mode=True;settings.fixed_delta_seconds=dt;settings.substepping=True;settings.max_substep_delta_time=.01;settings.max_substeps=10;w.apply_settings(settings)
        raw=build_route(m,'A',25,end_s_override=88);p=raw[0];bp=w.get_blueprint_library().find('vehicle.tesla.model3');bp.set_attribute('color','20,120,255');bp.set_attribute('role_name','yongam_empty_entry_A')
        v=w.spawn_actor(bp,carla.Transform(carla.Location(x=p['x'],y=p['y'],z=p['z']+.3),carla.Rotation(yaw=p['yaw'])));owned.append(('A',v));v.apply_control(carla.VehicleControl(brake=1))
        sensor=w.spawn_actor(w.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=v);owned.append(('collision',sensor));sensor.listen(lambda e:hits.put(dict(frame=e.frame,type=e.other_actor.type_id)))
        bp=w.get_blueprint_library().find('sensor.lidar.ray_cast');spec=dict(channels='32',range='45',points_per_second='128000',rotation_frequency='10',upper_fov='5',lower_fov='-35',noise_stddev='0',dropoff_general_rate='0.0',sensor_tick='0')
        for k,value in spec.items():bp.set_attribute(k,value)
        sensor=w.spawn_actor(bp,carla.Transform(carla.Location(z=2.2)),attach_to=v);owned.append(('lidar',sensor))
        def callback(d):
            try:scans.put_nowait((d.timestamp,d.transform,bytes(d.raw_data)))
            except queue.Full:drops.append(d.frame)
        sensor.listen(callback)
        for _ in range(40):w.tick(10)
        geo=steering_geometry(v.get_physics_control(),v.get_transform(),v.bounding_box);route=[]
        for p in expand(m,'A',raw,rear_x=geo['rear_x_m']):
            route.append(p)
            if p['road_id']==4 and p['s']>=25:break
        follower=RouteFollower(route,geo['wheelbase_m'],geo['rear_x_m'],geo['max_angle_deg'],lookahead=1.8)
        line=m.get_waypoint_xodr(1,1,cfg['entry_stop_line_s']).transform.location.y
        guard=EntryGuard(stop_front_y=line+cfg.get('entry_stop_margin_m',.25),empty_confirmation_s=.6)
        perception=WestLidar(roi=(-8.,8.,-55.,50.));first=w.get_snapshot().timestamp.elapsed_seconds;wall=time.monotonic();moving=False;unnecessary_stop=False;minimum_speed=None;clear_at=None;events=[]
        monitor=Telemetry(out);monitor.configure(sensor=spec,route=route,stop_line=line);monitor.metadata['algorithm']='empty-entry-current'
        with (out/'vehicles.csv').open('x',newline='') as file:
            writer=None
            while time.monotonic()-wall<120:
                begin=time.monotonic();w.tick(10);snap=w.get_snapshot();now=snap.timestamp.elapsed_seconds-first
                if now>45:raise RuntimeError('빈 교차로 통과 시간초과')
                while not scans.empty():
                    ts,tr,raw=scans.get_nowait();perception.ingest_points(ts,world_points(tr,raw,(-160.,160.,-180.,110.),ground_z=tr.location.z-2.2))
                if drops:raise RuntimeError('LiDAR 큐 누락')
                age=None if perception.latest is None else snap.timestamp.elapsed_seconds-perception.latest
                if age is None or age>.3:raise RuntimeError('LiDAR 측정 지연')
                pp=pose(v.get_transform());speed=v.get_velocity().length();steer,info=follower.update(pp['x'],pp['y'],math.radians(pp['yaw']),now);maximum_error=max(maximum_error,info['rear_path_error_m'])
                poly=rectangle(pp,(v.bounding_box.extent.x,v.bounding_box.extent.y),(v.bounding_box.location.x,v.bounding_box.location.y))
                if maximum_error>.5 or not all(road_contains(m,*q) for q in poly):raise RuntimeError('빈 교차로 차체/경로 이탈')
                if not hits.empty():raise RuntimeError('충돌 이벤트')
                free=3.4 if route[min(follower.index,len(route)-1)]['road_id']==102 else 4.
                d=guard.update(now,dict(x=pp['x'],y=pp['y'],speed=speed),perception.tracks,free,observation_valid=age<=.2)
                if guard.allowed and clear_at is None:
                    clear_at=now;events.append(dict(event='일반 라이다 근거리 접근 후보 없음 확인·좌회전',sim_s=now))
                if speed>.5:moving=True
                if moving and not guard.allowed:
                    minimum_speed=speed if minimum_speed is None else min(minimum_speed,speed)
                    if speed<.1:unnecessary_stop=True
                final=info['remaining_m']<.25;target=0. if final else min(d['target_m_s'],math.sqrt(2.*max(0.,info['remaining_m']-.1)))
                u=carla.VehicleControl(steer=steer,manual_gear_shift=True,gear=1)
                if target<=0:u.brake=1.
                elif speed>target+.15:u.brake=min(.35,max(.08,.22*(speed-target)))
                else:u.throttle=max(.06,min(.45,.45*(target-speed)))
                v.apply_control(u)
                gap=min(q[1] for q in poly)-line if not guard.allowed else None
                row=dict(frame=snap.frame,sim_s=now,vehicle='A',**pp,speed_m_s=speed,target_speed_m_s=target,throttle=u.throttle,brake=u.brake,steer=u.steer,state='빈 교차로 좌회전' if guard.allowed else '빈 교차로 시야 확인 접근',sensor_reason=d['reason'],lidar_age_s=age)
                if writer is None:writer=csv.DictWriter(file,fieldnames=list(row));writer.writeheader()
                writer.writerow(row);rows.append(row)
                monitor.publish(row,lambda:[p for _,pts in perception.window for p in pts],perception.tracks,route,follower.index,events,decision=dict(active=False,ids=[],kind='empty',label='비출현 확인',source='교차로 추적'),evaluation=dict(collisions=0,stop_line_gap_m=gap,min_body_gap_m=None,lidar_dropped=len(drops)))
                a=math.radians(pp['yaw']);w.get_spectator().set_transform(carla.Transform(carla.Location(x=pp['x']-12*math.cos(a),y=pp['y']-12*math.sin(a),z=pp['z']+6),carla.Rotation(yaw=pp['yaw'],pitch=-23)))
                if final and speed<.1:
                    result.update(status='빈 교차로 단독 좌회전 완료',motion_completed=True,whole_sim_s=now,empty_confirmed=guard.empty_confirmed,clear_at=clear_at,unnecessary_yield_stop=unnecessary_stop,min_speed_before_release_m_s=minimum_speed)
                    break
                time.sleep(max(0.,dt-(time.monotonic()-begin)))
            else:raise RuntimeError('빈 교차로 실제시간 제한')
    except (Exception,KeyboardInterrupt):result['errors'].append(traceback.format_exc())
    finally:
        while not hits.empty():result['collisions'].append(hits.get_nowait())
        if w is not None and original is not None:
            try:
                result['cleanup']=cleanup_owned(c,w,owned,original,out/'cleanup-stages.json');w.get_spectator().set_transform(camera)
                result.update(actor_ids_after=sorted(a.id for a in w.get_actors()),settings_after=settings_values(w))
            except Exception:result['errors'].append(traceback.format_exc())
        if result['errors'] or result['collisions']:result['status']='실패';result['motion_completed']=False
        result['max_rear_error_m']=maximum_error;result['min_body_gap_m']=None
        if monitor is not None:result['telemetry']=monitor.close(result['status'],result=result)
        passed=result['motion_completed'] and result.get('empty_confirmed') and not result.get('unnecessary_yield_stop')
        (out/'verified-empty-entry.json').write_text(json.dumps(dict(all_criteria_passed=bool(passed),scope='빈 중앙교차로 단독 접근·좌회전만 검증. 전체 장면 성공 아님.'),ensure_ascii=False,indent=2))
        (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));(out/'executed_yongam_empty_entry_trial.py').write_bytes(Path(__file__).read_bytes())
    print(result['status'],out,flush=True)
    if result['errors']:print(result['errors'][-1],flush=True)
    return int(not result['motion_completed'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--config',type=Path,required=True);a=p.parse_args();raise SystemExit(run(a.output,a.config))
