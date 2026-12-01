"""P4 뒤 어린이의 실제 가림과 보행 이동 확인. A는 정지한 관측용 차량이다.

Semantic LiDAR의 ID 라벨은 가림 평가에만 사용하며 A 자율 판단 시험이 아니다.
"""
import argparse
import csv
import json
from pathlib import Path
import queue
import struct
import time
import traceback
import carla
from carla_trial_cleanup import cleanup_owned
from cross_turn_encounter_trial import settings_values
from minimal_drive_stop import pose
from yongam_routes import rectangle
from t_junction_fixture import polygon_distance


def run(out):
    out.mkdir(parents=True,exist_ok=False);r=dict(status='실패',errors=[],collisions=[],support_contacts=[],scope='정지한 A에서 P4 뒤 어린이 가림·보행 평가; 자율 제동 아님')
    c=carla.Client('localhost',2000);c.set_timeout(5);w=c.get_world();original=w.get_settings();view=w.get_spectator().get_transform()
    owned=[];hits=queue.Queue();scans=queue.Queue();images=queue.Queue(maxsize=2);rows=[];cars={};minimum=1e9
    if original.synchronous_mode or any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in w.get_actors()):raise RuntimeError('기존 시험 존재')
    before=sorted(a.id for a in w.get_actors());settings_before=settings_values(w)
    try:
        s=w.get_settings();s.synchronous_mode=True;s.fixed_delta_seconds=.05;s.substepping=True;s.max_substep_delta_time=.01;s.max_substeps=10;w.apply_settings(s)
        for name,lane,distance,color in [('A',-1,51.7,'20,120,255'),('P4',-2,54.,'215,215,215')]:
            bp=w.get_blueprint_library().find('vehicle.audi.etron' if name=='P4' else 'vehicle.tesla.model3');bp.set_attribute('color',color)
            t=w.get_map().get_waypoint_xodr(4,lane,distance).transform;t.location.z+=.3
            a=w.try_spawn_actor(bp,t)
            if a is None:raise RuntimeError(name+' 생성 실패')
            owned.append((name,a));cars[name]=a;a.apply_control(carla.VehicleControl(brake=1,hand_brake=True))
        bp=w.get_blueprint_library().find('walker.pedestrian.0009')
        if not bp.has_attribute('age') or bp.get_attribute('age').as_str()!='child':raise RuntimeError('실제 어린이 속성 확인 실패')
        if bp.has_attribute('is_invincible'):bp.set_attribute('is_invincible','false')
        p=w.get_map().get_waypoint_xodr(4,-2,54.).transform.location
        ramp_bp=w.get_blueprint_library().find('static.prop.mesh');ramp_bp.set_attribute('mesh_path','/Game/Carla/Static/SideWalk/ParkingParts/SM_accessRamp.SM_accessRamp');ramp_bp.set_attribute('scale','1');ramp_bp.set_attribute('role_name','retreat_probe_ramp')
        ramp=w.spawn_actor(ramp_bp,carla.Transform(carla.Location(x=p.x-5.,y=-6.6,z=.154),carla.Rotation(roll=3.7)));owned.append(('ramp',ramp))
        child=w.try_spawn_actor(bp,carla.Transform(carla.Location(x=p.x-5.,y=-7.2,z=1.),carla.Rotation(yaw=90)))
        if child is None:raise RuntimeError('어린이 생성 실패')
        owned.append(('W',child));child.apply_control(carla.WalkerControl(speed=0));r['walker']=dict(model=child.type_id,age=bp.get_attribute('age').as_str(),attributes=dict(child.attributes))
        for name,a in [*cars.items(),('W',child)]:
            sensor=w.spawn_actor(w.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=a);owned.append((name+'_collision',sensor))
            sensor.listen(lambda e,n=name:hits.put(dict(actor=n,frame=e.frame,other=e.other_actor.id,type=e.other_actor.type_id)))
        bp=w.get_blueprint_library().find('sensor.lidar.ray_cast_semantic')
        config=dict(channels='32',range='45',points_per_second='64000',rotation_frequency='10',upper_fov='5',lower_fov='-35',sensor_tick='0')
        for k,v in config.items():bp.set_attribute(k,v)
        lidar=w.spawn_actor(bp,carla.Transform(carla.Location(z=2.2)),attach_to=cars['A']);owned.append(('evaluation_lidar',lidar));lidar.listen(lambda d:scans.put(('near',d.frame,d.timestamp,bytes(d.raw_data))))
        far=w.spawn_actor(bp,carla.Transform(carla.Location(x=-49.3,y=-1.65,z=2.2),carla.Rotation(yaw=180)));owned.append(('far_evaluation_lidar',far));far.listen(lambda d:scans.put(('far',d.frame,d.timestamp,bytes(d.raw_data))))
        cam_transform=carla.Transform(carla.Location(x=-60,y=1,z=2.5),carla.Rotation(yaw=-155,pitch=-8))
        bp=w.get_blueprint_library().find('sensor.camera.rgb')
        for k,v in dict(image_size_x='640',image_size_y='360',fov='90',sensor_tick='.2').items():bp.set_attribute(k,v)
        cam=w.spawn_actor(bp,cam_transform);owned.append(('preview_camera',cam));cam.listen(lambda d:images.put_nowait(d) if not images.full() else None)
        for _ in range(40):w.tick(5);time.sleep(.02)
        first=w.get_snapshot().timestamp.elapsed_seconds;start=pose(child.get_transform());r.update(initial_W=start,initial_A=pose(cars['A'].get_transform()),initial_P4=pose(cars['P4'].get_transform()),lidar=config)
        visible_saved=False;finished=False;phase='WAIT';look_at=None;return_at=None
        print('보행 확인: 정지한 A와 SUV 뒤 어린이. 차선 접근 후 A 쪽을 보고 원래 보도로 복귀.',flush=True)
        for _ in range(440):
            w.tick(5);snapshot=w.get_snapshot();now=snapshot.timestamp.elapsed_seconds-first;loc=child.get_location()
            if phase=='WAIT' and now>=3:phase='OUT'
            if phase=='OUT' and loc.y>=-1.85:phase='LOOK';look_at=now
            if phase=='LOOK' and now-look_at>=.4:phase='RETURN';return_at=now
            if phase=='RETURN' and loc.y<=-7.2:phase='DONE'
            direction=carla.Vector3D(0,1,0) if phase=='OUT' else carla.Vector3D(1,0,0) if phase=='LOOK' else carla.Vector3D(0,-1,0)
            speed=2.0 if phase in ('OUT','RETURN') else .25 if phase=='LOOK' else 0.
            child.apply_control(carla.WalkerControl(direction=direction,speed=speed))
            count=None
            while not scans.empty():
                source,frame,ts,raw=scans.get_nowait();count=sum(p[4]==child.id for p in struct.iter_unpack('<ffffII',raw))
                rows.append(dict(source=source,phase=phase,sim_s=ts-first,frame=frame,W_id_returns=count,**pose(child.get_transform())))
            box=child.bounding_box;wp=rectangle(pose(child.get_transform()),(box.extent.x,box.extent.y),(box.location.x,box.location.y))
            for a in cars.values():
                b=a.bounding_box;poly=rectangle(pose(a.get_transform()),(b.extent.x,b.extent.y),(b.location.x,b.location.y));minimum=min(minimum,polygon_distance(wp,poly))
            while not hits.empty():
                hit=hits.get_nowait()
                if hit['actor']=='W' and hit['other']==ramp.id:r['support_contacts'].append(dict(**hit,W_pose=pose(child.get_transform()),classification='알려진 경사로 보행 접촉'))
                else:r['collisions'].append(hit)
            if r['collisions'] or minimum<.3:raise RuntimeError('보행 중 차량/기타 충돌 또는 차체 간격 검사 실패')
            if now<3:w.get_spectator().set_transform(carla.Transform(carla.Location(x=-43,y=-1.65,z=5),carla.Rotation(yaw=180,pitch=-15)))
            elif loc.y>-3.5:w.get_spectator().set_transform(cam_transform)
            latest=None
            while not images.empty():latest=images.get_nowait()
            if not visible_saved and loc.y>-2.5 and latest is not None:latest.save_to_disk(str(out/'child-emerged.png'));visible_saved=True
            if now>11 and phase=='DONE':finished=True;break
            time.sleep(.035)
        hidden=[x['W_id_returns'] for x in rows if x['source']=='far' and 1<=x['sim_s']<3]
        seen=[x for x in rows if x['source']=='near' and x['sim_s']>=3 and x['W_id_returns']>0]
        r.update(hidden_scan_count=len(hidden),hidden_max_returns=max(hidden,default=None),first_visible_sim_s=seen[0]['sim_s'] if seen else None,
                 visible_scan_count=len(seen),min_child_body_gap_m=minimum,final_W=pose(child.get_transform()),walk_completed=finished,return_at=return_at,returned_sidewalk_visible_scans=sum(x['source']=='near' and x['phase']=='DONE' and x['W_id_returns']>0 for x in rows))
        if not finished or not hidden or max(hidden)!=0 or len(seen)<3 or r['returned_sidewalk_visible_scans']<3:raise RuntimeError('가림·출현·보행 완료 기준 미달')
        r['status']='어린이 가림·차선 접근·차량 확인·실제 보도 복귀 확인';r['walk_scope']='중앙선을 건너지 않고 원래 보도로 복귀. 경사로로 연석 연결.'
    except Exception:r['errors'].append(traceback.format_exc());print(r['errors'][-1],flush=True)
    finally:
        try:
            r['cleanup']=cleanup_owned(c,w,owned,original,out/'cleanup-stages.json');w.get_spectator().set_transform(view)
            r['actor_ids_restored']=sorted(a.id for a in w.get_actors())==before;r['settings_restored']=settings_values(w)==settings_before;r['server_alive']=c.get_server_version()=='0.9.15'
        except Exception:r['errors'].append(traceback.format_exc())
        while not hits.empty():r['collisions'].append(hits.get_nowait())
        if rows:
            with (out/'visibility.csv').open('x',newline='') as f:
                writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        if r['errors'] or r['collisions']:r['status']='실패'
        (out/'summary.json').write_text(json.dumps(r,ensure_ascii=False,indent=2));(out/'executed_yongam_retreat_probe.py').write_bytes(Path(__file__).read_bytes())
    print(r['status'],out,flush=True);return int(r['status']=='실패')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);raise SystemExit(run(p.parse_args().output))
