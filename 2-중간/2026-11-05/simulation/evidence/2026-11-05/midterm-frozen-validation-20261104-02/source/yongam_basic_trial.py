"""용암 새 맵의 위험 없는 단일 차량 주행. 다른 객체·센서 판단은 후속 단계."""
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
from t_junction_geometry import curve_scale
from yongam_routes import build_route,rectangle,road_contains

ROOT=Path(__file__).resolve().parents[1]


def run(out,name):
    out.mkdir(parents=True,exist_ok=False)
    result=dict(status='실패',scope=f'용암 후보 맵 {name} 단독 물리 주행',errors=[],cleanup={},collisions=[],
                config=dict(fixed_delta_s=.05,target_speed_m_s=2,max_speed_m_s=3,
                max_rear_error_m=.5,wall_limit_s=150,stop_speed_m_s=.1,stop_hold_s=1),
                visual_confirmation='사용자 확인 전',road_check='차체 표본의 지도 주행영역 포함 검사; 연석 메시의 완전 검증 아님')
    world=None;vehicle=None;original=None;camera=None;owned=[];rows=[];events=queue.Queue()
    sensor_frames=queue.Queue(maxsize=4)
    try:
        c=carla.Client('localhost',2000);c.set_timeout(10);world=c.get_world();m=world.get_map()
        expected=(ROOT/'maps/yongam-v1/yongam_map.xodr').read_text()
        if hashlib.sha256(m.to_opendrive().encode()).hexdigest()!=hashlib.sha256(expected.encode()).hexdigest():
            # CARLA가 헤더를 직렬화해 바꾸는 경우 도로 연결을 추가 검증한다.
            import xml.etree.ElementTree as ET
            actual=ET.fromstring(m.to_opendrive());source=ET.fromstring(expected)
            if ET.tostring(actual)!=ET.tostring(source):raise RuntimeError('현재 맵이 첨부 맵과 다름')
        actors=world.get_actors()
        if any(a.type_id.startswith(('vehicle.','sensor.','walker.')) for a in actors):raise RuntimeError('기존 동적 객체 존재')
        if world.get_settings().synchronous_mode:raise RuntimeError('다른 동기식 제어자 확인 필요')
        result.update(server=c.get_server_version(),client=c.get_client_version(),map=m.name,
            xodr_sha256=hashlib.sha256(expected.encode()).hexdigest(),actor_ids_before=sorted(a.id for a in actors),settings_before=settings_values(world))
        weather=world.get_weather()
        result['weather']={k:getattr(weather,k) for k in ('cloudiness','sun_altitude_angle','fog_density','fog_distance','wetness')}
        result['scenery_ids']=[a.id for a in actors if a.attributes.get('role_name','').startswith('yongam_scenery_')]
        if result['server']!='0.9.15' or result['client']!='0.9.15':raise RuntimeError('버전 불일치')
        result['code_sha256']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
        result['blueprints']={}
        for bp in world.get_blueprint_library():
            if bp.id in ('vehicle.kawasaki.ninja','vehicle.yamaha.yzf') or (bp.id.startswith('walker.') and bp.has_attribute('age') and bp.get_attribute('age').as_str()=='child'):
                result['blueprints'][bp.id]={a.id:str(a) for a in bp}
        camera=world.get_spectator().get_transform();original=world.get_settings()
        settings=world.get_settings();settings.synchronous_mode=True;settings.fixed_delta_seconds=.05
        settings.substepping=True;settings.max_substep_delta_time=.01;settings.max_substeps=10
        world.apply_settings(settings)
        points=build_route(m,name);result['route']=points
        p=points[0];transform=carla.Transform(carla.Location(x=p['x'],y=p['y'],z=p['z']+.3),carla.Rotation(yaw=p['yaw']))
        bp=world.get_blueprint_library().find('vehicle.tesla.model3');bp.set_attribute('role_name','yongam_basic_'+name)
        bp.set_attribute('color','20,120,255' if name=='A' else '255,130,20')
        vehicle=world.try_spawn_actor(bp,transform)
        if vehicle is None:raise RuntimeError('차량 생성 실패')
        owned.append(('vehicle',vehicle));vehicle.apply_control(carla.VehicleControl(brake=1))
        collision=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=vehicle)
        owned.append(('collision',collision));collision.listen(lambda e:events.put(dict(frame=e.frame,sim_s=e.timestamp,other=e.other_actor.id,type=e.other_actor.type_id)))
        low=None
        for _ in range(120):
            world.tick(10);snap=world.get_snapshot();speed=vehicle.get_velocity().length()
            if speed<.05:
                if low is None:low=snap.timestamp.elapsed_seconds
                if snap.timestamp.elapsed_seconds-low>=1:break
            else:low=None
        else:raise RuntimeError('초기 정지 안정화 실패')
        t=vehicle.get_transform();box=vehicle.bounding_box
        result['initial']=pose(t)
        result['bbox']=dict(extent=[box.extent.x,box.extent.y,box.extent.z],offset=[box.location.x,box.location.y,box.location.z])
        geo=steering_geometry(vehicle.get_physics_control(),t,box);result['steering_geometry']=geo
        follower=RouteFollower(points,geo['wheelbase_m'],geo['rear_x_m'],geo['max_angle_deg'])
        # 도로와 연석의 실제 렌더링 확인용 1장. 차선 인식 구현이 아니다.
        bp=world.get_blueprint_library().find('sensor.camera.rgb')
        bp.set_attribute('image_size_x','640');bp.set_attribute('image_size_y','480');bp.set_attribute('sensor_tick','.1')
        preview=world.spawn_actor(bp,carla.Transform(carla.Location(x=-10,y=0,z=70),carla.Rotation(pitch=-90,yaw=-90)))
        owned.append(('preview_camera',preview));preview.listen(lambda image:sensor_frames.put_nowait(image) if not sensor_frames.full() else None)
        image=None
        for _ in range(8):
            world.tick(10)
            try:image=sensor_frames.get(timeout=1);break
            except queue.Empty:pass
        if image is not None:image.save_to_disk(str(out/'road-camera.png'));result['road_camera_frame']=image.frame
        preview.stop()
        if not preview.destroy():raise RuntimeError('미리보기 카메라 제거 실패')
        preview_id=preview.id
        owned.pop()
        world.tick(10)
        if world.get_snapshot().find(preview_id) is not None:raise RuntimeError('미리보기 카메라 잔류')
        result['preview_camera_cleanup']='새 스냅샷에서 부재 확인'
        first=world.get_snapshot().timestamp.elapsed_seconds;wall=time.monotonic();low=None;maxerror=0
        print(f'{name}: 3초 후 저속 출발, 지정 연결로를 따라 주행합니다.',flush=True)
        with (out/'vehicles.csv').open('x',newline='') as f:
            writer=None
            while time.monotonic()-wall<150:
                world.tick(10);snap=world.get_snapshot();now=snap.timestamp.elapsed_seconds-first
                tr=vehicle.get_transform();speed=vehicle.get_velocity().length()
                steer,info=follower.update(tr.location.x,tr.location.y,math.radians(tr.rotation.yaw),now)
                maxerror=max(maxerror,info['rear_path_error_m'])
                if info['rear_path_error_m']>.5 or speed>3:raise RuntimeError('경로/속도 제한 초과')
                poly=rectangle(pose(tr),(box.extent.x,box.extent.y),(box.location.x,box.location.y))
                body_points=poly+[((a[0]+b[0])/2,(a[1]+b[1])/2) for a,b in zip(poly,poly[1:]+poly[:1])]
                outside=[p for p in body_points if not road_contains(m,*p)]
                if outside:raise RuntimeError('차체 주행영역 이탈: '+str(outside))
                if not events.empty():raise RuntimeError('충돌 이벤트')
                final=info['remaining_m']<1.5
                control=carla.VehicleControl(brake=1)
                state='준비' if now<3 else '주행'
                if now>=3 and not final:
                    desired=min(2,max(.5,.7*info['remaining_m']))
                    control=carla.VehicleControl(steer=steer,manual_gear_shift=True,gear=1)
                    if speed>desired+.15:control.brake=.2
                    else:control.throttle=max(.06,min(.23,.25*(desired-speed)))
                else:follower.last_steer=0
                if final:state='최종 정지'
                vehicle.apply_control(control)
                yaw=math.radians(tr.rotation.yaw)
                world.get_spectator().set_transform(carla.Transform(carla.Location(x=tr.location.x-10*math.cos(yaw),y=tr.location.y-10*math.sin(yaw),z=tr.location.z+6),carla.Rotation(pitch=-23,yaw=tr.rotation.yaw)))
                row=dict(frame=snap.frame,sim_s=now,wall_s=time.monotonic()-wall,**pose(tr),speed_m_s=speed,
                    throttle=control.throttle,brake=control.brake,steer=control.steer,state=state,body_outside_samples=len(outside),**info)
                if writer is None:writer=csv.DictWriter(f,fieldnames=list(row));writer.writeheader()
                writer.writerow(row);rows.append(row)
                if final and speed<.1:
                    if low is None:low=now
                    if now-low>=1:
                        result.update(status='단독 주행·정지 성공',sim_s=now,wall_s=time.monotonic()-wall,max_rear_error_m=maxerror,final_pose=pose(tr));break
                else:low=None
                # 서버 프레임을 폭주시키지 않도록 실제 시간도 약20Hz로 제한한다.
                time.sleep(.035)
            else:raise RuntimeError('주행 시간 제한')
    except (Exception,KeyboardInterrupt):
        result['errors'].append(traceback.format_exc());print(result['errors'][-1],flush=True)
    finally:
        if vehicle is not None:
            try:vehicle.apply_control(carla.VehicleControl(brake=1))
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
        while not events.empty():result['collisions'].append(events.get_nowait())
        if world is not None and camera is not None:
            try:
                world.get_spectator().set_transform(camera)
                result.update(actor_ids_after=sorted(a.id for a in world.get_actors()),settings_after=settings_values(world))
                if result['actor_ids_before']!=result['actor_ids_after'] or result['settings_before']!=result['settings_after']:raise RuntimeError('복원 불일치')
            except Exception:result['errors'].append(traceback.format_exc())
        if result['errors'] or result['collisions']:result['status']='실패'
        result['rows']=len(rows)
        result['travel_m']=sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(rows,rows[1:]))
        (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        for name in ('yongam_basic_trial.py','yongam_routes.py','turn_route_follower.py'):
            (out/('executed_'+name)).write_bytes((ROOT/'scripts'/name).read_bytes())
    print(result['status'],out,flush=True)
    return int(result['status']=='실패')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--vehicle',choices=list('ABC'),default='A')
    args=p.parse_args();raise SystemExit(run(args.output,args.vehicle))
