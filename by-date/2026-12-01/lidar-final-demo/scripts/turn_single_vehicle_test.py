"""검증된 회전 후보의 한 차량 실제 시험. 맵·월드 설정·서버 종료 변경 없음."""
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
import t_junction_passage_test as baseline
from minimal_drive_stop import destroy_and_confirm, pose, scalar_attributes
from two_vehicle_sequential_test import server_pid, sensor_listening, ResourceSampler
from t_junction_geometry import curve_scale
from turn_route_follower import RouteFollower
from search_turn_encounter_layout import contained
from check_turn_encounter_geometry import footprint
from t_junction_fixture import polygon_distance


def run(out,planfile,who):
    out.mkdir(exist_ok=False)
    summary=dict(status='실패',scope='한 차량 회전·회피·정지; 협의 시험 아님',who=who,
                 errors=[],cleanup={},world_settings_changed=False,server_shutdown='시도하지 않음',
                 unresolved='기존 Vulkan 종료 SIGSEGV 미해결',rows=0)
    owned=[];sensors=[];events=[];event_queue=queue.Queue();rows=[];resources=[]
    world=None;camera=None;vehicle=None;controller=None
    def drain():
        while True:
            try:events.append(event_queue.get_nowait())
            except queue.Empty:break
    try:
        plan=json.loads(planfile.read_text())
        if plan['status']!='양쪽 모델 통과':raise RuntimeError('모델 검사 미완료')
        points=plan['selected'][who]['points']
        parkplan=plan['selected']['A']['parameters']['parked']
        summary.update(plan=str(planfile.resolve()),plan_sha256=hashlib.sha256(planfile.read_bytes()).hexdigest(),
                       selected=plan['selected'][who],model=plan['model'])
        pid=server_pid();client=carla.Client('localhost',2000);client.set_timeout(5)
        world=client.get_world();m=world.get_map();initial=world.get_snapshot()
        if not m.name.endswith('/Town03_Opt'):raise RuntimeError('맵 불일치')
        if client.get_server_version()!='0.9.15' or client.get_client_version()!='0.9.15':raise RuntimeError('버전 불일치')
        before=world.get_actors()
        if any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in before):raise RuntimeError('기존 동적 객체 있음')
        settings=str(world.get_settings())
        if world.get_settings().synchronous_mode:raise RuntimeError('비동기 모드가 아님')
        summary.update(server_pid=pid,map=m.name,server_version=client.get_server_version(),
                       client_version=client.get_client_version(),world_id=initial.id,
                       actor_ids_before=sorted(a.id for a in before),settings_before=settings)
        sampler=ResourceSampler(pid);camera=world.get_spectator().get_transform()
        summary['camera_before']=pose(camera)
        for name,p in [(who,points[0]),('PARKED',parkplan)]:
            w=m.get_waypoint(carla.Location(x=p['x'],y=p['y']))
            t=carla.Transform(carla.Location(x=p['x'],y=p['y'],z=w.transform.location.z+.3),carla.Rotation(yaw=p['yaw']))
            bp=world.get_blueprint_library().find('vehicle.tesla.model3')
            bp.set_attribute('role_name','turn_single_'+name)
            bp.set_attribute('color','30,120,255' if name==who else '100,100,100')
            a=world.try_spawn_actor(bp,t)
            if a is None:raise RuntimeError(name+' 생성 실패')
            owned.append((name,a))
            a.apply_control(carla.VehicleControl(brake=1,hand_brake=True,manual_gear_shift=True,gear=1))
            if name==who:vehicle=a
            else:parked=a
            sensor=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=a)
            owned.append((name+'_sensor',sensor));sensors.append(sensor)
            def callback(event,source=name):
                event_queue.put(dict(source=source,frame=event.frame,simulation_s=event.timestamp,other_id=event.other_actor.id))
            sensor.listen(callback)
        # 생성 낙하가 끝난 후 주행을 시작한다. 최대15초만 대기.
        deadline=time.monotonic()+15;low=None
        while time.monotonic()<deadline:
            snap=world.wait_for_tick(5)
            if any(snap.find(a.id) is None for _,a in owned):raise RuntimeError('생성 객체 누락')
            stopped=all(snap.find(a.id).get_velocity().length()<=.05 for a in [vehicle,parked])
            now=snap.timestamp.elapsed_seconds;low=(now if low is None else low) if stopped else None
            if low is not None and now-low>=1:break
        else:raise RuntimeError('초기 정지 안정화 실패')
        physics=vehicle.get_physics_control();box=vehicle.bounding_box
        if abs(box.extent.x-2.395889759)>.02 or abs(box.extent.y-1.081725)>.02:raise RuntimeError('차체 치수 불일치')
        geo=baseline.steering_geometry(physics,vehicle.get_transform(),box)
        if abs(geo['wheelbase_m']-plan['model']['wheelbase_m'])>.02 or abs(geo['rear_x_m']-plan['model']['rear_offset_m'])>.02:raise RuntimeError('모델 차축과 실제 차축 불일치')
        f=RouteFollower(points,geo['wheelbase_m'],geo['rear_x_m'],geo['max_angle_deg'])
        baseline.CFG.update(cruise_m_s=.6,target_front_s_m=f.arc[-1]-.8,
                            stop_line_s_m=f.arc[-1]+.2,max_trial_sim_s=180.,max_trial_wall_s=240.)
        summary.update(steering_geometry=geo,control_config=dict(baseline.CFG),
                       stop_coordinate='뒤 차축 경로 진행거리; 실제 차체 앞쪽 정지선 아님',
                       spawn=pose(vehicle.get_transform()),parked=pose(parked.get_transform()))
        anchor=parked.get_transform()
        world.get_spectator().set_transform(carla.Transform(carla.Location(x=180,y=76,z=43),carla.Rotation(pitch=-85,yaw=-90)))
        print('차량 배치 완료. 10초 뒤 '+who+' 회전 시험 시작. 다른 주행 차량 없음.',flush=True)
        time.sleep(10)
        drain()
        if events:raise RuntimeError('출발 전 충돌 이벤트')
        for s in sensors:
            if not sensor_listening(s):raise RuntimeError('센서 수신 비활성')
        start=world.get_snapshot().timestamp.elapsed_seconds;wall=time.monotonic()
        last=-1.;last_report=-10.;last_resource=-1.;controller=baseline.StopController(0.)
        with (out/'vehicle.csv').open('x',newline='') as output:
            writer=None
            while time.monotonic()-wall<240:
                snap=world.wait_for_tick(5)
                if snap.id!=initial.id:raise RuntimeError('월드 변경')
                now=snap.timestamp.elapsed_seconds-start
                if now-last<.02:continue
                last=now
                if now>180:raise RuntimeError('시뮬레이션 제한 시간 초과')
                state=snap.find(vehicle.id);ps=snap.find(parked.id)
                if state is None or ps is None:raise RuntimeError('차량 상태 누락')
                t=state.get_transform();speed=state.get_velocity().length()
                p=dict(x=t.location.x,y=t.location.y,yaw=t.rotation.yaw)
                steer,info=f.update(p['x'],p['y'],math.radians(p['yaw']),now,curve_scale(geo['steering_curve'],speed))
                gap=polygon_distance(footprint(p),footprint(pose(ps.get_transform())))
                road_ok=contained(m,p,dense=True)
                drift=ps.get_transform().location.distance(anchor.location)
                drain()
                reason=''
                if events:reason='충돌 센서 이벤트'
                elif not road_ok:reason='0.3m 확장 차체 도로 포함 조회 미달'
                elif gap<.3:reason='정차 차량 간격0.3m 미달'
                elif info['rear_path_error_m']>.25:reason='뒤 차축 경로 오차0.25m 초과'
                elif drift>.1 or ps.get_velocity().length()>.1:reason='정차 차량 움직임'
                elif not all(sensor_listening(s) for s in sensors):reason='충돌 센서 수신 중단'
                u,event,desired=controller.update(now,info['path_progress_m'],speed)
                u['steer']=steer if controller.phase!='DONE' else 0.
                if reason:u=dict(throttle=0.,brake=1.,steer=0.,hand_brake=True)
                vehicle.apply_control(carla.VehicleControl(**u,manual_gear_shift=True,gear=1))
                row=dict(frame=snap.frame,simulation_s=now,wall_s=time.monotonic()-wall,
                         x_m=p['x'],y_m=p['y'],yaw_deg=p['yaw'],speed_m_s=speed,
                         phase=controller.phase,**info,**u,desired_speed_m_s=desired,
                         parked_gap_m=gap,parked_drift_m=drift,road_margin_check=road_ok,event=event,error=reason)
                if writer is None:writer=csv.DictWriter(output,fieldnames=list(row));writer.writeheader()
                writer.writerow(row);rows.append(row)
                if now-last_resource>=1:
                    resources.append(sampler.read(time.monotonic()-wall,now));last_resource=now
                if reason:raise RuntimeError(reason)
                if now-last_report>=10:
                    print(f'{who}: {now:.1f}초 / 진행 {info["path_progress_m"]:.2f}m / 속도 {speed:.3f}m/s / 간격 {gap:.3f}m',flush=True)
                    last_report=now
                if controller.phase=='DONE':
                    summary.update(status='성공',hold_sim_s=now-controller.low_since,trial_sim_s=now,trial_wall_s=time.monotonic()-wall)
                    break
            else:raise RuntimeError('실제 제한 시간 초과')
    except Exception:
        summary['errors'].append(traceback.format_exc())
        print(summary['errors'][-1],flush=True)
    finally:
        if vehicle is not None:
            try:vehicle.apply_control(carla.VehicleControl(brake=1,hand_brake=True))
            except Exception:summary['errors'].append(traceback.format_exc())
        time.sleep(.5);drain()
        for s in sensors:
            try:s.stop()
            except Exception:summary['errors'].append(traceback.format_exc())
        for name,a in reversed(owned):
            item=summary['cleanup'][name]={}
            try:destroy_and_confirm(world,a,item,5)
            except Exception:summary['errors'].append(traceback.format_exc())
        if camera is not None:
            try:
                world.get_spectator().set_transform(camera)
                summary['actor_ids_after']=sorted(a.id for a in world.get_actors())
                summary['settings_after']=str(world.get_settings())
                if summary['actor_ids_before']!=summary['actor_ids_after'] or summary['settings_before']!=summary['settings_after']:raise RuntimeError('객체 또는 설정 불일치')
            except Exception:summary['errors'].append(traceback.format_exc())
        if events or summary['errors']:summary['status']='실패'
        summary.update(rows=len(rows),collision_events=events,resources=resources)
        if rows:
            summary.update(last_sample=rows[-1],max_speed_m_s=max(r['speed_m_s'] for r in rows),
                           min_parked_gap_m=min(r['parked_gap_m'] for r in rows),
                           max_rear_path_error_m=max(r['rear_path_error_m'] for r in rows))
        with (out/'summary.json').open('x') as f:json.dump(summary,f,ensure_ascii=False,indent=2)
        (out/'executed_test.py').write_bytes(Path(__file__).read_bytes())
        (out/'executed_follower.py').write_bytes(Path(__file__).with_name('turn_route_follower.py').read_bytes())
    print(summary['status'],out,flush=True)
    return 0 if summary['status']=='성공' else 1


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True)
    p.add_argument('--plan',type=Path,required=True);p.add_argument('--vehicle',choices=['A','B'],default='A')
    a=p.parse_args();raise SystemExit(run(a.output,a.plan,a.vehicle))
