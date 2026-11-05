"""직선 저속 전진 → 실제 일반 LiDAR 거리 판단 → 제동 검증.

최종 교차로 시나리오가 아닌 센서-제어 연결 시험. 상대 정답은 평가에만 사용.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import queue
import struct
import time
import traceback
import carla
from minimal_drive_stop import pose, destroy_and_confirm
from cross_turn_encounter_trial import settings_values
from left_turn_lidar_probe import chase


def front_returns(packets, reference):
    """각 측정 당시 자세로 세계 좌표 변환 후 최신 센서 좌표로 보정."""
    inverse=reference.get_inverse_matrix()
    distances=[]
    for transform,raw in packets:
        matrix=transform.get_matrix()
        for x,y,z,intensity in struct.iter_unpack('<ffff',raw):
            v=(x,y,z,1.)
            world=[sum(matrix[i][j]*v[j] for j in range(4)) for i in range(3)]+[1.]
            local=[sum(inverse[i][j]*world[j] for j in range(4)) for i in range(3)]
            x,y,z=local
            if all(math.isfinite(k) for k in local) and 3<x<25 and abs(y)<1.25 and -1.8<z<.3:
                distances.append(x)
    return sorted(distances)


def run(out):
    out.mkdir(parents=True,exist_ok=False)
    result=dict(status='실패',scope='직선 저속 센서 기반 제동; 교차로 통과 아님',
                errors=[],cleanup={},collisions=[],limits=dict(brake_range_m=8,
                max_speed_m_s=3,max_distance_m=7,trial_wall_s=30),
                truth_usage='B 위치는 평가 로그에만 사용, 제동 판단은 라이다 점과 A 자기 상태만 사용')
    owned=[];world=None;camera=None;a=None
    scans=queue.Queue(maxsize=128);collisions=queue.Queue();dropped=[];rows=[]
    try:
        c=carla.Client('localhost',2000);c.set_timeout(10);world=c.get_world()
        if not world.get_map().name.endswith('/Town04_Opt'):raise RuntimeError('Town04_Opt 필요')
        actors=world.get_actors()
        if any(x.type_id.startswith(('vehicle.','walker.','sensor.')) for x in actors):
            raise RuntimeError('기존 동적 객체 존재')
        result.update(server=c.get_server_version(),client=c.get_client_version(),map=world.get_map().name,
            actor_ids_before=sorted(x.id for x in actors),settings_before=settings_values(world))
        camera=world.get_spectator().get_transform()
        m=world.get_map()
        junction=next(w.get_junction() for w,_ in m.get_topology() if w.is_junction and w.junction_id==1452)
        entry=next(w for w,_ in junction.get_waypoints(carla.LaneType.Driving) if w.road_id==1479 and w.lane_id==-1)
        vehicles={}
        for name,distance,color in [('A',26,'20,120,255'),('B',12,'255,130,20')]:
            choices=entry.previous(distance)
            if len(choices)!=1:raise RuntimeError('초기 차로 모호')
            wp=choices[0]
            if wp.is_junction:raise RuntimeError('직선 기초 시험 위치가 교차로 내부')
            t=wp.transform;t.location.z+=.3
            bp=world.get_blueprint_library().find('vehicle.tesla.model3')
            bp.set_attribute('color',color);bp.set_attribute('role_name','lidar_brake_'+name)
            vehicle=world.try_spawn_actor(bp,t)
            if vehicle is None:raise RuntimeError('차량 생성 실패')
            owned.append((name,vehicle));vehicles[name]=vehicle
            vehicle.apply_control(carla.VehicleControl(brake=1,hand_brake=True))
            sensor=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=vehicle)
            owned.append((name+'_collision',sensor))
            sensor.listen(lambda e,n=name:collisions.put(dict(vehicle=n,frame=e.frame,other=e.other_actor.id)))
        a,b=vehicles['A'],vehicles['B']
        low=None;deadline=time.monotonic()+10
        while time.monotonic()<deadline:
            snap=world.wait_for_tick(2)
            if all(v.get_velocity().length()<.05 for v in vehicles.values()):
                if low is None:low=snap.timestamp.elapsed_seconds
                if snap.timestamp.elapsed_seconds-low>=1:break
            else:low=None
        else:raise RuntimeError('초기 안정화 실패')
        anchor=a.get_transform();b_anchor=b.get_transform()
        result['placements']={n:pose(v.get_transform()) for n,v in vehicles.items()}
        bp=world.get_blueprint_library().find('sensor.lidar.ray_cast')
        cfg=dict(channels='32',range='30',points_per_second='96000',rotation_frequency='10',
                 upper_fov='5',lower_fov='-20',sensor_tick='0.0',noise_stddev='0')
        for k,v in cfg.items():bp.set_attribute(k,v)
        result['lidar']=cfg
        lidar=world.spawn_actor(bp,carla.Transform(carla.Location(z=2.2)),attach_to=a)
        owned.append(('lidar',lidar))
        def callback(data):
            try:scans.put_nowait((data.timestamp,data.transform,bytes(data.raw_data)))
            except queue.Full:dropped.append(data.frame)
        lidar.listen(callback);chase(world,a)
        print('파란 A 뒤 시점: 5초 후 전진. 실제 라이다 전방 물체가 8m 이내이면 제동.',flush=True)
        start=time.monotonic();first=None;window=[];brake_at=None;stop_since=None;last_range=None;last_processed=-1
        while time.monotonic()-start<30:
            ts,transform,raw=scans.get(timeout=1)
            if first is None:first=ts
            elapsed=ts-first
            if world.get_snapshot().timestamp.elapsed_seconds-ts>.5:raise RuntimeError('센서 지연 초과')
            window.append((ts,transform,raw));window=[p for p in window if ts-p[0]<=.2]
            if ts-last_processed<.05:continue
            last_processed=ts
            distances=front_returns([(p[1],p[2]) for p in window],transform)
            # 최소3개 반사점 확인. 최솟값 한 점에 의한 제동을 피한다.
            nearest=distances[2] if len(distances)>=3 else None
            if nearest is not None:last_range=ts
            speed=a.get_velocity().length();location=a.get_location()
            traveled=location.distance(anchor.location)
            if speed>3 or traveled>7:raise RuntimeError('속도/이동 제한 초과: 센서 제동 성공 아님')
            if not collisions.empty():raise RuntimeError('충돌 이벤트 발생')
            if b.get_location().distance(b_anchor.location)>.1:raise RuntimeError('B 정지 유지 실패')
            if elapsed>=5 and (last_range is None or ts-last_range>.5):raise RuntimeError('전방 관측 끊김')
            if elapsed>=5 and brake_at is None and nearest is not None and nearest<=8:
                brake_at=elapsed
                result['brake_trigger']=dict(sim_s=elapsed,wall_s=time.monotonic()-start,
                    range_m=nearest,speed_m_s=speed,distance_m=traveled,pose=pose(a.get_transform()))
                print(f'센서 제동: 거리 {nearest:.2f}m, 속도 {speed:.2f}m/s',flush=True)
            control=carla.VehicleControl(brake=1)
            state='준비'
            if elapsed>=5 and brake_at is None:
                control=carla.VehicleControl(throttle=.25,manual_gear_shift=True,gear=1);state='전진'
            elif brake_at is not None:state='센서 제동'
            a.apply_control(control);chase(world,a)
            row=dict(sim_s=elapsed,wall_s=time.monotonic()-start,x=location.x,y=location.y,
                speed_m_s=speed,distance_m=traveled,lidar_range_m=nearest,
                return_count=len(distances),state=state,throttle=control.throttle,brake=control.brake,
                truth_center_distance_m=location.distance(b.get_location()))
            rows.append(row)
            if brake_at is not None and speed<=.1:
                if stop_since is None:stop_since=elapsed
                if elapsed-stop_since>=1:
                    result.update(status='센서 기반 제동·정지 유지 성공',stop_start_sim_s=stop_since,
                        stop_confirm_sim_s=elapsed,total_distance_m=traveled,
                        brake_to_low_speed_s=stop_since-brake_at)
                    break
            else:stop_since=None
        else:raise RuntimeError('전체 시간 제한 초과')
        if result['status']!='실패' and result['total_distance_m']<.5:raise RuntimeError('실제 전진 부족')
        result['queue_dropped']=len(dropped)
        if dropped:raise RuntimeError('센서 큐 누락')
        # 정지 화면을 짧게 유지한다. 추가 주행은 하지 않는다.
        print(result['status'],flush=True)
        time.sleep(3)
    except (Exception,KeyboardInterrupt):
        result['errors'].append(traceback.format_exc());print(result['errors'][-1],flush=True)
    finally:
        if a is not None:
            try:a.apply_control(carla.VehicleControl(brake=1))
            except Exception:pass
        for name,actor in reversed(owned):
            item=result['cleanup'][name]={}
            try:
                if actor.type_id.startswith('sensor.'):actor.stop()
                destroy_and_confirm(world,actor,item,5)
            except Exception:result['errors'].append(traceback.format_exc())
        while not collisions.empty():result['collisions'].append(collisions.get_nowait())
        if world is not None and camera is not None:
            try:
                world.get_spectator().set_transform(camera)
                result.update(actor_ids_after=sorted(x.id for x in world.get_actors()),settings_after=settings_values(world))
                if result['actor_ids_before']!=result['actor_ids_after'] or result['settings_before']!=result['settings_after']:
                    raise RuntimeError('객체/설정 복원 불일치')
            except Exception:result['errors'].append(traceback.format_exc())
        if result['errors'] or result['collisions']:result['status']='실패'
        if rows:
            with (out/'vehicles.csv').open('x',newline='') as f:
                writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        (out/'executed_lidar_brake_trial.py').write_bytes(Path(__file__).read_bytes())
    print(result['status'],out,flush=True)
    return int(result['status']=='실패')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path,required=True)
    raise SystemExit(run(parser.parse_args().output))
