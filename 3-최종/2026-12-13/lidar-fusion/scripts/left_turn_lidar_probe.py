"""좌회전/맞은편 직진 정지 배치와 일반 LiDAR 수신 검증.

주행/물체 추적/양보 제어 아님. 상대 정답 위치는 센서 검증에만 사용한다.
서버 시작·맵 변경·world.tick·월드 설정 변경 없음.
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
from lidar_candidates import candidates
from lidar_tracking import Tracker


def lane_route(entry, exit_wp, road, lane):
    def unique(values):
        if len(values) != 1:
            raise RuntimeError('지도 경로 분기 모호')
        return values[0]
    prefix = [unique(entry.previous(i*.5)) for i in range(12, 0, -1)]
    points = prefix + [entry]
    current = entry
    for _ in range(180):
        if current.transform.location.distance(exit_wp.transform.location) < .55:
            break
        candidates = [w for w in current.next(.5)
                      if w.road_id == road and w.lane_id == lane]
        if not candidates:
            break
        current = unique(candidates)
        points.append(current)
    if current.transform.location.distance(exit_wp.transform.location) > 1:
        raise RuntimeError('교차로 연결 경로 불완전')
    points += [exit_wp]
    points += [unique(exit_wp.next(i*.5)) for i in range(1, 25)]
    return points


def chase(world, vehicle):
    t = vehicle.get_transform()
    a = math.radians(t.rotation.yaw)
    world.get_spectator().set_transform(carla.Transform(
        carla.Location(x=t.location.x-9*math.cos(a),
                       y=t.location.y-9*math.sin(a), z=t.location.z+6),
        carla.Rotation(pitch=-23, yaw=t.rotation.yaw)))


def run(out, moving=False, dense=False):
    out.mkdir(exist_ok=False)
    result = dict(status='실패', scope='정지 배치·일반 LiDAR 수신 검증; 주행·인식·제어 미검증',
                  errors=[], cleanup={}, collisions=[], visual_confirmation='미확인',
                  raw_point_schema='little-endian float32 x,y,z,intensity; 센서 좌표계',
                  limits=dict(wall_s=30, overall_measurement_wall_s=45),
                  truth_usage='상대 bounding box는 평가 전용; 판단 제어 입력 없음')
    world = camera = lidar = None
    owned = []
    vehicles = {}
    samples = []
    packets = queue.Queue(maxsize=256)
    collision_queue = queue.Queue()
    dropped = []
    windows = []
    tracker=Tracker()
    motion=[]
    result['moving_B']=moving
    cfg = dict(channels='16', range='45', points_per_second='32000',
               rotation_frequency='10', upper_fov='5', lower_fov='-20',
               sensor_tick='0.0', noise_stddev='0.0',
               dropoff_general_rate='0.45', dropoff_intensity_limit='0.8',
               dropoff_zero_intensity='0.4', atmosphere_attenuation_rate='0.004')
    if dense:cfg.update(channels='32',points_per_second='96000')
    result['lidar_requested'] = cfg
    try:
        client = carla.Client('localhost', 2000)
        client.set_timeout(10)
        world = client.get_world()
        m = world.get_map()
        if not m.name.endswith('/Town04_Opt') or world.get_settings().synchronous_mode:
            raise RuntimeError('Town04_Opt 비동기 월드 필요')
        actors = world.get_actors()
        if any(a.type_id.startswith(('vehicle.', 'walker.', 'sensor.')) for a in actors):
            raise RuntimeError('기존 동적 객체 존재')
        result.update(map=m.name, server=client.get_server_version(), client=client.get_client_version(),
                      actor_ids_before=sorted(a.id for a in actors), settings_before=settings_values(world))
        weather=world.get_weather()
        result['weather']={k:getattr(weather,k) for k in ('cloudiness','precipitation','wetness','fog_density','sun_altitude_angle')}
        if result['server'] != '0.9.15' or result['client'] != '0.9.15':
            raise RuntimeError('서버/API 버전 불일치')
        j = next(a.get_junction() for a,b in m.get_topology()
                 if a.is_junction and a.junction_id == 1452)
        pairs = j.get_waypoints(carla.LaneType.Driving)
        result['traffic_controls'] = [dict(type=a.type_id, pose=pose(a.get_transform()))
            for a in actors if a.type_id.startswith('traffic.')
            and a.get_location().distance(j.bounding_box.location) < 35]
        if any(a['type']=='traffic.traffic_light' for a in result['traffic_controls']):
            raise RuntimeError('근처 신호등 있음: 비신호 배치 재검토 필요')
        routes = {}
        camera = world.get_spectator().get_transform()
        for name, road, lane, color in [('A',1479,-1,'20,120,255'), ('B',1465,1,'255,130,20')]:
            entry, end = next((a,b) for a,b in pairs if a.road_id==road and a.lane_id==lane)
            waypoints = lane_route(entry, end, road, lane)
            if moving and name=='B':
                waypoints=[waypoints[0].previous(6)[0]]+waypoints
            routes[name] = [dict(pose(w.transform),road_id=w.road_id,lane_id=w.lane_id,
                                 lane_width_m=w.lane_width) for w in waypoints]
            t = waypoints[0].transform
            t.location.z += .3
            bp = world.get_blueprint_library().find('vehicle.tesla.model3')
            bp.set_attribute('color', color)
            bp.set_attribute('role_name', 'left_turn_lidar_probe_'+name)
            v = world.try_spawn_actor(bp,t)
            if v is None:
                raise RuntimeError(name+' 생성 실패')
            owned.append((name,v)); vehicles[name]=v
            v.apply_control(carla.VehicleControl(brake=1,hand_brake=True))
            cbp = world.get_blueprint_library().find('sensor.other.collision')
            sensor = world.spawn_actor(cbp,carla.Transform(),attach_to=v)
            owned.append((name+'_collision',sensor))
            sensor.listen(lambda e,n=name: collision_queue.put(dict(vehicle=n,frame=e.frame,other=e.other_actor.id)))
        result['planned_routes'] = routes
        # 낙하·서스펜션 안정화 후 정지 위치를 평가용으로만 고정한다.
        low = None
        deadline = time.monotonic()+15
        while time.monotonic()<deadline:
            snap=world.wait_for_tick(5)
            stable=all(snap.find(v.id).get_velocity().length()<.05 for v in vehicles.values())
            low=(snap.timestamp.elapsed_seconds if low is None else low) if stable else None
            if low is not None and snap.timestamp.elapsed_seconds-low>=1:
                break
        else:
            raise RuntimeError('초기 정지 안정화 실패')
        anchors={n:v.get_transform() for n,v in vehicles.items()}
        result['placements']={n:pose(t) for n,t in anchors.items()}
        result['center_distance_m']=anchors['A'].location.distance(anchors['B'].location)
        bp=world.get_blueprint_library().find('sensor.lidar.ray_cast')
        for k,v in cfg.items():bp.set_attribute(k,v)
        result['lidar_effective']={a.id:str(a) for a in bp}
        lidar=world.spawn_actor(bp,carla.Transform(carla.Location(z=2.2)),attach_to=vehicles['A'])
        owned.append(('lidar',lidar))
        def on_scan(data):
            try: packets.put_nowait((data.frame,data.timestamp,data.transform,bytes(data.raw_data)))
            except queue.Full:dropped.append(data.frame)
        lidar.listen(on_scan)
        chase(world,vehicles['A'])
        print('30초 라이다 시험: '+('A 정지, B는 교차로 진입 전 짧게 이동·제동' if moving else '두 차량 정지'),flush=True)
        started=time.monotonic(); first_sim=None; report_at=-5
        window_packets=[]; window_start=None
        drive_start=None; braking=False; stopped_since=None; last_control=-1
        with (out/'scans.csv').open('x',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=['frame','sensor_sim_s','wall_s','points','truth_B_hits','processing_ms'])
            writer.writeheader()
            while time.monotonic()-started<30:
                frame,ts,transform,raw=packets.get(timeout=5)
                begin=time.perf_counter()
                truth_transform=vehicles['B'].get_transform()
                if first_sim is None:first_sim=ts
                if moving and ts-last_control>=.05:
                    last_control=ts
                    # B의 사전 지정 행동: 자기 속도·이동량만 사용. A의 판단 로직이 아님.
                    b=vehicles['B'];speed=b.get_velocity().length()
                    distance=b.get_location().distance(anchors['B'].location)
                    if ts-first_sim>=4 and drive_start is None:drive_start=ts
                    if drive_start is not None and (ts-drive_start>=3 or distance>=3 or speed>=2):braking=True
                    control=carla.VehicleControl(brake=1)
                    if drive_start is not None and not braking:
                        control=carla.VehicleControl(throttle=.25,manual_gear_shift=True,gear=1)
                    b.apply_control(control)
                    if braking and speed<.1:
                        if stopped_since is None:stopped_since=ts
                    else:stopped_since=None
                    motion.append(dict(sim_s=ts-first_sim,wall_s=time.monotonic()-started,
                        speed_m_s=speed,distance_m=distance,throttle=control.throttle,brake=control.brake))
                    if distance>5:raise RuntimeError('B 이동 범위 초과')
                if window_start is None:window_start=ts
                window_packets.append(raw)
                if ts-window_start>=.2:
                    found=candidates(window_packets)
                    tracks=tracker.update(ts,found)
                    # 후보 추출 이후에만 정답과 비교한다. 후보 입력에는 상대 위치가 없다.
                    matched=[]
                    for index,candidate in enumerate(found):
                        x,y,z=candidate['centroid_m']
                        point=transform.transform(carla.Location(x=x,y=y,z=z))
                        if vehicles['B'].bounding_box.contains(point,truth_transform):matched.append(index)
                    windows.append(dict(start_sim_s=window_start,end_sim_s=ts,
                                        candidates=found,tracks=tracks,
                                        truth_B_pose=pose(truth_transform),
                                        truth_B_matching_candidates=matched))
                    window_packets=[];window_start=None
                hits=0
                for x,y,z,intensity in struct.iter_unpack('<ffff',raw):
                    # 평가 전용: 원본 점군을 상대 정답 차체 영역과 비교. 제어에는 사용하지 않음.
                    point=transform.transform(carla.Location(x=x,y=y,z=z))
                    if vehicles['B'].bounding_box.contains(point,truth_transform):hits+=1
                row=dict(frame=frame,sensor_sim_s=ts,wall_s=time.monotonic()-started,
                         points=len(raw)//16,truth_B_hits=hits,processing_ms=(time.perf_counter()-begin)*1000)
                writer.writerow(row);samples.append(row)
                if len(samples)<=20:
                    (out/f'raw-{frame}.bin').write_bytes(raw)
                    (out/f'raw-{frame}.json').write_text(json.dumps(dict(frame=frame,timestamp=ts,transform=pose(transform))))
                if row['wall_s']-report_at>=5:
                    report_at=row['wall_s']
                    print(f"{row['wall_s']:.1f}초: 수신 {len(samples)}회, B 반사점 누적 {sum(s['truth_B_hits'] for s in samples)}개",flush=True)
                    for n,v in vehicles.items():
                        if moving and n=='B':continue
                        if v.get_location().distance(anchors[n].location)>.1 or v.get_velocity().length()>.1:
                            raise RuntimeError('정지 유지 조건 이탈')
                    chase(world,vehicles['A'])
        result.update(measurement_wall_s=time.monotonic()-started,
                      measurement_sim_s=samples[-1]['sensor_sim_s']-first_sim,
                      packet_count=len(samples),points_total=sum(s['points'] for s in samples),
                      truth_B_hits_total=sum(s['truth_B_hits'] for s in samples),
                      packets_with_B_hits=sum(s['truth_B_hits']>0 for s in samples),
                      processing_max_ms=max(s['processing_ms'] for s in samples),
                      queue_dropped=len(dropped),pending_packets=packets.qsize())
        result['candidate_windows']=len(windows)
        if moving:
            result['scope']='A 정지·B 짧은 직선 이동의 라이다 후보 추적 시험; 센서 기반 제동 아님'
            result['B_distance_m']=motion[-1]['distance_m']
            result['B_peak_speed_m_s']=max(r['speed_m_s'] for r in motion)
            result['B_stop_hold_s']=0 if stopped_since is None else ts-stopped_since
            if result['B_distance_m']<.2 or result['B_stop_hold_s']<1:
                raise RuntimeError('B 이동·정지 기준 미달')
        result['windows_with_B_candidate']=sum(bool(w['truth_B_matching_candidates']) for w in windows)
        result['candidate_limit']='평탄한 도로·고정 센서 전용. 후보는 차량 분류나 추적 결과가 아님.'
        if len(samples)<10 or result['truth_B_hits_total']==0 or dropped:
            raise RuntimeError('센서 수신/상대 반사점/큐 조건 미달')
        result['status']='B 이동·정지 및 LiDAR 기록 완료' if moving else '정지 배치 및 LiDAR 상대 반사점 수신 확인'
    except (Exception,KeyboardInterrupt):
        result['errors'].append(traceback.format_exc());print(result['errors'][-1],flush=True)
    finally:
        for name,a in reversed(owned):
            item=result['cleanup'][name]={}
            try:
                if a.type_id.startswith('sensor.'):a.stop()
                destroy_and_confirm(world,a,item,5)
            except Exception:result['errors'].append(traceback.format_exc())
        while not collision_queue.empty():result['collisions'].append(collision_queue.get_nowait())
        if world is not None and camera is not None:
            try:
                world.get_spectator().set_transform(camera)
                result.update(actor_ids_after=sorted(a.id for a in world.get_actors()),settings_after=settings_values(world))
                if result['actor_ids_before']!=result['actor_ids_after'] or result['settings_before']!=result['settings_after']:
                    raise RuntimeError('객체/설정 복원 불일치')
            except Exception:result['errors'].append(traceback.format_exc())
        if result['errors'] or result['collisions']:result['status']='실패'
        (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        (out/'candidate-windows.json').write_text(json.dumps(windows,ensure_ascii=False,indent=2))
        (out/'B-motion.json').write_text(json.dumps(motion,ensure_ascii=False))
        (out/'executed_left_turn_lidar_probe.py').write_bytes(Path(__file__).read_bytes())
    print(result['status'],out,flush=True)
    return int(result['status']=='실패')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--moving-B',action='store_true')
    parser.add_argument('--dense',action='store_true')
    args=parser.parse_args()
    raise SystemExit(run(args.output,args.moving_B,args.dense))
