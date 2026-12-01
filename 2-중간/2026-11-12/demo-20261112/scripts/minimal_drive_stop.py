#!/usr/bin/env python3
"""차량 1대의 고정 입력 주행·제동 시험. 장애물 인식/자율주행 알고리즘이 아님.

생성·정리 패턴 참고: CARLA 0.9.15 PythonAPI/examples/tutorial.py.
CSV의 throttle/brake/steer는 해당 행 시점에 유지하거나 전송한 명령값이다.
월드 설정 및 tick을 변경하지 않으며 센서와 autopilot을 사용하지 않는다.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import select
import sys
import time
import traceback

import carla


def pose(t):
    return dict(x=t.location.x, y=t.location.y, z=t.location.z,
                pitch=t.rotation.pitch, yaw=t.rotation.yaw, roll=t.rotation.roll)


def scalar_attributes(obj):
    return {key: getattr(obj, key) for key in dir(obj)
            if not key.startswith('_') and isinstance(getattr(obj, key),
                (bool, int, float, str, type(None)))}


def destroy_and_confirm(world, vehicle, result, timeout_s):
    """제거는 한 번, 확인은 새 상태 수신으로만 수행한다(비동기 월드용).

    get_actor는 캐시된 객체 정보를 반환할 수 있어 제거 판정에 쓰지 않는다.
    근거: CARLA 0.9.15 LibCarla/source/carla/client/detail/Episode.cpp,
    Episode::GetActorById. wait_for_tick은 서버의 진행 명령을 보내지 않는다.
    """
    actor_id = vehicle.id
    before = world.get_snapshot()
    result.update(cleanup_status='확인 중', cleanup_method='새 스냅샷에서 부재 확인',
                  cleanup_before_frame=before.frame, vehicle_absent_after_cleanup=False)
    result['vehicle_destroy_return'] = vehicle.destroy()
    if not result['vehicle_destroy_return']:
        raise RuntimeError('차량 제거 요청 실패: 반복 제거하지 않음')
    start = time.monotonic()
    deadline = start + timeout_s
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError('제거 확인 제한 시간 초과: 차량 부재 미확인')
        snapshot = world.wait_for_tick(remaining)
        result['cleanup_wait_wall_s'] = time.monotonic() - start
        if snapshot is None:
            raise TimeoutError('제거 확인 중 새 상태 수신 실패')
        if time.monotonic() > deadline:
            raise TimeoutError('제거 확인 상태가 제한 시간 이후 도착함')
        if snapshot.id != before.id:
            raise RuntimeError('제거 확인 중 월드가 변경됨: 동일 월드에서 검증 불가')
        if snapshot.frame <= before.frame:
            continue
        result['cleanup_checked_frame'] = snapshot.frame
        if snapshot.find(actor_id) is None:
            result.update(vehicle_absent_after_cleanup=True, cleanup_status='성공')
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--auto-start', action='store_true',
                        help='승인된 반복 시험용: 화면 확인 입력 없이 시작')
    parser.add_argument('--reference-conditions', type=Path,
                        help='이전 회차 conditions.json과 조건이 다르면 생성 전 중단')
    args = parser.parse_args()
    out = Path(args.output)
    out.mkdir(exist_ok=False)
    cfg = dict(spawn_index=0, vehicle_model='vehicle.tesla.model3',
               throttle=0.25, steer=0.0, brake_after_sim_s=3.0,
               brake_after_distance_m=5.0, brake_at_speed_m_s=3.0,
               stopped_speed_m_s=0.1, stopped_hold_sim_s=1.0,
               minimum_motion_m=0.5, max_trial_sim_s=15.0,
               max_trial_wall_s=60.0, rpc_timeout_s=5.0, cleanup_wait_timeout_s=5.0,
               visual_confirmation_timeout_wall_s=180.0)
    result = dict(run_id=out.parent.name+'/'+out.name, config=cfg, status='실패',
                  motion_stop_status='미완료', cleanup_status='미시도',
                  control_method='고정 throttle/steer 후 조건 기반 brake; autopilot/에이전트 없음',
                  collision='미측정', fps='미측정', visual_confirmation='미확인',
                  world_settings_changed=False, server_shutdown='시도하지 않음',
                  unresolved_issue='기존 Vulkan 종료 SIGSEGV 미해결', errors=[])
    vehicle = spectator = original_view = world = None
    program_start = time.monotonic()
    fields = ['frame', 'sim_time_s', 'trial_sim_s', 'wall_elapsed_s', 'phase',
              'x_m', 'y_m', 'z_m', 'speed_m_s', 'distance_from_start_m',
              'throttle', 'brake', 'steer', 'hand_brake', 'event']
    try:
        client = carla.Client('localhost', 2000)
        client.set_timeout(cfg['rpc_timeout_s'])
        world = client.get_world()
        m = world.get_map()
        settings = world.get_settings()
        actors_before = world.get_actors()
        result['actor_ids_before'] = sorted(a.id for a in actors_before)
        result['world_settings_before'] = scalar_attributes(settings)
        result.update(server_version=client.get_server_version(),
                      client_version=client.get_client_version(), map=m.name,
                      synchronous_mode=settings.synchronous_mode,
                      fixed_delta_seconds=settings.fixed_delta_seconds)
        if result['server_version'] != '0.9.15' or result['client_version'] != '0.9.15':
            raise RuntimeError('서버/API 버전 불일치')
        if m.name.rsplit('/', 1)[-1] != 'Town01':
            raise RuntimeError('Town01이 아니므로 맵 변경 없이 중단')
        if settings.synchronous_mode:
            raise RuntimeError('동기 모드이므로 설정 변경 없이 중단')
        if len(world.get_actors().filter('vehicle.*')):
            raise RuntimeError('기존 차량이 있으므로 제거하거나 추가 생성하지 않고 중단')
        if len(actors_before.filter('walker.*')) or len(actors_before.filter('sensor.*')):
            raise RuntimeError('기존 보행자 또는 센서가 있어 단순 시험을 중단')
        spawn = m.get_spawn_points()[cfg['spawn_index']]
        wp = m.get_waypoint(spawn.location)
        if wp is None or wp.is_junction:
            raise RuntimeError('시작 위치가 직선 도로 조건을 충족하지 않음')
        route = [pose(wp.transform)]
        for _ in range(30):
            ns = wp.next(1.0)
            if len(ns) != 1:
                raise RuntimeError('앞쪽 도로가 분기됨')
            wp = ns[0]
            route.append(pose(wp.transform))
            angle = (wp.transform.rotation.yaw - spawn.rotation.yaw + 180) % 360 - 180
            if wp.is_junction or abs(angle) > 2:
                raise RuntimeError('30m 직선 구간 조건 불충족')
        bp = world.get_blueprint_library().find(cfg['vehicle_model'])
        bp.set_attribute('role_name', 'minimal_drive_stop')
        conditions = dict(config=cfg, server_version=result['server_version'],
                          client_version=result['client_version'], map=m.name, world_id=world.id,
                          spawn_pose=pose(spawn), straight_route_points=route,
                          route_policy='시작 방향으로 steer=0; 경로 추종 알고리즘 없음',
                          blueprint_attributes={a.id: str(a) for a in bp},
                          world_settings=result['world_settings_before'],
                          weather=scalar_attributes(world.get_weather()),
                          random_seed=None,
                          random_seed_note='난수 선택/Traffic Manager 미사용: 적용 대상 없음; 엔진 전체 결정성 보장 아님',
                          auto_start=args.auto_start)
        with (out / 'conditions.json').open('x', encoding='utf-8') as f:
            json.dump(conditions, f, ensure_ascii=False, indent=2)
        if args.reference_conditions is not None:
            reference = json.loads(args.reference_conditions.read_text())
            result['reference_conditions'] = str(args.reference_conditions)
            result['conditions_match_reference'] = conditions == reference
            if not result['conditions_match_reference']:
                raise RuntimeError('기준 회차와 조건 불일치: 차량 생성 전 중단')
        vehicle = world.try_spawn_actor(bp, spawn)
        if vehicle is None:
            raise RuntimeError('차량 생성 실패: 재시도하지 않음')
        result.update(vehicle_id=vehicle.id, vehicle_model=vehicle.type_id,
                      initial_spawn_pose=pose(spawn), vehicle_attributes=dict(vehicle.attributes))
        physics = vehicle.get_physics_control()
        result['vehicle_physics_scalars'] = scalar_attributes(physics)
        result['wheel_physics_scalars'] = [scalar_attributes(wheel) for wheel in physics.wheels]
        control = carla.VehicleControl(throttle=0.0, brake=1.0, hand_brake=True)
        vehicle.apply_control(control)
        spectator = world.get_spectator()
        original_view = spectator.get_transform()
        result['original_spectator_pose'] = pose(original_view)
        fwd = spawn.get_forward_vector()
        spectator.set_transform(carla.Transform(
            carla.Location(x=spawn.location.x - 10*fwd.x,
                           y=spawn.location.y - 10*fwd.y, z=spawn.location.z + 7),
            carla.Rotation(pitch=-25, yaw=spawn.rotation.yaw)))
        print(f'차량 생성 완료: id={vehicle.id}, {vehicle.type_id}', flush=True)
        if args.auto_start:
            result['visual_confirmation'] = '자동 시작: 이번 회차 사용자 화면 확인 미수집'
            print('승인된 반복 시험: 입력 대기 없이 시작', flush=True)
        else:
            print('화면 확인 대기: 정지한 차량이 보이면 진행 담당자가 go를 입력합니다. 제한 180초.', flush=True)
            ready, _, _ = select.select([sys.stdin], [], [], cfg['visual_confirmation_timeout_wall_s'])
            if not ready or sys.stdin.readline().strip() != 'go':
                raise RuntimeError('화면 확인 대기 만료 또는 취소: 주행하지 않음')
            result['visual_confirmation'] = '사용자가 생성된 차량 화면 확인; 주행 관찰은 별도 확인 필요'
        with (out / 'config.json').open('x', encoding='utf-8') as f:
            json.dump(result, f, ensure_ascii=False, indent=2)
        trial_wall = time.monotonic()
        first_sim = drive_sim = brake_sim = stop_since = None
        start_location = None
        max_distance = max_speed = 0.0
        sample_count = 0
        phase = 'settle'
        with (out / 'telemetry.csv').open('x', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            while True:
                wall_elapsed = time.monotonic() - trial_wall
                if wall_elapsed > cfg['max_trial_wall_s']:
                    raise TimeoutError('실제 시간 제한 60초 초과')
                snap = world.wait_for_tick(cfg['rpc_timeout_s'])
                if snap is None:
                    raise TimeoutError('서버 프레임 수신 시간 초과')
                actor = snap.find(vehicle.id)
                if actor is None:
                    raise RuntimeError('생성한 차량이 월드에서 사라짐')
                now = snap.timestamp.elapsed_seconds
                loc = actor.get_transform().location
                vel = actor.get_velocity()
                speed = math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
                if first_sim is None:
                    first_sim = now
                if now - first_sim > cfg['max_trial_sim_s']:
                    raise TimeoutError('시뮬레이션 시간 제한 15초 초과')
                event = ''
                if phase == 'settle' and now - first_sim >= 1.0:
                    if speed > cfg['stopped_speed_m_s']:
                        raise RuntimeError('가속 전 속도가 0.1m/s를 초과해 초기 정지 조건 불충족')
                    result['drive_initial_pose'] = pose(actor.get_transform())
                    result['drive_initial_speed_m_s'] = speed
                    start_location = loc
                    drive_sim = now
                    phase = 'drive'
                    control = carla.VehicleControl(throttle=cfg['throttle'], steer=0.0)
                    vehicle.apply_control(control)
                    event = 'drive_command'
                    result['drive_command_sim_s'] = now
                    print('가속 시작: throttle=0.25, steer=0', flush=True)
                distance = loc.distance(start_location) if start_location is not None else 0.0
                max_distance = max(max_distance, distance)
                max_speed = max(max_speed, speed)
                if phase == 'drive' and (now-drive_sim >= cfg['brake_after_sim_s']
                        or distance >= cfg['brake_after_distance_m'] or speed >= cfg['brake_at_speed_m_s']):
                    phase = 'brake'
                    brake_sim = now
                    control = carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0)
                    vehicle.apply_control(control)
                    event = 'brake_command'
                    result['brake_trigger'] = [name for name, met in (
                        ('주행 시뮬레이션 시간 3초', now-drive_sim >= cfg['brake_after_sim_s']),
                        ('이동거리 5m', distance >= cfg['brake_after_distance_m']),
                        ('속도 3m/s', speed >= cfg['brake_at_speed_m_s'])) if met]
                    result.update(brake_command_sim_s=now, brake_command_trial_sim_s=now-first_sim,
                                  brake_command_wall_s=time.monotonic()-trial_wall,
                                  brake_command_speed_m_s=speed)
                    print(f'제동 명령: 시험 {now-first_sim:.3f}초, 속도 {speed:.3f}m/s', flush=True)
                if phase == 'brake':
                    if speed <= cfg['stopped_speed_m_s']:
                        if stop_since is None:
                            stop_since = now
                        if now-stop_since >= cfg['stopped_hold_sim_s']:
                            phase = 'stopped'
                            event = 'stop_confirmed'
                            result.update(stop_confirmed_sim_s=now,
                                          stop_confirmed_trial_sim_s=now-first_sim,
                                          stopped_hold_sim_s=now-stop_since,
                                          stop_confirmed_wall_s=time.monotonic()-trial_wall,
                                          brake_to_stop_confirmed_sim_s=now-brake_sim)
                    else:
                        stop_since = None
                writer.writerow(dict(frame=snap.frame, sim_time_s=now, trial_sim_s=now-first_sim,
                    wall_elapsed_s=time.monotonic()-trial_wall, phase=phase,
                    x_m=loc.x, y_m=loc.y, z_m=loc.z, speed_m_s=speed,
                    distance_from_start_m=distance, throttle=control.throttle,
                    brake=control.brake, steer=control.steer, hand_brake=int(control.hand_brake), event=event))
                f.flush()
                sample_count += 1
                result.update(sample_count=sample_count, max_speed_m_s=max_speed,
                              max_distance_from_start_m=max_distance,
                              trial_sim_duration_s=now-first_sim,
                              trial_wall_duration_s=time.monotonic()-trial_wall)
                if phase == 'stopped':
                    if max_distance < cfg['minimum_motion_m']:
                        raise RuntimeError('정지 기준은 충족했으나 이동거리 0.5m 미달')
                    result.update(status='성공', motion_stop_status='성공',
                                  termination_reason='이동 및 정지 유지 조건 충족')
                    print('정지 판정 성공. 5초 동안 화면을 유지한 뒤 시험 차량만 정리합니다.', flush=True)
                    time.sleep(5)
                    break
    except BaseException as exc:
        result['termination_reason'] = str(exc)
        result['errors'].append(traceback.format_exc())
        traceback.print_exc()
    finally:
        if vehicle is not None:
            try:
                vehicle.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
            except Exception:
                result['errors'].append('정리 전 제동 오류:\n'+traceback.format_exc())
            try:
                destroy_and_confirm(world, vehicle, result, cfg['cleanup_wait_timeout_s'])
            except Exception:
                result['cleanup_status'] = '실패'
                result['errors'].append('차량 정리 오류:\n'+traceback.format_exc())
        if original_view is not None:
            try:
                spectator.set_transform(original_view)
                result['spectator_restored'] = True
            except Exception:
                result['spectator_restored'] = False
                result['errors'].append('관찰 시점 복원 오류:\n'+traceback.format_exc())
        if world is not None and 'actor_ids_before' in result:
            try:
                result['world_settings_after'] = scalar_attributes(world.get_settings())
                result['world_settings_unchanged'] = result['world_settings_after'] == result['world_settings_before']
                actors_after = world.get_actors()
                result['actor_ids_after'] = sorted(a.id for a in actors_after)
                result['baseline_actors_preserved'] = result['actor_ids_after'] == result['actor_ids_before']
                result['vehicles_after'] = [a.id for a in actors_after.filter('vehicle.*')]
                result['weather_after'] = scalar_attributes(world.get_weather())
                if not result['world_settings_unchanged'] or not result['baseline_actors_preserved']:
                    raise RuntimeError('시험 전후 월드 설정 또는 객체 목록 불일치: 임의 복원/제거 없이 중단')
            except Exception:
                result['errors'].append('시험 후 상태 확인 오류:\n'+traceback.format_exc())
        if result['errors']:
            result['status'] = '실패'
            if result['motion_stop_status'] == '성공':
                result['termination_reason'] = '주행·정지는 성공했으나 정리 또는 복원 중 오류'
        result['program_wall_duration_s'] = time.monotonic()-program_start
        with (out / 'summary.json').open('x', encoding='utf-8') as f:
            json.dump(result, f, ensure_ascii=False, indent=2)
        with (out / 'summary.md').open('x', encoding='utf-8') as f:
            f.write('# 차량 1대 고정 입력 주행·제동 시험\n\n')
            f.write('팀 작성 부분: 조건 기반 가속·제동, 정지 판정, CSV/요약 저장, 시험 객체 정리.\n\n')
            f.write('CARLA 기본 기능: 지도·차량 물리·생성·상태 조회·제어 API. 장애물 인식 없음.\n\n')
            f.write('충돌 및 FPS: 미측정. 서버 종료: 시도하지 않음. 기존 Vulkan 종료 문제 미해결.\n\n')
            f.write('CSV: 위치/거리 m, 속도 m/s, 시간 s. sim_time은 서버 시뮬레이션 시간, wall_elapsed는 시험 실제 경과 시간.\n\n')
            f.write('throttle/brake/steer는 행 시점의 명령값이며 관측 상태에 즉시 반영됐다는 뜻은 아님.\n\n')
            f.write('```json\n'+json.dumps(result, ensure_ascii=False, indent=2)+'\n```\n')
        print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
    return 0 if result['status'] == '성공' else 1


if __name__ == '__main__':
    sys.exit(main())
