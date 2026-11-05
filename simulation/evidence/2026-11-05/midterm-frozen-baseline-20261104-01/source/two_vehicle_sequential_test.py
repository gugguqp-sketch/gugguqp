#!/usr/bin/env python3
"""분리된 직선에서 A→B 고정 순서로 수행하는 두 차량 입출력 시험.

통행 순서 협의/관측 기반 자율주행 정책이 아니다. 제어기는 자기 상태만 받는다.
공식 충돌 센서 참고: CARLA 0.9.15 PythonAPI/examples/manual_control.py.
서버 시작, 맵 변경, world.tick, 월드 설정 변경은 수행하지 않는다.
"""
import argparse
import csv
from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import queue
import select
import subprocess
import sys
import time
import traceback

import carla
from minimal_drive_stop import destroy_and_confirm, pose, scalar_attributes


CONFIG = dict(vehicle_model='vehicle.tesla.model3', throttle=0.25, steer=0.0,
              drive_sim_s=3.0, drive_distance_m=5.0, speed_limit_m_s=3.0,
              stopped_speed_m_s=0.1, stopped_hold_sim_s=1.0,
              waiting_displacement_m=0.1, minimum_motion_m=0.5,
              max_trial_sim_s=30.0, max_trial_wall_s=90.0,
              spawn_separation_m=50.0, corridor_separation_m=20.0,
              straight_length_m=30, rpc_timeout_s=5.0,
              cleanup_timeout_s=5.0, confirmation_timeout_s=180.0)


def sensor_listening(sensor):
    value = sensor.is_listening()
    if not isinstance(value, bool):
        raise TypeError('센서 수신 상태가 bool이 아님')
    return value


def write_json_new(path, data):
    # 변환 오류일 때 불완전한 JSON 파일을 만들지 않는다.
    encoded = json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)
    with path.open('x', encoding='utf-8') as f:
        f.write(encoded)


def serializable_summary(summary):
    """예외적인 기록 값은 명시적으로 표시하고 전체 결과를 실패로 남긴다."""
    issues = []
    def visit(value, path):
        if value is None or isinstance(value, (bool, str, int)):
            return value
        if isinstance(value, float) and math.isfinite(value):
            return value
        if isinstance(value, dict):
            return {str(k): visit(v, path+'.'+str(k)) for k, v in value.items()}
        if isinstance(value, (list, tuple)):
            return [visit(v, path+f'[{i}]') for i, v in enumerate(value)]
        issues.append(path+': 저장 불가 자료형 '+type(value).__name__)
        return {'serialization_error_type': type(value).__name__}
    result = visit(summary, 'summary')
    if issues:
        result['status'] = '실패'
        result.setdefault('errors', []).extend(issues)
        result['serialization_errors'] = issues
    return result


def distance(a, b):
    return math.sqrt(sum((a[k]-b[k])**2 for k in ('x', 'y', 'z')))


@dataclass
class OwnVehicleController:
    """자기 상태만 받는 고정 입력 제어기."""
    name: str
    phase: str = 'WAIT'
    anchor: dict = field(default_factory=dict)
    start_pose: dict = field(default_factory=dict)
    drive_started: float = 0.0
    stop_since: float | None = None
    metrics: dict = field(default_factory=dict)

    def update(self, now, own_pose, own_speed, start=False):
        event = ''
        if not self.anchor:
            self.anchor = dict(own_pose)
        if self.phase in ('WAIT', 'DONE'):
            moved = distance(own_pose, self.anchor)
            self.metrics['max_wait_speed_m_s'] = max(self.metrics.get('max_wait_speed_m_s', 0), own_speed)
            self.metrics['max_wait_displacement_m'] = max(self.metrics.get('max_wait_displacement_m', 0), moved)
            if own_speed > CONFIG['stopped_speed_m_s'] or moved > CONFIG['waiting_displacement_m']:
                raise RuntimeError(self.name+' 대기 유지 조건 초과')
        if start:
            if self.phase != 'WAIT':
                raise RuntimeError(self.name+' 중복 시작 신호')
            self.phase = 'DRIVE'
            self.drive_started = now
            self.start_pose = dict(own_pose)
            self.metrics.update(drive_command_sim_s=now, drive_initial_pose=dict(own_pose),
                                drive_initial_speed_m_s=own_speed)
            event = 'drive_command'
        moved = distance(own_pose, self.start_pose) if self.start_pose else 0.0
        self.metrics['max_distance_from_drive_start_m'] = max(self.metrics.get('max_distance_from_drive_start_m', 0), moved)
        self.metrics['max_speed_m_s'] = max(self.metrics.get('max_speed_m_s', 0), own_speed)
        if self.phase == 'DRIVE' and (now-self.drive_started >= CONFIG['drive_sim_s']
                or moved >= CONFIG['drive_distance_m'] or own_speed >= CONFIG['speed_limit_m_s']):
            self.phase = 'BRAKE'
            self.metrics.update(brake_command_sim_s=now, brake_command_speed_m_s=own_speed,
                                brake_command_pose=dict(own_pose))
            event = 'brake_command'
        if self.phase == 'BRAKE':
            if own_speed <= CONFIG['stopped_speed_m_s']:
                if self.stop_since is None:
                    self.stop_since = now
                    self.metrics.update(low_speed_start_sim_s=now, low_speed_start_pose=dict(own_pose))
                if now-self.stop_since >= CONFIG['stopped_hold_sim_s']:
                    if moved < CONFIG['minimum_motion_m']:
                        raise RuntimeError(self.name+' 최소 이동거리 미달')
                    self.phase = 'DONE'
                    self.anchor = dict(own_pose)
                    self.metrics.update(stop_confirmed_sim_s=now, stopped_hold_sim_s=now-self.stop_since,
                                        stop_confirmed_pose=dict(own_pose))
                    event = 'stop_confirmed'
            else:
                self.stop_since = None
        throttle = CONFIG['throttle'] if self.phase == 'DRIVE' else 0.0
        brake = 0.0 if self.phase == 'DRIVE' else 1.0
        hand = self.phase in ('WAIT', 'DONE')
        return dict(throttle=throttle, brake=brake, steer=0.0, hand_brake=hand), event


def server_pid():
    p = subprocess.run(['pgrep', '-af', r'^/.*/CarlaUE4-Linux-Shipping( |$)'],
                       capture_output=True, text=True)
    lines = p.stdout.strip().splitlines()
    if len(lines) != 1:
        raise RuntimeError('실행 중인 CARLA 서버가 정확히 한 개여야 함')
    return int(lines[0].split()[0])


def connect():
    pid = server_pid()
    client = carla.Client('localhost', 2000)
    client.set_timeout(CONFIG['rpc_timeout_s'])
    world = client.get_world()
    if client.get_server_version() != '0.9.15' or client.get_client_version() != '0.9.15':
        raise RuntimeError('서버/API 0.9.15 필요')
    if world.get_map().name.rsplit('/', 1)[-1] != 'Town01':
        raise RuntimeError('Town01이 아님: 맵 변경 없이 중단')
    if world.get_settings().synchronous_mode:
        raise RuntimeError('비동기 월드 필요: 설정 변경 없이 중단')
    actors = world.get_actors()
    if any(len(actors.filter(pattern)) for pattern in ('vehicle.*', 'walker.*', 'sensor.*')):
        raise RuntimeError('기존 차량/보행자/센서가 있어 중단; 임의 제거하지 않음')
    return client, world, pid


def choose_layout(world):
    m = world.get_map()
    candidates = []
    for index, transform in enumerate(m.get_spawn_points()):
        wp = m.get_waypoint(transform.location)
        if wp is None or wp.is_junction:
            continue
        points = [pose(wp.transform)]
        for _ in range(CONFIG['straight_length_m']):
            following = wp.next(1.0)
            if len(following) != 1:
                break
            wp = following[0]
            yaw_difference = (wp.transform.rotation.yaw-transform.rotation.yaw+180) % 360-180
            if wp.is_junction or abs(yaw_difference) > 2:
                break
            points.append(pose(wp.transform))
        if len(points) == CONFIG['straight_length_m']+1:
            candidates.append((index, transform, points))
    for a in candidates:
        for b in candidates:
            if a[0] >= b[0] or a[1].location.distance(b[1].location) < CONFIG['spawn_separation_m']:
                continue
            separation = min(distance(p, q) for p in a[2] for q in b[2])
            if separation >= CONFIG['corridor_separation_m']:
                return dict(A=dict(spawn_index=a[0], spawn_pose=pose(a[1]), route_points=a[2]),
                            B=dict(spawn_index=b[0], spawn_pose=pose(b[1]), route_points=b[2]),
                            sampled_corridor_separation_m=separation,
                            spawn_separation_m=a[1].location.distance(b[1].location)), [a[1], b[1]]
    raise RuntimeError('충분히 분리된 직선 위치 두 곳을 찾지 못함')


class ResourceSampler:
    def __init__(self, pid):
        self.pid = pid
        self.previous = None

    def read(self, wall_s, sim_s):
        row = dict(wall_elapsed_s=wall_s, trial_sim_s=sim_s,
                   available_ram_bytes=None, swap_used_bytes=None,
                   carla_rss_bytes=None, carla_cpu_percent_one_core=None, error='')
        try:
            mem = {line.split(':')[0]: int(line.split()[1])*1024
                   for line in Path('/proc/meminfo').read_text().splitlines() if line.split()[1].isdigit()}
            row.update(available_ram_bytes=mem['MemAvailable'], swap_used_bytes=mem['SwapTotal']-mem['SwapFree'])
            for line in Path(f'/proc/{self.pid}/status').read_text().splitlines():
                if line.startswith('VmRSS:'):
                    row['carla_rss_bytes'] = int(line.split()[1])*1024
            fields = Path(f'/proc/{self.pid}/stat').read_text().rsplit(')', 1)[1].split()
            cpu = (int(fields[11])+int(fields[12]))/os.sysconf('SC_CLK_TCK')
            stamp = time.monotonic()
            if self.previous is not None and stamp > self.previous[0]:
                row['carla_cpu_percent_one_core'] = 100*(cpu-self.previous[1])/(stamp-self.previous[0])
            self.previous = (stamp, cpu)
        except Exception as exc:
            row['error'] = str(exc)
        return row


def camera_for(transform):
    fwd = transform.get_forward_vector()
    return carla.Transform(carla.Location(x=transform.location.x-10*fwd.x,
        y=transform.location.y-10*fwd.y, z=transform.location.z+7),
        carla.Rotation(pitch=-25, yaw=transform.rotation.yaw))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inspect-layout', action='store_true', help='배치 후보 조회만 수행, 파일/객체 변경 없음')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.inspect_layout:
        _, world, pid = connect()
        layout, _ = choose_layout(world)
        print(json.dumps(dict(server_pid=pid, map=world.get_map().name, layout=layout), ensure_ascii=False, indent=2))
        return 0
    if args.output is None:
        parser.error('--output 필요')
    out = args.output
    out.mkdir(exist_ok=False)
    summary = dict(run_id=out.parent.name+'/'+out.name, status='실패', config=CONFIG,
                   test_scope='두 차량 고정 순서 입출력 시험; 통행 협의/자율주행 정책 아님',
                   world_settings_changed=False, server_shutdown='시도하지 않음',
                   fps='미측정', gpu_utilization='미측정', collision_status='미측정',
                   collision_monitor_completed=False,
                   errors=[], cleanup={}, sensors={}, vehicles={})
    world = spectator = original_view = None
    baseline_ids = settings_before = None
    vehicles, sensors, owned = {}, {}, []
    controllers = {name: OwnVehicleController(name) for name in ('A', 'B')}
    events = queue.SimpleQueue()
    collisions, resources, files = [], [], []
    started = time.monotonic()
    def callback(name, event):
        try:
            impulse = event.normal_impulse
            events.put(dict(vehicle=name, frame=event.frame, sim_time_s=event.timestamp,
                            other_actor_id=event.other_actor.id, other_actor_type=event.other_actor.type_id,
                            impulse_x=impulse.x, impulse_y=impulse.y, impulse_z=impulse.z,
                            callback_error=''))
        except Exception:
            events.put(dict(vehicle=name, callback_error=traceback.format_exc()))
    def drain():
        while True:
            try:
                collisions.append(events.get_nowait())
            except queue.Empty:
                return
    def check_collisions():
        drain()
        if collisions:
            raise RuntimeError('충돌 이벤트 또는 충돌 센서 콜백 오류: 이동 중단')
    try:
        client, world, pid = connect()
        baseline_ids = sorted(a.id for a in world.get_actors())
        settings_before = scalar_attributes(world.get_settings())
        layout, transforms = choose_layout(world)
        summary.update(server_pid=pid, server_version=client.get_server_version(),
                       client_version=client.get_client_version(), map=world.get_map().name,
                       world_id=world.id, layout=layout, world_settings_before=settings_before,
                       weather=scalar_attributes(world.get_weather()), actor_ids_before=baseline_ids,
                       random_seed=None, random_seed_note='난수 선택 미사용; 엔진 결정성 보장 아님')
        spectator = world.get_spectator()
        original_view = spectator.get_transform()
        summary['original_spectator_pose'] = pose(original_view)
        for name, transform in zip(('A', 'B'), transforms):
            bp = world.get_blueprint_library().find(CONFIG['vehicle_model'])
            bp.set_attribute('role_name', 'two_vehicle_test_'+name)
            vehicle = world.try_spawn_actor(bp, transform)
            if vehicle is None:
                raise RuntimeError(name+' 생성 실패: 재시도하지 않음')
            owned.append((name, vehicle))
            vehicles[name] = vehicle
            vehicle.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
            summary['vehicles'][name] = dict(id=vehicle.id, model=vehicle.type_id,
                                            attributes=dict(vehicle.attributes), spawn_pose=pose(transform),
                                            bounding_box_extent_m=dict(x=vehicle.bounding_box.extent.x,
                                                                       y=vehicle.bounding_box.extent.y,
                                                                       z=vehicle.bounding_box.extent.z))
            sensor = world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),
                                       carla.Transform(), attach_to=vehicle)
            owned.append((name+'_collision', sensor))
            sensors[name] = sensor
            summary['sensors'][name] = dict(id=sensor.id, listening=False)
            sensor.listen(lambda event, name=name: callback(name, event))
            summary['sensors'][name]['listening'] = sensor_listening(sensor)
            if not summary['sensors'][name]['listening']:
                raise RuntimeError(name+' 충돌 센서 수신 등록 실패')
        half_diagonals = [math.hypot(v.bounding_box.extent.x, v.bounding_box.extent.y)
                          for v in vehicles.values()]
        if sum(half_diagonals)+3.0 >= layout['sampled_corridor_separation_m']:
            raise RuntimeError('차량 크기를 고려한 두 이동 구간 여유 거리 부족')
        write_json_new(out/'config.json', summary)
        spectator.set_transform(camera_for(transforms[0]))
        print('두 차량과 충돌 센서 생성 완료. 현재 화면은 A입니다. 확인 후 go 입력(180초 제한).', flush=True)
        ready, _, _ = select.select([sys.stdin], [], [], CONFIG['confirmation_timeout_s'])
        if not ready or sys.stdin.readline().strip() != 'go':
            raise RuntimeError('화면 확인 대기 만료/취소: 주행하지 않음')
        summary['visual_confirmation'] = '사용자 시작 화면 확인; 두 차량 주행 관찰은 별도 확인 필요'
        check_collisions()
        fields = ['vehicle', 'actor_id', 'frame', 'sim_time_s', 'trial_sim_s', 'wall_elapsed_s',
                  'phase', 'x_m', 'y_m', 'z_m', 'speed_m_s', 'throttle', 'brake', 'steer', 'hand_brake', 'event']
        writers = {}
        for name in vehicles:
            f = (out/f'vehicle-{name}.csv').open('x', newline='', encoding='utf-8')
            files.append(f);writers[name] = csv.DictWriter(f, fieldnames=fields);writers[name].writeheader()
        sampler = ResourceSampler(pid)
        trial_wall = time.monotonic()
        first_sim = None
        next_resource = 0.0
        done_since = None
        previous_frame = -1
        sequence = 'SETTLE'
        row_counts = {'A': 0, 'B': 0}
        while True:
            elapsed = time.monotonic()-trial_wall
            if elapsed >= CONFIG['max_trial_wall_s']:
                raise TimeoutError('실제 시험 시간 90초 초과')
            snap = world.wait_for_tick(min(CONFIG['rpc_timeout_s'], CONFIG['max_trial_wall_s']-elapsed))
            if snap is None or snap.id != summary['world_id']:
                raise RuntimeError('새 월드 상태 수신 실패 또는 월드 변경')
            if snap.frame <= previous_frame:
                continue
            previous_frame = snap.frame
            now = snap.timestamp.elapsed_seconds
            if first_sim is None:
                first_sim = now
                summary['collision_observation_start_sim_s'] = now
            relative = now-first_sim
            if relative > CONFIG['max_trial_sim_s']:
                raise TimeoutError('시뮬레이션 시험 시간 30초 초과')
            check_collisions()
            for name, sensor in sensors.items():
                if not sensor_listening(sensor) or snap.find(sensor.id) is None:
                    raise RuntimeError(name+' 충돌 센서 상태 확인 실패')
            states = {}
            for name, vehicle in vehicles.items():
                actor = snap.find(vehicle.id)
                if actor is None:
                    raise RuntimeError(name+' 차량 상태 누락')
                v = actor.get_velocity()
                states[name] = (pose(actor.get_transform()), math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z))
            start_name = None
            if sequence == 'SETTLE' and relative >= 1.0:
                start_name = 'A';sequence = 'A'
                summary['wait_checks_start_sim_s'] = now
            elif sequence == 'A' and controllers['A'].phase == 'DONE':
                check_collisions()
                start_name = 'B';sequence = 'B'
                spectator.set_transform(camera_for(transforms[1]))
                print('A 정지 확인. B 화면으로 옮겨 고정 시험 순서의 두 번째 단계를 시작합니다.', flush=True)
            for name in ('A', 'B'):
                own_pose, speed = states[name]
                if sequence == 'SETTLE':
                    control = dict(throttle=0.0, brake=1.0, steer=0.0, hand_brake=True)
                    event = '';phase = 'SETTLE'
                else:
                    control, event = controllers[name].update(now, own_pose, speed, start=name == start_name)
                    phase = controllers[name].phase
                vehicles[name].apply_control(carla.VehicleControl(**control))
                writers[name].writerow(dict(vehicle=name, actor_id=vehicles[name].id, frame=snap.frame,
                    sim_time_s=now, trial_sim_s=relative, wall_elapsed_s=time.monotonic()-trial_wall,
                    phase=phase, x_m=own_pose['x'], y_m=own_pose['y'], z_m=own_pose['z'], speed_m_s=speed,
                    **control, event=event))
                row_counts[name] += 1
                if event:
                    print(f'{name}: {event}, 시뮬레이션 {relative:.3f}초, 속도 {speed:.3f}m/s', flush=True)
            for f in files:
                f.flush()
            elapsed = time.monotonic()-trial_wall
            if elapsed >= next_resource:
                resources.append(sampler.read(elapsed, relative));next_resource = elapsed+1.0
            summary.update(trial_sim_s=relative, trial_wall_s=elapsed, row_counts=dict(row_counts),
                           collision_observation_end_sim_s=now)
            if all(c.phase == 'DONE' for c in controllers.values()):
                if done_since is None:
                    done_since = now
                if now-done_since >= 1.0:
                    check_collisions()
                    summary.update(status='성공', collision_monitor_completed=True,
                                   termination_reason='A/B 주행·정지 및 대기 조건 충족')
                    break
    except BaseException as exc:
        summary['termination_reason'] = str(exc)
        summary['errors'].append(traceback.format_exc())
        traceback.print_exc()
    finally:
        for name, vehicle in vehicles.items():
            try:
                vehicle.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
            except Exception:
                summary['errors'].append(name+' 정리 전 제동 오류:\n'+traceback.format_exc())
        # 콜백 지연을 관찰하는 짧은 실제 대기. 완전한 센서 전달 보장은 아니다.
        if sensors:
            time.sleep(0.5)
        for name, sensor in sensors.items():
            try:
                sensor.stop()
                summary['sensors'][name]['stopped_listening'] = not sensor_listening(sensor)
                if not summary['sensors'][name]['stopped_listening']:
                    raise RuntimeError(name+' 센서 수신이 종료되지 않음')
            except Exception:
                summary['collision_monitor_completed'] = False
                summary['errors'].append(name+' 센서 수신 종료 오류:\n'+traceback.format_exc())
        drain()
        if collisions:
            summary['errors'].append('충돌 이벤트/콜백 오류 수집됨: collisions.json 확인')
        for name, actor in reversed(owned):
            result = {}
            try:
                destroy_and_confirm(world, actor, result, CONFIG['cleanup_timeout_s'])
            except Exception:
                result['cleanup_status'] = '실패'
                summary['errors'].append(name+' 객체 정리 오류:\n'+traceback.format_exc())
            summary['cleanup'][name] = result
        if original_view is not None:
            try:
                spectator.set_transform(original_view);summary['spectator_restored'] = True
            except Exception:
                summary['errors'].append('관찰 시점 복원 오류:\n'+traceback.format_exc())
        if world is not None and baseline_ids is not None:
            try:
                summary['actor_ids_after'] = sorted(a.id for a in world.get_actors())
                summary['world_settings_after'] = scalar_attributes(world.get_settings())
                if summary['actor_ids_after'] != baseline_ids or summary['world_settings_after'] != settings_before:
                    raise RuntimeError('기존 객체 또는 월드 설정 변화 확인: 다른 객체는 변경하지 않음')
            except Exception:
                summary['errors'].append('최종 상태 확인 오류:\n'+traceback.format_exc())
        for f in files:
            f.close()
        summary['controllers'] = {name:dict(phase=c.phase, **c.metrics) for name, c in controllers.items()}
        summary['collision_events'] = len([e for e in collisions if not e.get('callback_error')])
        summary['collision_callback_errors'] = len([e for e in collisions if e.get('callback_error')])
        if summary['collision_callback_errors']:
            summary['collision_monitor_completed'] = False
        if collisions:
            summary['collision_status'] = '이벤트 또는 수신 오류 수집됨; 상세 파일 확인 필요'
        elif summary['collision_monitor_completed']:
            summary['collision_status'] = '관측 기간 충돌 이벤트 미수신; 충돌 불가능 증명 아님'
        else:
            summary['collision_status'] = '전체 시험 구간 측정 미완료: 충돌 없음으로 판정하지 않음'
        if summary['errors']:
            summary['status'] = '실패'
        summary['program_wall_s'] = time.monotonic()-started
        try:
            write_json_new(out/'collisions.json', collisions)
        except Exception:
            summary['status'] = '실패'
            summary['errors'].append('충돌 기록 저장 오류:\n'+traceback.format_exc())
        resource_fields = ['wall_elapsed_s', 'trial_sim_s', 'available_ram_bytes', 'swap_used_bytes',
                           'carla_rss_bytes', 'carla_cpu_percent_one_core', 'error']
        try:
            with (out/'resources.csv').open('x', newline='', encoding='utf-8') as f:
                writer = csv.DictWriter(f, fieldnames=resource_fields);writer.writeheader();writer.writerows(resources)
        except Exception:
            summary['status'] = '실패'
            summary['errors'].append('자원 기록 저장 오류:\n'+traceback.format_exc())
        summary = serializable_summary(summary)
        write_json_new(out/'summary.json', summary)
        with (out/'summary.md').open('x', encoding='utf-8') as f:
            f.write('# 두 차량 고정 순서 시험\n\n통행 협의/제조사 호환/인식/보행자 안전 제어는 미구현입니다.\n\n')
            f.write('위치 m, 속도 m/s, 시간 s. 차량별 CSV의 제어값은 해당 상태를 읽고 보낸 명령입니다.\n\n')
            f.write('자원 표본은 약1초 간격, CPU는 코어 하나를100%로 한 서버 프로세스 사용량, RAM은 프로세스 RSS와 시스템 가용량입니다. GPU/FPS 및 정확한 최대 사용량은 미측정입니다.\n\n')
            f.write('충돌 이벤트 미수신은 모든 충돌 가능성을 배제하지 않습니다. 서버 종료는 별도이며 기존 Vulkan 종료 문제가 남아 있습니다.\n\n')
            f.write('```json\n'+json.dumps(summary, ensure_ascii=False, indent=2)+'\n```\n')
        print(json.dumps(summary, ensure_ascii=False, indent=2), flush=True)
    return 0 if summary['status'] == '성공' else 1


if __name__ == '__main__':
    sys.exit(main())
