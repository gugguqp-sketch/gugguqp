#!/usr/bin/env python3
"""Town01 road4/lane-1에서 차량 한 대의 정지선 앞 정지 시험.

서버 시작/맵 변경/명시적 tick/월드 설정 변경 없음. 실제 실행은 별도 승인 후.
기존 성공 코드의 연결 검사, 기록, 충돌 상태 및 객체 정리를 재사용한다.
"""
import argparse
import csv
from dataclasses import dataclass, field
from collections import deque
import math
from pathlib import Path
import queue
import select
import sys
import time
import traceback

import carla
from minimal_drive_stop import destroy_and_confirm, pose, scalar_attributes
from two_vehicle_sequential_test import (
    connect, ResourceSampler, sensor_listening, write_json_new, serializable_summary,
)

CFG = dict(road_id=4, lane_id=-1, spawn_s_m=10.0, stop_line_s_m=25.0,
           target_front_s_m=24.0, target_tolerance_m=0.5,
           cruise_m_s=1.0, fail_speed_m_s=1.5, max_throttle=0.12,
           throttle_rise_per_s=0.08, target_speed_rise_m_s2=0.5,
           prediction_horizon_s=0.15, preventive_speed_margin_m_s=0.1,
           derivative_window_s=0.1,
           final_brake_distance_m=0.3, final_brake_speed_m_s=0.2,
           preventive_brake_hold_s=0.2, launch_timeout_sim_s=3.0,
           stop_speed_m_s=0.1, hold_sim_s=1.0, minimum_motion_m=0.5,
           side_margin_m=0.3, max_heading_error_deg=2.0,
           max_trial_sim_s=20.0, max_trial_wall_s=60.0,
           settle_sim_s=1.0, confirmation_wall_s=180.0,
           rpc_timeout_s=5.0, cleanup_timeout_s=5.0)


def heading_error(a, b):
    return abs((a-b+180.0) % 360.0-180.0)


def make_control(values, manual_first_gear=False):
    return carla.VehicleControl(**values, manual_gear_shift=manual_first_gear,
                                gear=1 if manual_first_gear else 0, reverse=False)


def require_first_gear(reported):
    if reported['reported_gear'] != 1 or not reported['reported_manual_gear_shift'] or reported['reported_reverse']:
        raise RuntimeError('전진 1단 적용 미확인: 가속 중단')


def read_reported_control(vehicle, world, state_frame, world_id):
    """최근 서버 보고 제어값. 상태 표본과 같은 프레임인지 별도로 표시한다."""
    before = world.get_snapshot()
    u = vehicle.get_control()
    after = world.get_snapshot()
    if before.id != world_id or after.id != world_id:
        raise RuntimeError('제어 보고값 조회 중 월드 변경')
    return dict(control_frame_before=before.frame, control_frame_after=after.frame,
                control_frame_matches_state=before.frame == state_frame == after.frame,
                reported_throttle=u.throttle, reported_brake=u.brake,
                reported_steer=u.steer, reported_hand_brake=u.hand_brake,
                reported_gear=u.gear, reported_reverse=u.reverse,
                reported_manual_gear_shift=u.manual_gear_shift)


def footprint(box, transform, reference):
    """외곽의 중심 오프셋/회전을 포함한 꼭짓점을 직선 기준축에 투영."""
    yaw = math.radians(reference.rotation.yaw)
    ux, uy = math.cos(yaw), math.sin(yaw)
    projected = []
    for v in box.get_world_vertices(transform):
        dx, dy = v.x-reference.location.x, v.y-reference.location.y
        projected.append((CFG['stop_line_s_m']+dx*ux+dy*uy, -dx*uy+dy*ux))
    values = [v for pair in projected for v in pair]
    if not all(math.isfinite(v) for v in values):
        raise RuntimeError('차량 외곽 좌표가 유한한 숫자가 아님')
    return dict(front_s_m=max(x[0] for x in projected),
                rear_s_m=min(x[0] for x in projected),
                lateral_min_m=min(x[1] for x in projected),
                lateral_max_m=max(x[1] for x in projected))


@dataclass
class StopController:
    initial_front_s_m: float
    phase: str = 'APPROACH'
    low_since: float | None = None
    previous_time: float | None = None
    previous_speed: float = 0.0
    started_time: float | None = None
    last_throttle: float = 0.0
    brake_until: float = -1.0
    positive_acceleration_m_s2: float = 0.0
    predicted_speed_m_s: float = 0.0
    control_reason: str = '미시작'
    speed_history: deque = field(default_factory=deque)

    def update(self, now, front, speed):
        if not all(math.isfinite(x) for x in (now, front, speed)) or speed < 0:
            raise RuntimeError('유효하지 않은 상태 입력')
        if self.previous_time is not None and now <= self.previous_time:
            raise RuntimeError('시간이 증가하지 않음')
        dt = 0.0 if self.previous_time is None else now-self.previous_time
        self.speed_history.append((now, speed))
        cutoff = now-CFG['derivative_window_s']
        while len(self.speed_history) > 1 and self.speed_history[1][0] <= cutoff:
            self.speed_history.popleft()
        old_time, old_speed = self.speed_history[0]
        span = now-old_time
        self.positive_acceleration_m_s2 = (
            max(0.0, (speed-old_speed)/span) if span >= CFG['derivative_window_s']-1e-9 else 0.0)
        self.predicted_speed_m_s = speed+self.positive_acceleration_m_s2*CFG['prediction_horizon_s']
        self.previous_time, self.previous_speed = now, speed
        if self.started_time is None:
            self.started_time = now
        if speed > CFG['fail_speed_m_s']:
            raise RuntimeError('속도 제한 1.5m/s 초과')
        if front > CFG['stop_line_s_m']:
            raise RuntimeError('차량 앞쪽 외곽 정지선 침범')
        if front > CFG['target_front_s_m']+CFG['target_tolerance_m']:
            raise RuntimeError('정지 목표 허용 범위 초과')
        if front < self.initial_front_s_m-0.1:
            raise RuntimeError('초기 위치보다 뒤로 이동')
        remaining = CFG['target_front_s_m']-front
        desired = min(CFG['cruise_m_s'], max(0.0, 0.8*remaining),
                      (now-self.started_time)*CFG['target_speed_rise_m_s2'])
        event = ''
        final_brake_ready = (remaining <= 0.15 or
                             (remaining <= CFG['final_brake_distance_m'] and
                              speed <= CFG['final_brake_speed_m_s']))
        if self.phase == 'APPROACH' and final_brake_ready:
            self.phase = 'BRAKE'
            event = 'final_brake_command'
        if self.phase == 'APPROACH':
            if now-self.started_time >= CFG['launch_timeout_sim_s'] and front-self.initial_front_s_m < 0.05:
                raise RuntimeError('출발 응답 지연: 3초 동안 앞쪽 외곽 이동 0.05m 미만')
            if self.predicted_speed_m_s > desired+CFG['preventive_speed_margin_m_s']:
                self.brake_until = now+CFG['preventive_brake_hold_s']
            if now < self.brake_until:
                self.last_throttle = 0.0
                self.control_reason = '속도 상승 예방 제동'
                return dict(throttle=0.0, brake=1.0, steer=0.0,
                            hand_brake=False), event, desired
            error = desired-speed
            wanted = max(0.0, 0.35*error-0.04*self.positive_acceleration_m_s2)
            throttle = min(CFG['max_throttle'], wanted,
                           self.last_throttle+CFG['throttle_rise_per_s']*dt)
            self.last_throttle = throttle
            self.control_reason = '거리·속도·상승률 기반 접근'
            return dict(throttle=throttle,
                        brake=min(1.0, max(0.0, -2.0*error)), steer=0.0,
                        hand_brake=False), event, desired
        self.last_throttle = 0.0
        self.control_reason = '최종 정지 제동'
        if speed <= CFG['stop_speed_m_s']:
            if self.low_since is None:
                self.low_since = now
            if now-self.low_since >= CFG['hold_sim_s'] and self.phase != 'DONE':
                if abs(remaining) > CFG['target_tolerance_m']:
                    raise RuntimeError('정지 위치 허용 범위 밖')
                if front-self.initial_front_s_m < CFG['minimum_motion_m']:
                    raise RuntimeError('최소 이동거리 미달')
                self.phase = 'DONE'
                event = 'stop_confirmed'
        else:
            self.low_since = None
        return dict(throttle=0.0, brake=1.0, steer=0.0,
                    hand_brake=self.phase == 'DONE'), event, 0.0


def inspect_route(world):
    m = world.get_map()
    ref = m.get_waypoint_xodr(CFG['road_id'], CFG['lane_id'], CFG['stop_line_s_m'])
    if ref is None or ref.is_junction:
        raise RuntimeError('정지선 지도점 없음/교차로')
    points = []
    for s in range(7, 31):
        wp = m.get_waypoint_xodr(CFG['road_id'], CFG['lane_id'], float(s))
        if wp is None or wp.is_junction or wp.lane_type != carla.LaneType.Driving:
            raise RuntimeError('직선 경로 지도점 확인 실패')
        if heading_error(wp.transform.rotation.yaw, ref.transform.rotation.yaw) > 0.5:
            raise RuntimeError('직선 기준축 사용에 부적합한 방향 변화')
        # 직선 투영 거리와 지도 s의 차이를 검사한다.
        d = wp.transform.location-ref.transform.location
        f = ref.transform.get_forward_vector()
        if abs(CFG['stop_line_s_m']+d.x*f.x+d.y*f.y-s) > 0.05:
            raise RuntimeError('지도 거리와 직선 투영 거리 불일치')
        points.append(dict(s_m=s, lane_width_m=wp.lane_width, **pose(wp.transform)))
    start = m.get_waypoint_xodr(CFG['road_id'], CFG['lane_id'], CFG['spawn_s_m'])
    t = start.transform
    spawn = carla.Transform(carla.Location(x=t.location.x, y=t.location.y,
                                         z=t.location.z+0.3), t.rotation)
    return ref.transform, spawn, points


def run(out, manual_first_gear=False):
    out.mkdir(exist_ok=False)
    summary = dict(status='실패', schema_version=3, config=CFG, errors=[], cleanup={},
                   transmission_mode='수동 전진1단 진단' if manual_first_gear else '자동 변속',
                   scope='지도 정지선까지 거리 기반 제동; 인식/협의/협소 구간 통과 아님',
                   world_settings_changed=False, server_shutdown='시도하지 않음',
                   unresolved_issue='기존 Vulkan 종료 SIGSEGV 미해결',
                   collision_monitor_completed=False, rows=0)
    world = vehicle = sensor = spectator = original_view = controller = None
    baseline_ids = settings_before = csv_file = None
    owned, collisions, resources = [], [], []
    events = queue.SimpleQueue()
    program_start = time.monotonic()

    def on_collision(e):
        try:
            impulse = e.normal_impulse
            events.put(dict(frame=e.frame, sim_time_s=e.timestamp,
                            other_id=e.other_actor.id, other_type=e.other_actor.type_id,
                            impulse=dict(x=impulse.x, y=impulse.y, z=impulse.z)))
        except Exception:
            events.put(dict(callback_error=traceback.format_exc()))

    def drain():
        while True:
            try:
                collisions.append(events.get_nowait())
            except queue.Empty:
                return

    try:
        client, world, pid = connect()
        baseline_ids = sorted(a.id for a in world.get_actors())
        settings_before = scalar_attributes(world.get_settings())
        ref, spawn, points = inspect_route(world)
        summary.update(server_pid=pid, server_version=client.get_server_version(),
                       client_version=client.get_client_version(), map=world.get_map().name,
                       world_id=world.id, actor_ids_before=baseline_ids,
                       world_settings_before=settings_before, route_points=points,
                       stop_line_reference=pose(ref), spawn_pose=pose(spawn),
                       weather=scalar_attributes(world.get_weather()),
                       random_seed=None, random_note='난수 선택 없음; 결정성 보장 아님')
        bp = world.get_blueprint_library().find('vehicle.tesla.model3')
        bp.set_attribute('role_name', 'stop_line_test_A')
        vehicle = world.try_spawn_actor(bp, spawn)
        if vehicle is None:
            raise RuntimeError('차량 생성 실패: 재시도 없음')
        owned.append(('vehicle', vehicle))
        vehicle.apply_control(make_control(dict(brake=1.0, hand_brake=True), manual_first_gear))
        physics = vehicle.get_physics_control()
        summary['physics_read_only'] = dict(
            scalars=scalar_attributes(physics),
            forward_gears=[scalar_attributes(g) for g in physics.forward_gears],
            wheels=[scalar_attributes(wheel) for wheel in physics.wheels],
            torque_curve=[dict(rpm=v.x, torque_Nm=v.y) for v in physics.torque_curve])
        box = vehicle.bounding_box
        summary.update(vehicle_id=vehicle.id, vehicle_model=vehicle.type_id,
                       vehicle_attributes=dict(vehicle.attributes),
                       bounding_box=dict(location=dict(x=box.location.x, y=box.location.y,
                                                       z=box.location.z),
                                         extent=dict(x=box.extent.x, y=box.extent.y, z=box.extent.z),
                                         rotation=dict(pitch=box.rotation.pitch,
                                                       yaw=box.rotation.yaw, roll=box.rotation.roll)))
        sensor = world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),
                                   carla.Transform(), attach_to=vehicle)
        owned.append(('collision_sensor', sensor))
        sensor.listen(on_collision)
        summary['sensor_id'] = sensor.id
        summary['sensor_listening'] = sensor_listening(sensor)
        if not summary['sensor_listening']:
            raise RuntimeError('충돌 센서 수신 등록 실패')
        write_json_new(out/'config.json', summary)
        spectator = world.get_spectator()
        original_view = spectator.get_transform()
        summary['original_spectator_pose'] = pose(original_view)
        # 출발점부터 정지선까지 한 화면에 넣는 고정 시점. 표시선은 생성하지 않는다.
        spectator.set_transform(carla.Transform(
            carla.Location(x=ref.location.x-7, y=ref.location.y-12, z=ref.location.z+18),
            carla.Rotation(pitch=-55, yaw=90)))
        print('차량1대 생성. 화면 확인 후 go 입력(180초 제한). 아직 정지선 표시선은 없습니다.', flush=True)
        ready, _, _ = select.select([sys.stdin], [], [], CFG['confirmation_wall_s'])
        if not ready or sys.stdin.readline().strip() != 'go':
            raise RuntimeError('화면 확인 대기 만료/취소')
        summary['visual_confirmation'] = '사용자 시작 확인; 주행 관찰 별도 확인 필요'
        csv_file = (out/'vehicle.csv').open('x', newline='', encoding='utf-8')
        fields = ['frame', 'sim_time_s', 'trial_sim_s', 'wall_elapsed_s', 'phase',
                  'x_m', 'y_m', 'z_m', 'speed_m_s', 'front_s_m', 'rear_s_m',
                  'lateral_min_m', 'lateral_max_m', 'distance_to_line_m',
                  'target_error_m', 'desired_speed_m_s', 'throttle', 'brake',
                  'steer', 'hand_brake', 'event', 'error',
                  'vx_m_s', 'vy_m_s', 'vz_m_s', 'longitudinal_speed_m_s',
                  'ax_m_s2', 'ay_m_s2', 'az_m_s2',
                  'positive_speed_derivative_m_s2', 'predicted_speed_m_s', 'control_reason',
                  'control_frame_before', 'control_frame_after', 'control_frame_matches_state',
                  'reported_throttle', 'reported_brake', 'reported_steer',
                  'reported_hand_brake', 'reported_gear', 'reported_reverse',
                  'reported_manual_gear_shift', 'command_gear', 'command_manual_gear_shift']
        writer = csv.DictWriter(csv_file, fieldnames=fields)
        writer.writeheader()
        trial_start, first_sim, last_frame, next_resource = time.monotonic(), None, -1, 0.0
        sampler = ResourceSampler(pid)
        while True:
            wall_elapsed = time.monotonic()-trial_start
            if wall_elapsed >= CFG['max_trial_wall_s']:
                raise TimeoutError('실제 시간 60초 제한')
            snap = world.wait_for_tick(min(CFG['rpc_timeout_s'], CFG['max_trial_wall_s']-wall_elapsed))
            if time.monotonic()-trial_start >= CFG['max_trial_wall_s']:
                raise TimeoutError('새 상태가 실제 시간 제한 이후 도착함')
            if snap is None or snap.id != summary['world_id']:
                raise RuntimeError('월드 상태 누락/월드 변경')
            if snap.frame <= last_frame:
                continue
            last_frame = snap.frame
            now = snap.timestamp.elapsed_seconds
            if first_sim is None:
                first_sim = now
            relative = now-first_sim
            actor = snap.find(vehicle.id)
            if actor is None:
                raise RuntimeError('차량 상태 누락')
            t, vel = actor.get_transform(), actor.get_velocity()
            accel = actor.get_acceleration()
            reported = read_reported_control(vehicle, world, snap.frame, summary['world_id'])
            speed = math.sqrt(vel.x**2+vel.y**2+vel.z**2)
            if not math.isfinite(speed):
                raise RuntimeError('속도가 유한한 숫자가 아님')
            body = footprint(box, t, ref)
            control = dict(throttle=0.0, brake=1.0, steer=0.0, hand_brake=True)
            event, desired, failure = '', 0.0, ''
            controller_updated = False
            phase = 'SETTLE'
            try:
                if relative > CFG['max_trial_sim_s']:
                    raise TimeoutError('시뮬레이션 시간 20초 제한')
                drain()
                if collisions:
                    raise RuntimeError('충돌 이벤트/수신 오류')
                if not sensor_listening(sensor) or snap.find(sensor.id) is None:
                    raise RuntimeError('충돌 센서 상태 누락')
                half_width = min(p['lane_width_m'] for p in points)/2-CFG['side_margin_m']
                if body['lateral_min_m'] < -half_width or body['lateral_max_m'] > half_width:
                    raise RuntimeError('차량 외곽의 차로 여유 폭 위반')
                if heading_error(t.rotation.yaw, ref.rotation.yaw) > CFG['max_heading_error_deg']:
                    raise RuntimeError('직선 방향 오차 초과')
                if body['front_s_m'] > CFG['stop_line_s_m']:
                    raise RuntimeError('정지선 침범')
                if speed > CFG['fail_speed_m_s']:
                    raise RuntimeError('속도 제한 1.5m/s 초과')
                if relative >= CFG['settle_sim_s']:
                    if manual_first_gear:
                        require_first_gear(reported)
                    if controller is None:
                        if speed > CFG['stop_speed_m_s']:
                            raise RuntimeError('가속 전 정지 상태 확인 실패')
                        controller = StopController(body['front_s_m'])
                        summary['drive_start_sim_s'] = now
                        summary['drive_initial_front_s_m'] = body['front_s_m']
                    control, event, desired = controller.update(now, body['front_s_m'], speed)
                    controller_updated = True
                    phase = controller.phase
            except Exception as exc:
                failure = str(exc)
                event = 'failure_brake'
                phase = 'FAILED'
            vehicle.apply_control(make_control(control, manual_first_gear))
            row = dict(frame=snap.frame, sim_time_s=now, trial_sim_s=relative,
                       wall_elapsed_s=time.monotonic()-trial_start, phase=phase,
                       x_m=t.location.x, y_m=t.location.y, z_m=t.location.z,
                       speed_m_s=speed, **body, distance_to_line_m=CFG['stop_line_s_m']-body['front_s_m'],
                       target_error_m=body['front_s_m']-CFG['target_front_s_m'],
                       desired_speed_m_s=desired, **control, event=event, error=failure,
                       vx_m_s=vel.x, vy_m_s=vel.y, vz_m_s=vel.z,
                       longitudinal_speed_m_s=vel.x*ref.get_forward_vector().x+vel.y*ref.get_forward_vector().y,
                       ax_m_s2=accel.x, ay_m_s2=accel.y, az_m_s2=accel.z,
                       positive_speed_derivative_m_s2=controller.positive_acceleration_m_s2 if controller_updated else None,
                       predicted_speed_m_s=controller.predicted_speed_m_s if controller_updated else None,
                       control_reason='시험 실패 제동' if failure else controller.control_reason if controller else '초기 정지 확인',
                       **reported, command_gear=1 if manual_first_gear else 0,
                       command_manual_gear_shift=manual_first_gear)
            writer.writerow(row)
            csv_file.flush()
            summary['rows'] += 1
            summary.update(last_sample=row, trial_sim_s=relative, trial_wall_s=row['wall_elapsed_s'])
            if row['wall_elapsed_s'] >= next_resource:
                sample = sampler.read(row['wall_elapsed_s'], relative)
                resources.append(sample)
                next_resource = row['wall_elapsed_s']+1.0
                if sample['error']:
                    raise RuntimeError('자원 표본 조회 실패: '+sample['error'])
            if event:
                print(f'{event}: 시간 {relative:.3f}s, 앞쪽 s={body["front_s_m"]:.3f}m, 속도 {speed:.3f}m/s', flush=True)
            if failure:
                raise RuntimeError(failure)
            if controller is not None and controller.phase == 'DONE':
                summary.update(status='성공', collision_monitor_completed=True,
                               termination_reason='정지 위치·저속 1초 유지 조건 충족',
                               low_speed_start_sim_s=controller.low_since,
                               stop_confirmed_sim_s=now,
                               hold_sim_s=now-controller.low_since)
                break
    except BaseException:
        summary['errors'].append(traceback.format_exc())
        summary['termination_reason'] = summary['errors'][-1].strip().splitlines()[-1]
        traceback.print_exc()
    finally:
        if vehicle is not None:
            try:
                vehicle.apply_control(make_control(dict(brake=1.0, hand_brake=True), manual_first_gear))
            except Exception:
                summary['errors'].append('정리 전 제동 오류: '+traceback.format_exc())
        if sensor is not None:
            time.sleep(0.5)
            try:
                sensor.stop()
                summary['sensor_stopped'] = not sensor_listening(sensor)
                if not summary['sensor_stopped']:
                    raise RuntimeError('센서 수신 종료 실패')
            except Exception:
                summary['collision_monitor_completed'] = False
                summary['errors'].append(traceback.format_exc())
        drain()
        if collisions:
            summary['errors'].append('충돌 이벤트 또는 수신 오류 기록됨')
        for name, actor in reversed(owned):
            result = {}
            try:
                destroy_and_confirm(world, actor, result, CFG['cleanup_timeout_s'])
            except Exception:
                result['cleanup_status'] = '실패'
                summary['errors'].append(traceback.format_exc())
            summary['cleanup'][name] = result
        if original_view is not None:
            try:
                spectator.set_transform(original_view)
                summary['spectator_restore_requested'] = True
            except Exception:
                summary['errors'].append(traceback.format_exc())
        if baseline_ids is not None:
            try:
                summary['actor_ids_after'] = sorted(a.id for a in world.get_actors())
                summary['world_settings_after'] = scalar_attributes(world.get_settings())
                if summary['actor_ids_after'] != baseline_ids or summary['world_settings_after'] != settings_before:
                    raise RuntimeError('기존 객체/월드 설정 변화')
            except Exception:
                summary['errors'].append(traceback.format_exc())
        if csv_file is not None:
            csv_file.close()
        summary['program_wall_s'] = time.monotonic()-program_start
        summary['collision_events'] = sum('callback_error' not in e for e in collisions)
        summary['collision_callback_errors'] = sum('callback_error' in e for e in collisions)
        summary['collision_status'] = ('이벤트/오류 수신' if collisions else
            '관측 기간 이벤트 미수신' if summary['collision_monitor_completed'] else '전체 관측 미완료')
        summary['resources'] = resources
        for filename, value in [('collisions.json', collisions), ('resources.json', resources)]:
            try:
                write_json_new(out/filename, value)
            except Exception:
                summary['errors'].append(traceback.format_exc())
        if summary['errors']:
            summary['status'] = '실패'
        summary = serializable_summary(summary)
        write_json_new(out/'summary.json', summary)
        with (out/'summary.md').open('x', encoding='utf-8') as f:
            f.write('# 정지선 시험 결과\n\n'+summary['status']+'\n\n')
            f.write('차량 상태 CSV: 위치/거리 m, 속도 m/s, 시간 s. 제어는 표본을 읽은 뒤 보낸 명령.\n\n')
            f.write('충돌: '+summary['collision_status']+' (센서 검출 완전성 증명 아님).\n\n')
            f.write('종료 이유: '+summary.get('termination_reason', '미확인')+'\n\n')
            f.write('상세 설정·정지 오차·정리·자원·오류는 summary.json. GPU/FPS 미측정. 서버 종료하지 않음.\n')
        print('시험 결과:', summary['status'], '결과 폴더:', out, flush=True)
    return 0 if summary['status'] == '성공' else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--manual-first-gear', action='store_true', help='시험 차량의 모든 제어에 전진1단 명시')
    args = parser.parse_args()
    return run(args.output, args.manual_first_gear)


if __name__ == '__main__':
    sys.exit(main())
