#!/usr/bin/env python3
"""단일 차량 경로 추종 시험. 기존 정지 시험의 제동·정리 구조를 별도 보존한 파생본.
서버 시작/맵 변경/월드 설정 변경 없음. 실제 서버 시험은 승인 범위에서만 실행.
"""
import argparse
import csv
import json
import hashlib
from truck_fixture import Fixture
from b_path_geometry import Pursuit, clearances, shape, curve_scale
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

CFG = dict(road_id=4, lane_id=1, spawn_s_m=90.0, stop_line_s_m=90.0,
           target_front_s_m=89.0, target_tolerance_m=0.5,
           cruise_m_s=1.0, fail_speed_m_s=1.5, max_throttle=0.12,
           throttle_rise_per_s=0.08, target_speed_rise_m_s2=0.5,
           prediction_horizon_s=0.15, preventive_speed_margin_m_s=0.1,
           derivative_window_s=0.1,
           final_brake_distance_m=0.3, final_brake_speed_m_s=0.2,
           preventive_brake_hold_s=0.2, launch_timeout_sim_s=3.0,
           stop_speed_m_s=0.1, hold_sim_s=1.0, minimum_motion_m=0.5,
           side_margin_m=0.3, max_heading_error_deg=8.0, max_path_error_m=0.25, lookahead_m=2.0,
           max_trial_sim_s=150.0, max_trial_wall_s=210.0,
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
        projected.append((25.0+dx*ux+dy*uy, 2.0-dx*uy+dy*ux))
    values = [v for pair in projected for v in pair]
    if not all(math.isfinite(v) for v in values):
        raise RuntimeError('차량 외곽 좌표가 유한한 숫자가 아님')
    body = clearances(projected)
    body['world_min_s_m'], body['world_max_s_m'] = body['rear_s_m'], body['front_s_m']
    body['front_s_m'], body['rear_s_m'] = 100-body['rear_s_m'], 100-body['front_s_m']
    return body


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


PROJECT = Path(__file__).resolve().parents[1]
PATH_FILE = PROJECT/'results/B-passage-20260928-035620-39nnxlra/path.json'


def inspect_route(world):
    plan = json.loads(PATH_FILE.read_text())
    m = world.get_map()
    if m.name != plan['map']:
        raise RuntimeError('준비 경로와 현재 맵 불일치')
    ref = m.get_waypoint_xodr(4, -1, 25).transform
    if any(abs(getattr(ref.location, k)-plan['reference'][k]) > .01 for k in ('x','y','z')):
        raise RuntimeError('지도 기준 좌표 불일치')
    if heading_error(ref.rotation.yaw, plan['reference']['yaw']) > .01:
        raise RuntimeError('지도 기준 방향 불일치')
    for point in plan['points']:
        n, slope = shape(point['s_m'])
        if abs(n-point['n_m']) > 1e-8:
            raise RuntimeError('조향 경로와 준비 파일 불일치')
    for point in plan['points']:
        wp = m.get_waypoint_xodr(4, 1, point['world_s_m'])
        if wp is None or wp.is_junction or abs(wp.lane_width-4)>.01:
            raise RuntimeError('B 직선 지도 조건 불일치')
        if math.hypot(wp.transform.location.x-point['x_m'], wp.transform.location.y-point['y_m'])>.05:
            raise RuntimeError('B경로와 실제 지도 좌표 차이 초과')
        if heading_error(wp.transform.rotation.yaw, point['yaw_deg'])>.1:
            raise RuntimeError('B경로와 실제 지도 방향 차이 초과')
    start = m.get_waypoint_xodr(4, 1, 90).transform
    spawn = carla.Transform(carla.Location(x=start.location.x, y=start.location.y,
                                          z=start.location.z+.3), start.rotation)
    return ref, spawn, plan['points']


def steering_geometry(physics, transform, box):
    # 공식 문서의 위치 단위와 UE 원시 위치를 혼동하지 않도록 두 단위를 검증한다.
    # 차량 근처의 두 차축으로 유일하게 해석될 때만 사용하고 실제 판정 근거를 저장한다.
    raw = [dict(x=w.position.x, y=w.position.y, z=w.position.z,
                max_steer_angle_deg=w.max_steer_angle) for w in physics.wheels]
    if len(raw) != 4:
        raise RuntimeError('네 바퀴 차량이 아님')
    candidates = []
    for scale in (1.0, .01):
        yaw = math.radians(transform.rotation.yaw)
        local = [dict(x=(w['x']*scale-transform.location.x)*math.cos(yaw)+(w['y']*scale-transform.location.y)*math.sin(yaw),
                      y=-(w['x']*scale-transform.location.x)*math.sin(yaw)+(w['y']*scale-transform.location.y)*math.cos(yaw),
                      angle=w['max_steer_angle_deg']) for w in raw]
        front = [w for w in local if w['x'] > 0]
        rear = [w for w in local if w['x'] < 0]
        if len(front)!=2 or len(rear)!=2:
            continue
        if any(abs(w['x']) > box.extent.x+.2 or abs(w['y']) > box.extent.y+.2 for w in local):
            continue
        fx, rx = sum(w['x'] for w in front)/2, sum(w['x'] for w in rear)/2
        if not 2 < fx-rx < 4 or abs(sum(w['y'] for w in local)/4) > .1:
            continue
        if any(w['angle'] <= 10 for w in front) or any(w['angle'] > .1 for w in rear):
            continue
        candidates.append(dict(wheelbase_m=fx-rx, rear_x_m=rx,
                               max_angle_deg=min(w['angle'] for w in front),
                               raw_world_position_scale_to_m=scale, local_wheels=local))
    if len(candidates)!=1:
        raise RuntimeError('바퀴 위치 단위/앞뒤 차축을 유일하게 검증하지 못함')
    return dict(**candidates[0], raw_wheels=raw,
                steering_curve=[(v.x,v.y) for v in physics.steering_curve])


def local_pose(transform, ref):
    yaw = math.radians(ref.rotation.yaw)
    dx, dy = transform.location.x-ref.location.x, transform.location.y-ref.location.y
    return (75-dx*math.cos(yaw)-dy*math.sin(yaw),
            -2+dx*math.sin(yaw)-dy*math.cos(yaw),
            math.radians((transform.rotation.yaw-ref.rotation.yaw)%360-180))


def run(out, manual_first_gear=True, start_after=None):
    out.mkdir(exist_ok=False)
    summary = dict(status='실패', schema_version=3, config=CFG, errors=[], cleanup={},
                   transmission_mode='수동 전진1단 진단' if manual_first_gear else '자동 변속',
                   scope='정차 화물차 옆 B 반대 방향 전진/A대기; 통행 협의 아님',
                   world_settings_changed=False, server_shutdown='시도하지 않음',
                   coordinate_note='출발 spawn_s_m는 도로s=90; 제어용 front_s_m/stop_line_s_m/target_front_s_m는 q=100-도로s. 원래 도로좌표는 world_* 열에 기록.',
                   unresolved_issue='기존 Vulkan 종료 SIGSEGV 미해결',
                   collision_monitor_completed=False, rows=0)
    world = vehicle = sensor = spectator = original_view = controller = pursuit = None
    baseline_ids = settings_before = csv_file = None
    owned, collisions, resources = [], [], []
    fixture = None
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
        bp.set_attribute('role_name', 'single_path_B')
        vehicle = world.try_spawn_actor(bp, spawn)
        if vehicle is None:
            raise RuntimeError('차량 생성 실패: 재시도 없음')
        owned.append(('vehicle', vehicle))
        vehicle.apply_control(make_control(dict(brake=1.0, hand_brake=True), manual_first_gear))
        settled = world.wait_for_tick(5.0)
        if settled is None or settled.find(vehicle.id) is None:
            raise RuntimeError('차량 생성 후 상태 미수신')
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
        plan = json.loads(PATH_FILE.read_text())
        for section in ('extent', 'location', 'rotation'):
            for key, value in plan['bounding_box'][section].items():
                if abs(summary['bounding_box'][section][key]-value) > .001:
                    raise RuntimeError('경로 준비 차량 외곽과 실제 차량 불일치')
        steering = steering_geometry(physics, vehicle.get_transform(), box)
        pursuit = Pursuit(steering['wheelbase_m'], steering['rear_x_m'],
                          steering['max_angle_deg'], CFG['lookahead_m'])
        summary.update(steering_geometry=steering, path_file=str(PATH_FILE),
                       path_sha256=hashlib.sha256(PATH_FILE.read_bytes()).hexdigest(),
                       path_points=points, control_method='Pure Pursuit + 기존 거리·속도 기반 제동',
                       autopilot_used=False, official_agent_used=False)
        fixture = Fixture(world, ref, owned, events, waiting_spec=('A','vehicle.tesla.model3',10,2,0))
        summary['fixture'] = fixture.metadata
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
            carla.Location(x=spawn.location.x-7, y=spawn.location.y-12, z=spawn.location.z+18),
            carla.Rotation(pitch=-55, yaw=90)))
        if start_after is None:
            print('화물차·승용차B·대기A 생성. go 입력 후 B만 통과합니다(180초 대기 제한).', flush=True)
            ready, _, _ = select.select([sys.stdin], [], [], CFG['confirmation_wall_s'])
            if not ready or sys.stdin.readline().strip() != 'go':
                raise RuntimeError('화면 확인 대기 만료/취소')
            summary['visual_confirmation'] = '사용자 시작 확인; 주행 관찰 별도 확인 필요'
        else:
            print(f'차량 3대 생성. 사용자 사전 준비 확인에 따라 {start_after}초 뒤 B 주행 시작.', flush=True)
            time.sleep(start_after)
            summary['visual_confirmation'] = '사전 준비 답변에 따른 자동 시작; 이번 주행 화면 확인은 별도'
        summary['start_after_wall_s'] = start_after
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
                  'reported_manual_gear_shift', 'command_gear', 'command_manual_gear_shift', 'road_clearance_m', 'core_clearance_m',
                  'center_s_m', 'center_n_m', 'path_error_m', 'heading_error_deg',
                  'rear_path_error_m', 'path_progress_m', 'lookahead_s_m', 'lookahead_n_m']
        fields += [name+'_'+field for name in ('truck','A') for field in ('x_m','y_m','z_m','yaw_deg','speed_m_s','drift_m','yaw_drift_deg','gap_m','sensor_active')]
        fields += ['world_min_s_m','world_max_s_m','world_center_s_m','world_center_n_m','yaw_deg']
        writer = csv.DictWriter(csv_file, fieldnames=fields)
        writer.writeheader()
        trial_start, first_sim, last_frame, next_resource = time.monotonic(), None, -1, 0.0
        sampler = ResourceSampler(pid)
        next_camera = next_notice = 0.0
        while True:
            wall_elapsed = time.monotonic()-trial_start
            if wall_elapsed >= CFG['max_trial_wall_s']:
                raise TimeoutError('실제 시간 210초 제한')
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
            center_s, center_n, local_yaw = local_pose(t, ref)
            expected_n, expected_slope = shape(center_s)
            path_error = center_n-expected_n
            yaw_error = heading_error(math.degrees(local_yaw), math.degrees(math.atan(expected_slope)))
            steer_log = dict(rear_path_error_m=None, path_progress_m=None,
                             lookahead_s_m=None, lookahead_n_m=None)
            control = dict(throttle=0.0, brake=1.0, steer=0.0, hand_brake=True)
            event, desired, failure = '', 0.0, ''
            fixture_row = {}
            controller_updated = False
            phase = 'SETTLE'
            try:
                if relative > CFG['max_trial_sim_s']:
                    raise TimeoutError('시뮬레이션 시간 150초 제한')
                fixture_row = fixture.observe(snap, box, t)
                fixture.validate(fixture_row)
                drain()
                if collisions:
                    raise RuntimeError('충돌 이벤트/수신 오류')
                if not sensor_listening(sensor) or snap.find(sensor.id) is None:
                    raise RuntimeError('충돌 센서 상태 누락')
                if body['road_clearance_m'] < CFG['side_margin_m']:
                    raise RuntimeError('차체 도로 여유 0.3m 미달')
                if body['core_clearance_m'] is not None and body['core_clearance_m'] < CFG['side_margin_m']:
                    raise RuntimeError('차체 핵심 통행 구간 여유 0.3m 미달')
                if abs(path_error) > CFG['max_path_error_m'] or yaw_error > CFG['max_heading_error_deg']:
                    raise RuntimeError('경로 위치/방향 오차 제한 초과')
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
                    if phase == 'APPROACH':
                        steer, steer_log = pursuit.update(center_s, center_n, local_yaw, now,
                            curve_scale(steering['steering_curve'], speed))
                        control['steer'] = steer
            except Exception as exc:
                control = dict(throttle=0.0, brake=1.0, steer=0.0, hand_brake=True)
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
                       longitudinal_speed_m_s=-vel.x*ref.get_forward_vector().x-vel.y*ref.get_forward_vector().y,
                       ax_m_s2=accel.x, ay_m_s2=accel.y, az_m_s2=accel.z,
                       positive_speed_derivative_m_s2=controller.positive_acceleration_m_s2 if controller_updated else None,
                       predicted_speed_m_s=controller.predicted_speed_m_s if controller_updated else None,
                       control_reason='시험 실패 제동' if failure else controller.control_reason if controller else '초기 정지 확인',
                       **reported, command_gear=1 if manual_first_gear else 0,
                       command_manual_gear_shift=manual_first_gear,
                       center_s_m=center_s, center_n_m=center_n, path_error_m=path_error,
                       heading_error_deg=yaw_error, world_center_s_m=100-center_s, world_center_n_m=-center_n, yaw_deg=t.rotation.yaw, **steer_log, **fixture_row)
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
            if row['wall_elapsed_s'] >= next_camera:
                spectator.set_transform(carla.Transform(
                    carla.Location(x=t.location.x-6, y=t.location.y-10, z=t.location.z+14),
                    carla.Rotation(pitch=-55, yaw=60)))
                next_camera = row['wall_elapsed_s']+2.0
            if row['wall_elapsed_s'] >= next_notice:
                print(f"진행 {relative:.1f}s, s={center_s:.2f}m, 경로오차={path_error:.3f}m, 속도={speed:.3f}m/s", flush=True)
                next_notice = row['wall_elapsed_s']+10.0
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
        if fixture is not None:
            try:
                fixture.stop_sensors()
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
            f.write('# 정차 화물차 옆 통과 시험 결과\n\n'+summary['status']+'\n\n')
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
    parser.add_argument('--start-after', type=int, choices=range(5,31), help='사전 준비 확인을 받은 경우에만 지정할 대기 초')
    args = parser.parse_args()
    return run(args.output, True, args.start_after)


if __name__ == '__main__':
    sys.exit(main())
