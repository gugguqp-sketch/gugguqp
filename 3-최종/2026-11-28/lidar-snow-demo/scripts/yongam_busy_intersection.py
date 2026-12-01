"""용암 교차로에서 배경 차량과 보행자 사이의 LiDAR 좌회전 부분 시연."""
import argparse
from collections import deque
from itertools import combinations
import json
import math
from pathlib import Path
from queue import SimpleQueue
import random
import select
import sys
import time

import carla

from carla_trial_cleanup import cleanup_owned
from collect_busy_overtake_runs import collect
from minimal_drive_stop import pose
from route_obstacle_guard import RouteObstacleGuard
from serve_yongam_monitor import SNOW_COMMAND
from t_junction_fixture import polygon_distance
from t_junction_passage_test import steering_geometry
from turn_route_follower import RouteFollower
from yongam_follow_camera import fixed_follow
from yongam_lidar_follow import WestLidar, world_points
from yongam_north_occlusion_trial import MAP, body, spawn
from yongam_route_preview import RoutePreview
from yongam_routes import build_route, paved_contains_for_overtaker
from yongam_snow_lidar_trial import ATTENUATION, DEMO_FRACTION, process_demo_packet
from yongam_snow_scene import FallingSnow, SnowScanSupport
from yongam_telemetry import Telemetry

DT = 1 / 30
ROI = (-43., 40., -43., 44.)
PASS_GAP_RANGE_M = (.90, 1.60)
CROSSWALK_FAR_SIDE_X = -5.2
OVERTAKE_START_Y = 24.
OVERTAKE_SHIFT_LENGTH_M = 8.


def north_pose(road_map, y):
    z = 0.
    if y < -10.6:
        z = road_map.get_waypoint_xodr(3, 1, -y - 10.6).transform.location.z
    return carla.Transform(carla.Location(-1.65, y, max(0., z) + .30), carla.Rotation(yaw=90))


def east_pose(x, y=-4.95, yaw=180.):
    return carla.Transform(carla.Location(x, y, .12), carla.Rotation(yaw=yaw))


def overtake_pose(now):
    return overtake_position(31. - (48./3.6)*max(0., now-12.))


def overtake_position(y, pass_x=-1.65):
    y = max(-28., y)
    entering = y >= 10.
    progress = min(1., max(0., ((OVERTAKE_START_Y if entering else 6.5)-y)/OVERTAKE_SHIFT_LENGTH_M))
    blend = progress**2*(3.-2.*progress)
    start_x, end_x = (1.65, pass_x) if entering else (pass_x, 1.65)
    x = start_x + (end_x - start_x)*blend
    dx_per_m = (end_x - start_x)*6.*progress*(1.-progress)/OVERTAKE_SHIFT_LENGTH_M
    return carla.Transform(carla.Location(x, y, .22),
                           carla.Rotation(yaw=math.degrees(math.atan2(-1., dx_per_m))))


def overtake_block_reason(ego, bike, first_crosswalk_completed):
    if not first_crosswalk_completed:
        return '첫 보행자가 아직 횡단 중입니다'
    state = pose(ego.get_transform())
    ego_rear_y = max(y for _, y in body(ego, state))
    shift_end_y = OVERTAKE_START_Y - OVERTAKE_SHIFT_LENGTH_M
    bike_front_reach = bike.bounding_box.extent.x + abs(bike.bounding_box.location.x)
    if shift_end_y - bike_front_reach - ego_rear_y < .5:
        return '오토바이가 옆으로 빠질 공간이 아직 부족합니다'
    if abs((state['yaw'] + 90. + 180.) % 360. - 180.) > 15. or state['x'] < .75:
        return '자율차가 이미 좌회전에 들어갔습니다'
    return None


def clear_overtake_frame(request_frame, bike, path_after_release, traffic):
    """교통 시나리오의 예정 위치로 배경차와 오토바이의 겹침을 검사한다."""
    bike_path = []
    for offset in range(1, round(4. / DT) + 1):
        transform = path_after_release(offset * DT)
        location = transform.location
        bike_path.append((location.x, location.y, body(bike, pose(transform))))
        if location.y <= -28.:
            break

    positions = {}

    def clear_at(frame, sample):
        x, y, polygon = sample
        if frame not in positions:
            actors = []
            for actor, path in traffic:
                transform = path(frame * DT)
                location = transform.location
                actors.append((location.x, location.y, body(actor, pose(transform))))
            positions[frame] = actors
        return all(abs(x - tx) > 6. or abs(y - ty) > 6. or polygon_distance(polygon, other) >= .65
                   for tx, ty, other in positions[frame])

    # 즉시 출발부터 확인하고, 겹치면 0.1초 간격으로 최대 5초까지 확인한다.
    for delay_frames in range(0, round(5. / DT) + 1, 3):
        launch_frame = request_frame + delay_frames
        if all(clear_at(launch_frame + offset, sample) for offset, sample in enumerate(bike_path, 1)):
            return launch_frame
    return None


def rolling_target(state, decision, route, index, tracks):
    distance = decision.get('first_conflict_m')
    if distance is None:
        return 0.
    if any(t['id'] in decision['ids'] and not t['observed'] for t in tracks):
        return 0.
    # 추종 인덱스는 뒤 차축 기준이다. 검사 거리의 시작점 왕복을 보수적으로 차감한다.
    offset = math.hypot(state['x']-route[index]['x'], state['y']-route[index]['y'])
    room = max(0., distance - 2.*offset - 1.2)
    decel, response_time = 2.2, .25
    cap = math.sqrt((decel*response_time)**2 + 2.*decel*room) - decel*response_time
    return min(1.7, cap) if cap >= .45 else 0.


def run(out, *, add_west_traffic=False, motorcycle=False, rolling=False, enter_overtake=False,
        overtake_seed=None, snow_mode=None, snow_seed=72):
    release_s = None
    pending_launch_frame = None
    if enter_overtake:
        from yongam_manual_moto import dist_profile

        motorcycle = True
        initial_speed, target_speed = 52. / 3.6, 62. / 3.6
        if overtake_seed is None:
            overtake_seed = random.SystemRandom().getrandbits(32)
        target_gap = random.Random(overtake_seed).uniform(*PASS_GAP_RANGE_M)
        pass_x = -1.65

        def path_after_release(elapsed):
            return overtake_position(OVERTAKE_START_Y - dist_profile(elapsed, initial_speed, target_speed, 7.), pass_x)

        def bike_path(now):
            return path_after_release(0. if release_s is None else now - release_s)
    else:
        bike_path = overtake_pose
    client = carla.Client('localhost', 2000)
    client.set_timeout(15)
    world = client.get_world()
    original = world.get_settings()
    road_map = world.get_map()
    if road_map.to_opendrive() != MAP.read_text():
        raise RuntimeError('용암 맵을 먼저 준비하세요')
    if original.synchronous_mode or any(a.type_id.startswith(('vehicle.', 'walker.', 'sensor.')) for a in world.get_actors()):
        raise RuntimeError('다른 시연이 진행 중입니다')
    out.mkdir(parents=True)
    owned, other, movers, walkers = [], [], [], []
    scans, hits = SimpleQueue(), SimpleQueue()
    monitor = None
    extra = 3 if add_west_traffic else 0
    result = dict(outcome='error', collisions=[], events=[], min_body_gap_m=None,
                  minimum_background_gap_m=None, cars=8+extra, moving_cars=5+extra,
                  pedestrians=4, west_traffic=extra, west_vehicle_risk={},
                  first_crosswalk_completed_s=None,
                  motorcycle=int(motorcycle), rolling_approach=rolling, enter_overtake=enter_overtake,
                  motorcycle_risk=None, motorcycle_observed=None, motorcycle_peak_kmh=None,
                  motorcycle_outside_road_frames=0, motorcycle_launch_s=None, north_clear_s=None)
    if enter_overtake:
        result.update(enter_s=None, launch_requests=[], planned_launch_s=None,
                      input_source='terminal' if sys.stdin.isatty() else 'redirected',
                      motorcycle_pass_seed=overtake_seed, motorcycle_target_gap_m=target_gap,
                      motorcycle_initial_kmh=initial_speed * 3.6, motorcycle_target_kmh=target_speed * 3.6,
                      motorcycle_target_gap_range_m=PASS_GAP_RANGE_M, motorcycle_observed_after_enter_s=None,
                      motorcycle_risk_after_enter_s=None, motorcycle_brake_s=None,
                      motorcycle_min_gap_after_enter_m=None, motorcycle_gap_at_pass_m=None)
    snow = None
    if snow_mode:
        snow = dict(mode=snow_mode, initial_mode=snow_mode, seed=snow_seed, fraction=DEMO_FRACTION,
                    filter_request_id=None, filter_switches=[],
                    packets=0, snow_points=0, removed_snow_points=0, removed_scene_points=0,
                    processing_total_ms=0., point_support=True, sweep_support=snow_mode == 'hybrid', visible_snow_samples=0,
                    discarded_without_sweep_support=0,
                    crossing_observed_s=None, crossing_risk_s=None,
                    crossing_risk_during_brake_s=None, resumed_after_crosswalk_s=None)
        result['snow'] = snow
    west_ids, north_ids, bike = {}, set(), None
    spectator = world.get_spectator()
    previous_view = spectator.get_transform()
    try:
        settings = world.get_settings()
        settings.synchronous_mode, settings.no_rendering_mode = True, False
        settings.fixed_delta_seconds = DT
        world.apply_settings(settings)
        route = build_route(road_map, 'A', 9.)
        start = road_map.get_waypoint_xodr(1, 1, 9.).transform
        start.location.z += .3
        bp = world.get_blueprint_library().find('vehicle.tesla.model3')
        bp.set_attribute('color', '20,120,255')
        ego = world.spawn_actor(bp, start)
        owned.append(('A', ego))
        ego.apply_control(carla.VehicleControl(brake=1.))

        for i, (y, model) in enumerate(zip((-21., -29., -37.),
                                            ('vehicle.audi.tt', 'vehicle.lincoln.mkz_2020', 'vehicle.mercedes.coupe'))):
            path = lambda t, y=y: north_pose(road_map, y + 4.8*t)
            v = spawn(world, owned, model, path(0), f'N{i+1}')
            v.set_simulate_physics(False)
            movers.append((v, path))
            other.append(v)
            north_ids.add(v.id)
        for i, (x, model) in enumerate(zip((24., 33.), ('vehicle.mini.cooper_s', 'vehicle.audi.a2'))):
            path = lambda t, x=x: east_pose(max(-19. - (33.-x), x - 4.*max(0., t - (10.7 if motorcycle else 9.))))
            v = spawn(world, owned, model, path(0), f'E{i+1}')
            v.set_simulate_physics(False)
            movers.append((v, path))
            other.append(v)
        if add_west_traffic:
            for i,x in enumerate((-23., -31.5, -40.), 1):
                path = lambda t, x=x: east_pose(min(x+71., x + 5.2*max(0., t-(11.6 if motorcycle else 9.4))), 1.65, 0.)
                name = f'WE{i}'
                v = spawn(world, owned, 'vehicle.ford.mustang', path(0), name)
                v.set_simulate_physics(False)
                movers.append((v, path))
                other.append(v)
                west_ids[v.id] = name
        if motorcycle:
            bike = spawn(world, owned, 'vehicle.kawasaki.ninja', bike_path(0.), 'M')
            bike.set_simulate_physics(False)
            if enter_overtake:
                # 두 차량이 북쪽을 향할 때 자율차 왼쪽 면과 오토바이 오른쪽 면 사이의 목표 거리.
                ego_box, bike_box = ego.bounding_box, bike.bounding_box
                ego_left_x = start.location.x + ego_box.location.y - ego_box.extent.y
                pass_x = ego_left_x - target_gap - bike_box.location.y - bike_box.extent.y
                result['motorcycle_pass_center_x'] = pass_x
            movers.append((bike, bike_path))
            other.append(bike)
        crossing_traffic = tuple((actor, path) for actor, path in movers if actor is not bike)
        for i, tr in enumerate((east_pose(17., 4.95, 0), east_pose(26., 4.95, 0), east_pose(-39., -4.95))):
            v = spawn(world, owned, 'vehicle.citroen.c3', tr, f'P{i+1}')
            v.set_simulate_physics(False)
            other.append(v)
            crossing_traffic += ((v, lambda _, tr=tr: tr),)

        for i, (x, y, yaw) in enumerate(((7.2, 12.55, 180.), (8.3, 15.0, 90.),
                                         (-8.6, -14., -90.), (8.5, -13., 90.))):
            w = spawn(world, owned, 'walker.pedestrian.0001',
                      carla.Transform(carla.Location(x, y, .8), carla.Rotation(yaw=yaw)), f'W{i+1}')
            w.apply_control(carla.WalkerControl(speed=0.))
            walkers.append(w)
        other.extend(walkers)

        for name, actor in tuple(owned):
            sensor = world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),
                                       carla.Transform(), attach_to=actor)
            sensor.listen(lambda event, name=name: hits.put(dict(actor=name, frame=event.frame,
                          other=event.other_actor.type_id)))
            owned.append((name+'_collision', sensor))

        lidar_bp = world.get_blueprint_library().find('sensor.lidar.ray_cast')
        points_per_second = 96000 if snow is not None else 128000
        for key, value in dict(channels=32, range=45, points_per_second=points_per_second, rotation_frequency=10,
                               upper_fov=5, lower_fov=-35, dropoff_general_rate=0.,
                               atmosphere_attenuation_rate=ATTENUATION).items():
            lidar_bp.set_attribute(key, str(value))
        lidar = world.spawn_actor(lidar_bp, carla.Transform(carla.Location(z=2.2)), attach_to=ego)
        owned.append(('LiDAR', lidar))
        lidar.listen(lambda d: scans.put((d.frame, d.timestamp, d.transform, bytes(d.raw_data))))

        monitor = Telemetry(out)
        title = f'혼잡 교차로 · 차량 {result["cars"]}대와 보행자 4명'
        if motorcycle:
            title += ' · 오토바이 추월'
        monitor.configure(route=route, sensor=dict(channels=32, range=45, rotation_frequency=10, points_per_second=points_per_second),
                          scenario=dict(demo='traffic', title=title, enter_overtake=enter_overtake,
                                        snow_mode=snow_mode, snow_fraction=DEMO_FRACTION if snow_mode else None,
                                        snow_point_support=snow is not None, snow_switch=snow is not None,
                                        bounds=[-31, 27, -26, 31]))
        monitor.write(dict(run_id=out.name, mode='waiting', phase='교차로 시연 준비', metadata=monitor.metadata))
        fixed_follow(spectator, start)
        for _ in range(45):
            world.tick()
            time.sleep(.03)
        geometry = steering_geometry(ego.get_physics_control(), ego.get_transform(), ego.bounding_box)
        follower = RouteFollower(route, geometry['wheelbase_m'], geometry['rear_x_m'],
                                 geometry['max_angle_deg'], lookahead=2.7, steer_rate=1.2)
        point_support = snow is not None
        tracking = WestLidar(roi=ROI, merge_gap=None if point_support else .65,
                             max_velocity=23. if motorcycle else 18., max_group_y_m=7.,
                             bootstrap_association=True, require_edge_motion=True, point_support=point_support, display_tracking=True)
        guard, preview = RouteObstacleGuard(point_support=point_support), RoutePreview(world)
        cloud = deque(maxlen=3)
        snow_preview = deque(maxlen=3)
        sweep_support = SnowScanSupport() if snow_mode == 'hybrid' else None
        filter_command = out / SNOW_COMMAND
        falling_snow = FallingSnow(snow_seed) if snow is not None else None
        minimum, background_minimum = math.inf, math.inf
        was_stopped = False
        actual_stop = False
        rolling_seconds = stopped_seconds = 0.
        last_bike_location = None
        clear_to_move_since = None
        free_speed = 2.6 if snow is not None else 3.5
        last_target = free_speed
        result['outcome'] = 'timeout'
        input_enabled = enter_overtake
        if input_enabled:
            print(f'주행 중입니다. 원하는 순간 Enter로 오토바이 출발 · 목표 옆 간격 {target_gap:.2f} m · q 뒤 Enter로 종료',
                  flush=True)
        pawns = [ego, *other]
        last_frame = 1350 if snow is not None else 1050 if add_west_traffic else 750
        for i in range(1, last_frame + 1):
            now = i * DT
            tick = time.monotonic()
            if snow is not None and i % 3 == 1:
                try:
                    command = json.loads(filter_command.read_bytes())
                except (OSError, ValueError):
                    command = {}
                if not isinstance(command, dict):
                    command = {}
                request_id = command.get('request_id')
                enabled = command.get('enabled')
                if request_id and request_id != snow['filter_request_id'] and type(enabled) is bool:
                    next_mode = 'hybrid' if enabled else 'raw'
                    if next_mode != snow_mode:
                        snow_mode = next_mode
                        snow.update(mode=next_mode, sweep_support=enabled)
                        snow['filter_switches'].append(dict(sim_s=now, mode=next_mode))
                        sweep_support = SnowScanSupport() if enabled else None
                        # 어느 처리 방식으로 나온 점인지 섞이지 않게 관측 창만 다시 시작한다.
                        cloud.clear()
                        snow_preview.clear()
                        tracking.window.clear()
                        tracking.last_update = -math.inf
                    snow['filter_request_id'] = request_id
            if input_enabled and select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline()
                if not line:
                    input_enabled = False
                elif line.strip().lower() == 'q':
                    result['outcome'] = 'cancelled'
                    break
                elif release_s is None and pending_launch_frame is None and line in ('\n', '\r\n'):
                    request_frame = i - 1
                    requested_s = request_frame * DT
                    reason = overtake_block_reason(ego, bike, result['first_crosswalk_completed_s'] is not None)
                    launch_frame = None
                    if reason is None:
                        launch_frame = clear_overtake_frame(request_frame, bike, path_after_release, crossing_traffic)
                        if launch_frame is None:
                            reason = '배경 교통과 추월 경로가 겹칩니다'
                    request = dict(enter_s=requested_s, accepted=launch_frame is not None)
                    result['launch_requests'].append(request)
                    if launch_frame is None:
                        request['block_reason'] = reason
                        print(f'출발 보류 · {reason}. 상황을 보고 다시 Enter를 눌러 주세요.', flush=True)
                    else:
                        pending_launch_frame = launch_frame
                        request['planned_launch_s'] = launch_frame * DT
                        ego_location = ego.get_location()
                        result.update(enter_s=requested_s, planned_launch_s=launch_frame * DT, enter_ego_y=ego_location.y,
                                      enter_bike_distance_m=ego_location.distance(bike.get_location()))
                        delay = (launch_frame - request_frame) * DT
                        message = '즉시 출발' if delay == 0 else f'교차 차량 때문에 {delay:.1f}초 뒤 출발 예정'
                        print(f'Enter 입력 {requested_s:.2f}초 · {message}', flush=True)
            if pending_launch_frame is not None and i > pending_launch_frame:
                reason = overtake_block_reason(ego, bike, result['first_crosswalk_completed_s'] is not None)
                if reason is None:
                    release_s = pending_launch_frame * DT
                else:
                    result['launch_requests'][-1]['cancel_reason'] = reason
                    print(f'출발 예약 취소 · {reason}. 상황을 보고 다시 Enter를 눌러 주세요.', flush=True)
                pending_launch_frame = None
            bike_in_motion = release_s is not None and now > release_s
            commands = [carla.command.ApplyTransform(v.id, path(now)) for v, path in movers]
            for response in client.apply_batch_sync(commands, False):
                if response.has_error():
                    raise RuntimeError(response.error)
            # 교통 참가자의 입력은 시연 진행용이다. 자율차 제어는 자신의 상태와 LiDAR를 쓴다.
            crossing = walkers[0].get_location().x > CROSSWALK_FAR_SIDE_X
            walkers[0].apply_control(carla.WalkerControl(direction=carla.Vector3D(-1., 0., 0.),
                                                        speed=2.15 if now > .35 and crossing else 0.))
            for walker, sign in zip(walkers[1:], (1., -1., -1.)):
                walker.apply_control(carla.WalkerControl(direction=carla.Vector3D(0, sign, 0),
                                                        speed=1.15 if now < 4. else 0.))
            frame = world.tick()
            snapshot = world.get_snapshot()
            while True:
                scan_frame, timestamp, sensor_pose, raw = scans.get(timeout=2.)
                if snow is not None:
                    # 초기 대기 중 받은 패킷에는 잡음을 넣지 않는다. 비교 시드의 시작을 맞춘다.
                    if scan_frame < frame and i == 1:
                        continue
                    filter_start = time.perf_counter()
                    raw, counts, discarded_raw = process_demo_packet(raw, snow_mode, snow_seed + snow['packets'])
                    snow['packets'] += 1
                    for key, value in counts.items():
                        snow[key] += value
                points = world_points(sensor_pose, raw, ROI, height_band=(-2.5, 3.3),
                                      with_strength=sweep_support is not None)
                if sweep_support is not None:
                    rejected_late = []
                    retained = sweep_support.retain(scan_frame, points, rejected_late)
                    snow['discarded_without_sweep_support'] += len(rejected_late)
                    points = retained
                    rejected = world_points(sensor_pose, discarded_raw, ROI, height_band=(.3, 3.3))
                    rejected.extend(point for point in rejected_late if point[2] > .3)
                    stride = max(1, math.ceil(len(rejected)/48))
                    snow_preview.append((sum(p[2] > .3 for p in retained), len(rejected),
                                         rejected[::stride]))
                if snow is not None:
                    if sweep_support is None:
                        snow_preview.append((sum(p[2] > .3 for p in points), 0, []))
                    snow['processing_total_ms'] += (time.perf_counter() - filter_start) * 1000
                cloud.append(points)
                tracking.ingest_points(timestamp, [
                    p for p in points if (.55 if point_support else .3) < p[2] < 2.3
                ])
                if scan_frame == frame:
                    break
                if scan_frame > frame:
                    raise RuntimeError('LiDAR 프레임이 일치하지 않습니다')
            own = snapshot.find(ego.id)
            transform = own.get_transform()
            state = dict(**pose(transform), speed=own.get_velocity().length())
            camera = fixed_follow(spectator, transform)
            steer, _ = follower.update(state['x'], state['y'], math.radians(state['yaw']), now)
            decision = guard.update(now, state, tracking.tracks, route, follower.index, free_speed,
                                    visibility_points=[p for scan in cloud for p in scan])
            rolling_speed = rolling_target(state, decision, route, follower.index, tracking.tracks) if rolling else 0.
            if point_support:
                rolling_speed = 0.
            if rolling and decision.get('inspection_m_s'):
                rolling_speed = decision['inspection_m_s']
            desired = rolling_speed if decision['stop'] else free_speed
            if rolling:
                if desired == 0.:
                    clear_to_move_since = None
                elif last_target == 0.:
                    if clear_to_move_since is None:
                        clear_to_move_since = now
                    if now-clear_to_move_since < .30:
                        desired = 0.
                desired = min(desired, last_target + 1.5*DT)
                last_target = desired
            stopping = desired == 0.
            low_speed = decision['stop'] and not stopping
            rolling_seconds += DT if low_speed and state['speed'] >= .1 else 0.
            stopped_seconds += DT if stopping and state['speed'] < .1 else 0.
            speed_error = desired - state['speed']
            throttle = min(.42, .42*speed_error) if speed_error > 0 else 0.
            brake = 1. if stopping else min(.7 if rolling else .55, max(0., -.3*speed_error))
            ego.apply_control(carla.VehicleControl(steer=steer, throttle=throttle, brake=brake))
            if falling_snow is not None and i % 2 == 0:
                snow['visible_snow_samples'] += falling_snow.draw(world.debug, camera, now, (i//2)%2)
            preview.draw(now, route, follower.index, state, 'stop' if stopping else 'slow' if low_speed else 'drive',
                         tracks=tracking.tracks, focus_ids=decision['ids'], show_context=motorcycle and (snow is None or point_support),
                         context_min_hits=3 if point_support else 1 if enter_overtake else 2,
                         compact_context=point_support,
                         projection_time=snapshot.timestamp.elapsed_seconds)
            if stopping != was_stopped:
                result['events'].append(dict(sim_s=now, stop=stopping, ids=decision['ids']))
                was_stopped = stopping
            actual_stop |= stopping and state['speed'] < .1

            states = [pose(snapshot.find(actor.id).get_transform()) for actor in pawns]
            polygons = [body(actor, p) for actor, p in zip(pawns, states)]
            first_walker_x = snapshot.find(walkers[0].id).get_transform().location.x
            if first_walker_x <= CROSSWALK_FAR_SIDE_X and result['first_crosswalk_completed_s'] is None:
                result['first_crosswalk_completed_s'] = now
            if (snow is not None and result['first_crosswalk_completed_s'] is not None
                    and snow['crossing_risk_during_brake_s'] is not None and snow['resumed_after_crosswalk_s'] is None
                    and state['speed'] > .15 and brake <= .1):
                snow['resumed_after_crosswalk_s'] = now
            if snow is not None and result['first_crosswalk_completed_s'] is None:
                walker_poly = polygons[-len(walkers)]
                for track in tracking.tracks:
                    if not track['observed']:
                        continue
                    lo, hi = track['lo'], track['hi']
                    box = [lo[:2], (hi[0], lo[1]), hi[:2], (lo[0], hi[1])]
                    if polygon_distance(box, walker_poly) >= .35:
                        continue
                    if snow['crossing_observed_s'] is None:
                        snow['crossing_observed_s'] = now
                    if track['id'] in decision['ids']:
                        if snow['crossing_risk_s'] is None:
                            snow['crossing_risk_s'] = now
                        if brake > .1 and snow['crossing_risk_during_brake_s'] is None:
                            snow['crossing_risk_during_brake_s'] = now
            # 위험 후보와 추가 차량의 일치는 평가에만 쓴다.
            if (add_west_traffic or motorcycle) and decision['ids']:
                for track in tracking.tracks:
                    if track['id'] not in decision['ids'] or not track['observed']:
                        continue
                    lo, hi = track['lo'], track['hi']
                    box = [lo[:2], (hi[0],lo[1]), hi[:2], (lo[0],hi[1])]
                    for actor, poly in zip(pawns, polygons):
                        if actor.id in west_ids and polygon_distance(box,poly)<.55:
                            result['west_vehicle_risk'].setdefault(west_ids[actor.id],
                                                                  dict(sim_s=now, track_id=track['id']))
                        if bike is None or actor.id != bike.id or polygon_distance(box, poly) >= .55:
                            continue
                        if result['motorcycle_risk'] is None:
                            result['motorcycle_risk'] = dict(sim_s=now, track_id=track['id'])
                        if bike_in_motion:
                            if result['motorcycle_risk_after_enter_s'] is None:
                                result['motorcycle_risk_after_enter_s'] = now
                            if brake > .10 and result['motorcycle_brake_s'] is None:
                                result['motorcycle_brake_s'] = now
            if bike is not None:
                bike_location = snapshot.find(bike.id).get_transform().location
                bike_poly = polygons[pawns.index(bike)]
                if abs(bike_location.y) > 10.6 and not all(paved_contains_for_overtaker(road_map,x,y) for x,y in bike_poly):
                    result['motorcycle_outside_road_frames'] += 1
                if result['north_clear_s'] is None and all(min(y for _,y in pp) > 10.6
                                                           for actor,pp in zip(pawns,polygons) if actor.id in north_ids):
                    result['north_clear_s'] = now
                first_after_enter = bike_in_motion and result['motorcycle_observed_after_enter_s'] is None
                if bike_in_motion:
                    gap = polygon_distance(polygons[0], bike_poly)
                    prior_gap = result['motorcycle_min_gap_after_enter_m']
                    result['motorcycle_min_gap_after_enter_m'] = gap if prior_gap is None else min(prior_gap, gap)
                    if ('bike_pass_ego_s' not in result and last_bike_location is not None
                            and last_bike_location.y > state['y'] >= bike_location.y
                            and abs(bike_location.x - state['x']) < 5.):
                        result['bike_pass_ego_s'] = now
                        result['motorcycle_gap_at_pass_m'] = gap
                if result['motorcycle_observed'] is None or first_after_enter:
                    for track in tracking.tracks:
                        if not track['observed']:
                            continue
                        lo,hi=track['lo'],track['hi']
                        box=[lo[:2],(hi[0],lo[1]),hi[:2],(lo[0],hi[1])]
                        if polygon_distance(box,bike_poly)<.35:
                            if result['motorcycle_observed'] is None:
                                result['motorcycle_observed'] = dict(sim_s=now, track_id=track['id'])
                            if first_after_enter:
                                result['motorcycle_observed_after_enter_s'] = now
                            break
                if last_bike_location is not None:
                    speed_kmh = bike_location.distance(last_bike_location)*3.6/DT
                    if speed_kmh > 5. and result['motorcycle_launch_s'] is None:
                        result['motorcycle_launch_s'] = now
                        if enter_overtake:
                            print(f'오토바이 실제 출발 {now:.2f}초', flush=True)
                    result['motorcycle_peak_kmh'] = max(result['motorcycle_peak_kmh'] or 0., speed_kmh)
                last_bike_location = bike_location
            ego_gap = min(polygon_distance(polygons[0], poly) for poly in polygons[1:])
            minimum = min(minimum, ego_gap)
            for a, b in combinations(range(1, len(pawns)), 2):
                if abs(states[a]['x']-states[b]['x']) < 8 and abs(states[a]['y']-states[b]['y']) < 8:
                    background_minimum = min(background_minimum, polygon_distance(polygons[a], polygons[b]))
            while not hits.empty():
                hit = hits.get()
                if hit['actor'].startswith('W') and hit['other'].startswith('static.'):
                    continue
                result['collisions'].append(hit)
            measurement = dict(current_gap_m=ego_gap, min_body_gap_m=minimum, gap_threshold_m=.5)
            if snow is not None:
                measurement['snow'] = dict(snow)
                measurement['first_crosswalk_completed_s'] = result['first_crosswalk_completed_s']
            if snow_preview:
                retained_count = sum(batch[0] for batch in snow_preview)
                removed_count = sum(batch[1] for batch in snow_preview)
                measurement['snow_preview'] = dict(retained=retained_count, removed=removed_count,
                                                   points=[point for batch in snow_preview for point in batch[2]])
            if enter_overtake:
                for key in ('enter_s', 'motorcycle_launch_s', 'motorcycle_observed_after_enter_s', 'motorcycle_risk_after_enter_s',
                            'motorcycle_brake_s', 'motorcycle_target_gap_m', 'motorcycle_min_gap_after_enter_m',
                            'motorcycle_gap_at_pass_m', 'bike_pass_ego_s'):
                    measurement[key] = result.get(key)
            monitor.publish(
                dict(**state, frame=frame, sim_s=now, speed_m_s=state['speed'], target_speed_m_s=desired,
                     brake=brake, throttle=throttle, steer=steer,
                     state='위험 정지' if stopping else '저속 접근' if low_speed else '주행',
                     sensor_reason='교차 차량과 간격을 두고 저속 접근' if low_speed and not decision.get('inspection_m_s') else decision['reason']),
                lambda: [p for scan in cloud for p in scan if p[2] > .3], tracking.tracks, route, follower.index,
                decision=dict(active=decision['stop'], ids=decision['ids'], kind='traffic', label='교차로 위험',
                              mode='slow' if low_speed else 'stop'),
                evaluation=measurement)
            if result['collisions'] or min(ego_gap, background_minimum) < .5:
                result['outcome'] = 'near' if not result['collisions'] else 'collision'
                break
            if state['x'] < -16.:
                result['outcome'] = 'completed'
                break
            time.sleep(max(0., DT - (time.monotonic() - tick)))
        result.update(min_body_gap_m=minimum if math.isfinite(minimum) else None,
                      minimum_background_gap_m=background_minimum if math.isfinite(background_minimum) else None,
                      actual_stop=actual_stop, duration_s=now, rolling_seconds=rolling_seconds,
                      stopped_seconds=stopped_seconds)
    finally:
        if monitor:
            status = {'error':'시연 오류','timeout':'시간 제한 · 좌회전 미완료','near':'간격 기준 중단',
                      'collision':'충돌 이벤트','completed':'좌회전 완료','cancelled':'시연 취소'}[result['outcome']]
            final_evaluation = dict(min_body_gap_m=result['min_body_gap_m'])
            if snow is not None:
                if snow['packets']:
                    snow['mean_packet_processing_ms'] = snow['processing_total_ms'] / snow['packets']
                final_evaluation['snow'] = dict(snow)
            if enter_overtake:
                final_evaluation.update({key: result.get(key) for key in (
                    'enter_s', 'motorcycle_launch_s', 'motorcycle_observed_after_enter_s', 'motorcycle_risk_after_enter_s',
                    'motorcycle_brake_s', 'motorcycle_target_gap_m', 'motorcycle_min_gap_after_enter_m',
                    'motorcycle_gap_at_pass_m', 'bike_pass_ego_s')})
            try:
                monitor.close(status, evaluation=final_evaluation)
            except Exception as error:
                result.setdefault('recording_errors', []).append(f'모니터 저장: {error}')
        try:
            cleanup_owned(client, world, owned, original, out/'cleanup.json')
        except Exception as error:
            result.setdefault('recording_errors', []).append(f'시험 객체 정리: {error}')
        try:
            spectator.set_transform(previous_view)
        except Exception as error:
            result.setdefault('recording_errors', []).append(f'관전 시점 복원: {error}')
        summary = out / 'summary.json'
        pending_summary = summary.with_suffix('.json.tmp')
        pending_summary.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        pending_summary.replace(summary)
        if enter_overtake and snow is None:
            try:
                collect(out.parent)
            except (OSError, ValueError) as error:
                print(f'그래프용 CSV 갱신 실패 · 원본은 {summary}에 저장했습니다 · {error}', file=sys.stderr)
    print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--west-traffic', action='store_true', help='서쪽에서 동쪽으로 직진하는 차량 3대 추가')
    parser.add_argument('--motorcycle', action='store_true', help='남쪽에서 빠르게 추월하는 오토바이 추가')
    parser.add_argument('--rolling', action='store_true', help='위험 구간 전에서 멈출 여유가 있을 때 한해 저속 접근')
    parser.add_argument('--enter-overtake', action='store_true', help='혼잡 교차로에서 Enter로 가까운 오토바이 추월 실행')
    parser.add_argument('--overtake-seed', type=int, help='같은 추월 목표 간격을 다시 뽑는 설정 번호')
    parser.add_argument('--snow-mode', choices=('raw', 'hybrid'), help='합성 눈 필터 끔 또는 켬')
    parser.add_argument('--snow-seed', type=int, default=72)
    args = parser.parse_args()
    run(args.output, add_west_traffic=args.west_traffic, motorcycle=args.motorcycle,
        rolling=args.rolling, enter_overtake=args.enter_overtake, overtake_seed=args.overtake_seed,
        snow_mode=args.snow_mode, snow_seed=args.snow_seed)
