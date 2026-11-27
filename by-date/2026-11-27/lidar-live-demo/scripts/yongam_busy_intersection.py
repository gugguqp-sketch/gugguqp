"""용암 교차로에서 배경 차량과 보행자 사이의 LiDAR 좌회전 부분 시연."""
import argparse
from collections import deque
from itertools import combinations
import json
import math
from pathlib import Path
from queue import SimpleQueue
import time

import carla

from carla_trial_cleanup import cleanup_owned
from minimal_drive_stop import pose
from route_obstacle_guard import RouteObstacleGuard
from t_junction_fixture import polygon_distance
from t_junction_passage_test import steering_geometry
from turn_route_follower import RouteFollower
from yongam_follow_camera import fixed_follow
from yongam_lidar_follow import WestLidar, world_points
from yongam_north_occlusion_trial import MAP, body, spawn
from yongam_route_preview import RoutePreview
from yongam_routes import build_route, paved_contains_for_overtaker
from yongam_telemetry import Telemetry

DT = 1 / 30
ROI = (-43., 40., -43., 44.)


def north_pose(road_map, y):
    z = 0.
    if y < -10.6:
        z = road_map.get_waypoint_xodr(3, 1, -y - 10.6).transform.location.z
    return carla.Transform(carla.Location(-1.65, y, max(0., z) + .30), carla.Rotation(yaw=90))


def east_pose(x, y=-4.95, yaw=180.):
    return carla.Transform(carla.Location(x, y, .12), carla.Rotation(yaw=yaw))


def overtake_pose(now):
    y = max(-28., 31. - (48./3.6)*max(0., now-12.))
    entering = y >= 10.
    progress = min(1., max(0., ((24. if entering else 6.5)-y)/8.))
    blend = progress**2*(3.-2.*progress)
    x = (1.65 if entering else -1.65) + (-3.3 if entering else 3.3)*blend
    dx_per_m = (-3.3 if entering else 3.3)*6.*progress*(1.-progress)/8.
    return carla.Transform(carla.Location(x, y, .22),
                           carla.Rotation(yaw=math.degrees(math.atan2(-1., dx_per_m))))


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


def run(out, *, add_west_traffic=False, motorcycle=False, rolling=False):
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
                  motorcycle=int(motorcycle), rolling_approach=rolling,
                  motorcycle_risk=None, motorcycle_observed=None, motorcycle_peak_kmh=None,
                  motorcycle_outside_road_frames=0, motorcycle_launch_s=None, north_clear_s=None)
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
            bike = spawn(world, owned, 'vehicle.kawasaki.ninja', overtake_pose(0.), 'M')
            bike.set_simulate_physics(False)
            movers.append((bike, overtake_pose))
            other.append(bike)
        for i, tr in enumerate((east_pose(17., 4.95, 0), east_pose(26., 4.95, 0), east_pose(-39., -4.95))):
            v = spawn(world, owned, 'vehicle.citroen.c3', tr, f'P{i+1}')
            v.set_simulate_physics(False)
            other.append(v)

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
        for key, value in dict(channels=32, range=45, points_per_second=128000, rotation_frequency=10,
                               upper_fov=5, lower_fov=-35, dropoff_general_rate=0.).items():
            lidar_bp.set_attribute(key, str(value))
        lidar = world.spawn_actor(lidar_bp, carla.Transform(carla.Location(z=2.2)), attach_to=ego)
        owned.append(('LiDAR', lidar))
        lidar.listen(lambda d: scans.put((d.frame, d.timestamp, d.transform, bytes(d.raw_data))))

        monitor = Telemetry(out)
        title = f'혼잡 교차로 · 차량 {result["cars"]}대와 보행자 4명'
        if motorcycle:
            title += ' · 오토바이 추월'
        monitor.configure(route=route, sensor=dict(channels=32, range=45, rotation_frequency=10),
                          scenario=dict(demo='traffic', title=title,
                                        bounds=[-31, 27, -26, 31]))
        monitor.write(dict(run_id=out.name, mode='waiting', phase='교차로 시연 준비', metadata=monitor.metadata))
        fixed_follow(spectator, start)
        for _ in range(45):
            world.tick()
            time.sleep(.03)
        geometry = steering_geometry(ego.get_physics_control(), ego.get_transform(), ego.bounding_box)
        follower = RouteFollower(route, geometry['wheelbase_m'], geometry['rear_x_m'],
                                 geometry['max_angle_deg'], lookahead=2.7, steer_rate=1.2)
        tracking = WestLidar(roi=ROI, merge_gap=.65, max_velocity=23. if motorcycle else 18., max_group_y_m=7.,
                             bootstrap_association=True, require_edge_motion=True)
        guard, preview = RouteObstacleGuard(), RoutePreview(world)
        cloud = deque(maxlen=3)
        minimum, background_minimum = math.inf, math.inf
        was_stopped = False
        actual_stop = False
        rolling_seconds = stopped_seconds = 0.
        last_bike_location = None
        clear_to_move_since = None
        last_target = 3.5
        result['outcome'] = 'timeout'
        pawns = [ego, *other]
        for i in range(1, 1051 if add_west_traffic else 751):
            now = i * DT
            tick = time.monotonic()
            commands = [carla.command.ApplyTransform(v.id, path(now)) for v, path in movers]
            for response in client.apply_batch_sync(commands, False):
                if response.has_error():
                    raise RuntimeError(response.error)
            # 교통 참가자의 입력은 시연 진행용이다. 자율차 제어는 자신의 상태와 LiDAR를 쓴다.
            direction = -1 if .35 < now < 3.2 else 1 if 3.65 < now < 6.55 else 0
            walkers[0].apply_control(carla.WalkerControl(direction=carla.Vector3D(direction, 0, 0),
                                                        speed=2.15 if direction else 0.))
            for walker, sign in zip(walkers[1:], (1., -1., -1.)):
                walker.apply_control(carla.WalkerControl(direction=carla.Vector3D(0, sign, 0),
                                                        speed=1.15 if now < 4. else 0.))
            frame = world.tick()
            snapshot = world.get_snapshot()
            while True:
                scan_frame, timestamp, sensor_pose, raw = scans.get(timeout=2.)
                points = world_points(sensor_pose, raw, ROI, height_band=(-2.5, 3.3))
                cloud.append(points)
                tracking.ingest_points(timestamp, [p for p in points if .3 < p[2] < 2.3])
                if scan_frame == frame:
                    break
                if scan_frame > frame:
                    raise RuntimeError('LiDAR 프레임이 일치하지 않습니다')
            own = snapshot.find(ego.id)
            transform = own.get_transform()
            state = dict(**pose(transform), speed=own.get_velocity().length())
            fixed_follow(spectator, transform)
            steer, _ = follower.update(state['x'], state['y'], math.radians(state['yaw']), now)
            decision = guard.update(now, state, tracking.tracks, route, follower.index, 3.5,
                                    visibility_points=[p for scan in cloud for p in scan])
            rolling_speed = rolling_target(state, decision, route, follower.index, tracking.tracks) if rolling else 0.
            desired = rolling_speed if decision['stop'] else 3.5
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
            preview.draw(now, route, follower.index, state, 'stop' if stopping else 'slow' if low_speed else 'drive',
                         tracks=tracking.tracks, focus_ids=decision['ids'], show_context=motorcycle)
            if stopping != was_stopped:
                result['events'].append(dict(sim_s=now, stop=stopping, ids=decision['ids']))
                was_stopped = stopping
            actual_stop |= stopping and state['speed'] < .1

            states = [pose(snapshot.find(actor.id).get_transform()) for actor in pawns]
            polygons = [body(actor, p) for actor, p in zip(pawns, states)]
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
                        if bike is not None and actor.id == bike.id and result['motorcycle_risk'] is None and polygon_distance(box,poly)<.55:
                            result['motorcycle_risk'] = dict(sim_s=now, track_id=track['id'])
            if bike is not None:
                bike_location = snapshot.find(bike.id).get_transform().location
                bike_poly = polygons[pawns.index(bike)]
                if abs(bike_location.y) > 10.6 and not all(paved_contains_for_overtaker(road_map,x,y) for x,y in bike_poly):
                    result['motorcycle_outside_road_frames'] += 1
                if result['north_clear_s'] is None and all(min(y for _,y in pp) > 10.6
                                                           for actor,pp in zip(pawns,polygons) if actor.id in north_ids):
                    result['north_clear_s'] = now
                if result['motorcycle_observed'] is None:
                    for track in tracking.tracks:
                        if not track['observed']:
                            continue
                        lo,hi=track['lo'],track['hi']
                        box=[lo[:2],(hi[0],lo[1]),hi[:2],(lo[0],hi[1])]
                        if polygon_distance(box,bike_poly)<.35:
                            result['motorcycle_observed']=dict(sim_s=now,track_id=track['id'])
                            break
                if last_bike_location is not None:
                    speed_kmh = bike_location.distance(last_bike_location)*3.6/DT
                    if speed_kmh > 5. and result['motorcycle_launch_s'] is None:
                        result['motorcycle_launch_s'] = now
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
            monitor.publish(
                dict(**state, frame=frame, sim_s=now, speed_m_s=state['speed'], target_speed_m_s=desired,
                     brake=brake, throttle=throttle, steer=steer,
                     sensor_reason='교차 차량과 간격을 두고 저속 접근' if low_speed else decision['reason']),
                lambda: [p for scan in cloud for p in scan if p[2] > .3], tracking.tracks, route, follower.index,
                decision=dict(active=decision['stop'], ids=decision['ids'], kind='traffic', label='교차로 위험',
                              mode='slow' if low_speed else 'stop'),
                evaluation=dict(current_gap_m=ego_gap, min_body_gap_m=minimum, gap_threshold_m=.5))
            if result['collisions'] or min(ego_gap, background_minimum) < .5:
                result['outcome'] = 'near' if not result['collisions'] else 'collision'
                break
            if state['x'] < -16.:
                result['outcome'] = 'completed'
                break
            time.sleep(max(0., DT - (time.monotonic() - tick)))
        result.update(min_body_gap_m=minimum, minimum_background_gap_m=background_minimum,
                      actual_stop=actual_stop, duration_s=now, rolling_seconds=rolling_seconds,
                      stopped_seconds=stopped_seconds)
    finally:
        if monitor:
            status = {'error':'시연 오류','timeout':'시간 제한 · 좌회전 미완료','near':'간격 기준 중단',
                      'collision':'충돌 이벤트','completed':'좌회전 완료'}[result['outcome']]
            monitor.close(status, evaluation=dict(min_body_gap_m=result['min_body_gap_m']))
        cleanup_owned(client, world, owned, original, out/'cleanup.json')
        spectator.set_transform(previous_view)
        (out/'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--west-traffic', action='store_true', help='서쪽에서 동쪽으로 직진하는 차량 3대 추가')
    parser.add_argument('--motorcycle', action='store_true', help='남쪽에서 빠르게 추월하는 오토바이 추가')
    parser.add_argument('--rolling', action='store_true', help='위험 구간 전에서 멈출 여유가 있을 때 한해 저속 접근')
    args = parser.parse_args()
    run(args.output, add_west_traffic=args.west_traffic, motorcycle=args.motorcycle, rolling=args.rolling)
