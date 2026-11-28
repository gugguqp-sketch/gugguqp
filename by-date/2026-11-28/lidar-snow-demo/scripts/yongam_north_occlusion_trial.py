"""북쪽 트럭 가림과 좌회전만 CARLA에서 짝지어 비교한다."""
import argparse
from bisect import bisect_left
from collections import deque
import csv
import json
import math
from pathlib import Path
from queue import Empty, SimpleQueue
import time

import carla

from carla_trial_cleanup import cleanup_owned
from minimal_drive_stop import pose
from t_junction_fixture import polygon_distance
from t_junction_passage_test import steering_geometry
from turn_route_follower import RouteFollower
from yongam_flow_guard import FlowTurnGuard, conflict_window
from yongam_follow_camera import fixed_follow
from yongam_lidar_follow import WestLidar, world_points
from yongam_north_occlusion import NorthOcclusion
from yongam_routes import build_route, rectangle
from yongam_route_preview import RoutePreview
from yongam_section_measure import SectionMeasurement
from yongam_telemetry import Telemetry

ROOT = Path(__file__).resolve().parents[1]
MAP = ROOT / 'maps/yongam-parking-v3/yongam_compact_center_v1.xodr'
DT = 1 / 30
BOX_ROI = (-9., 7., -48., 12.)
PROBES = [(-3.8, -31.), (-3.8, -39.), (-1.65, -31.)]


def spawn(world, owned, model, transform, name):
    actor = world.spawn_actor(world.get_blueprint_library().find(model), transform)
    owned.append((name, actor))
    return actor


def body(actor, state):
    box = actor.bounding_box
    return rectangle(state, (box.extent.x, box.extent.y), (box.location.x, box.location.y))


def motorcycle_path(y):
    phase = min(1., max(0., (y + 13.) / 7.))
    return -4.25 + 2.60 * phase**2 * (3 - 2 * phase)


def motorcycle_schedule(road_map, speed, arrival):
    positions = [npc_transform(road_map, -62. + i * .05) for i in range(1921)]
    arc = [0.]
    for a, b in zip(positions, positions[1:]):
        arc.append(arc[-1] + a.location.distance(b.location))
    arrival_distance = arc[1100]  # y = -7 m
    out = []
    for i in range(1, 361):
        distance = min(arc[-1], max(0., arrival_distance + speed / 3.6 * (i * DT - arrival)))
        j = max(1, bisect_left(arc, distance))
        part = (distance - arc[j-1]) / (arc[j] - arc[j-1])
        out.append(npc_transform(road_map, -62. + (j - 1 + part) * .05))
    return out


def npc_transform(road_map, y):
    # 트럭 옆으로 들어오다가 트럭 통과 뒤 맞은편 차로 중심으로 복귀한다.
    phase = min(1., max(0., (y + 13.) / 7.))
    x = motorcycle_path(y)
    slope = 2.60 * 6 * phase * (1 - phase) / 7.
    if y < -10.6:
        z = road_map.get_waypoint_xodr(3, 1, -y - 10.6).transform.location.z
    else:
        z = 0.
    return carla.Transform(carla.Location(x, y, z + .18),
                           carla.Rotation(yaw=math.degrees(math.atan2(1., slope))))


def run(client, world, config, out, mode, speed, arrival, with_truck, *, demo=False):
    out.mkdir(parents=True)
    owned = []
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = DT
    settings.no_rendering_mode = not demo
    settings.substepping = True
    settings.max_substep_delta_time = .01
    settings.max_substeps = 10
    hits, scans = SimpleQueue(), SimpleQueue()
    rows = []
    meter = monitor = None
    prior_view = world.get_spectator().get_transform() if demo else None
    first_return = first_precaution = first_brake = None
    minimum_gap = math.inf
    result = None
    outcome = 'timeout'
    try:
        world.apply_settings(settings)
        road_map = world.get_map()
        route = build_route(road_map, 'A', 9.)
        start = road_map.get_waypoint_xodr(1, 1, 9.).transform
        start.location.z += .3
        ego = spawn(world, owned, 'vehicle.tesla.model3', start, 'A')
        ego.apply_control(carla.VehicleControl(brake=1.))
        collision_actors = [('A', ego)]
        if with_truck:
            truck_place = road_map.get_waypoint_xodr(3, 1, 8.4).transform
            truck_place.location.z += .3
            truck = spawn(world, owned, 'vehicle.carlamotors.carlacola', truck_place, 'truck')
            truck.apply_control(carla.VehicleControl(brake=1., hand_brake=True))
            collision_actors.append(('truck', truck))
        if speed:
            motorcycle = spawn(world, owned, 'vehicle.kawasaki.ninja', npc_transform(road_map, -62.), 'M')
            motorcycle.set_simulate_physics(False)
            schedule = motorcycle_schedule(road_map, speed, arrival)
            previous_m = motorcycle.get_location()
        for name, actor in collision_actors:
            collision = world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),
                                          carla.Transform(), attach_to=actor)
            owned.append((name + '_collision', collision))
            collision.listen(lambda event, name=name: hits.put((name, event.frame, event.other_actor.type_id)))
        lidar_bp = world.get_blueprint_library().find('sensor.lidar.ray_cast')
        for key, value in dict(channels=32, range=45, points_per_second=128000, rotation_frequency=10,
                               upper_fov=5, lower_fov=-35, sensor_tick=0, noise_stddev=0,
                               dropoff_general_rate=0.).items():
            lidar_bp.set_attribute(key, str(value))
        lidar = world.spawn_actor(lidar_bp, carla.Transform(carla.Location(z=2.2)), attach_to=ego)
        owned.append(('lidar', lidar))
        if speed:
            meter = SectionMeasurement(world, motorcycle, lidar, out)

        def receive(data):
            raw = bytes(data.raw_data)
            if meter:
                meter.capture(data, raw)
            scans.put((data.frame, data.timestamp, data.transform, raw))

        lidar.listen(receive)
        route_preview = RoutePreview(world) if demo else None
        if demo:
            monitor = Telemetry(out)
            monitor.configure(route=route, sensor=dict(channels=32, range=45, rotation_frequency=10),
                              scenario=dict(demo='motorcycle', title='북쪽 트럭 뒤 오토바이',
                                            algorithm=mode, bounds=[-33, 14, -43, 25]))
            monitor.write(dict(run_id=out.name, mode='waiting', phase='오토바이 시연 준비',
                               metadata=monitor.metadata))
            spectator = world.get_spectator()
            fixed_follow(spectator, start)
        for _ in range(50):
            world.tick()
            if demo:
                time.sleep(DT)
        collision_events = []
        while not hits.empty():
            collision_events.append(hits.get())
        if collision_events:
            raise RuntimeError(f'초기 배치 접촉 {collision_events}')
        origin = world.get_snapshot().timestamp.elapsed_seconds
        geometry = steering_geometry(ego.get_physics_control(), ego.get_transform(), ego.bounding_box)
        follower = RouteFollower(route, geometry['wheelbase_m'], geometry['rear_x_m'],
                                 geometry['max_angle_deg'], lookahead=2.7, steer_rate=1.2)
        tracking = WestLidar(roi=BOX_ROI, merge_gap=.9, max_velocity=31., max_group_y_m=6.5,
                             bootstrap_association=True)
        tracking.tracker.gate = 3.6
        guard = FlowTurnGuard(dict(config['flow_turn'], track_speed_cap_m_s=31.))
        visibility = NorthOcclusion(PROBES)
        preview = deque(maxlen=3)
        if meter:
            meter.active = True
        for i in range(1, 361):
            now = i * DT
            tick = time.monotonic()
            if speed:
                transform_step = carla.command.ApplyTransform(motorcycle.id, schedule[i-1])
                response, = client.apply_batch_sync([transform_step], False)
                if response.has_error():
                    raise RuntimeError(response.error)
            frame = world.tick()
            snap = world.get_snapshot()
            if snap.frame != frame:
                raise RuntimeError('시험 프레임과 CARLA 스냅샷 불일치')
            timestamp = snap.timestamp.elapsed_seconds
            while True:
                try:
                    sensor_frame, ts, transform, raw = scans.get(timeout=2.)
                except Empty as error:
                    raise RuntimeError(f'프레임 {frame} LiDAR 수신 지연') from error
                if sensor_frame > frame:
                    raise RuntimeError(f'프레임 {frame} LiDAR 기록 누락')
                points = world_points(transform, raw, BOX_ROI, height_band=(.3, 3.4))
                tracking.ingest_points(ts, [p for p in points if p[2] < 2.3])
                visibility.ingest(ts, transform.location, [p for p in points if p[2] > 1.5])
                if demo:
                    preview.append(points)
                if sensor_frame == frame:
                    break
            if meter:
                meter.tick(snap, now)
                if first_return is None and meter.frames[frame]['points']:
                    first_return = now
            own = snap.find(ego.id)
            own_transform = own.get_transform()
            if demo:
                fixed_follow(spectator, own_transform)
            state = pose(own_transform)
            state['speed'] = own.get_velocity().length()
            steer, info = follower.update(state['x'], state['y'], math.radians(state['yaw']), now)
            target = min(6., config['flow_turn']['turn_m_s'])
            reactive = guard.update(timestamp - origin, state, tracking.tracks, route, follower.index, target)
            window = conflict_window(route, follower.index, state, 1.)
            remaining = window['t_in'] if window else None
            seen = visibility.states(timestamp)
            precaution = visibility.limit(target, remaining) if 'blocked' in seen else target
            desired = min(reactive['target_m_s'], precaution) if mode == 'occlusion' else reactive['target_m_s']
            error = desired - state['speed']
            throttle = 0. if desired <= 0 or error < -.15 else max(.06, min(.45, .45 * error))
            brake = 1. if desired <= 0 else min(.7, max(0., -.32 * error)) if error < -.15 else 0.
            ego.apply_control(carla.VehicleControl(throttle=throttle, brake=brake, steer=steer,
                                                  manual_gear_shift=True, gear=1))
            ego_body = body(ego, state)
            m_pose = snap.find(motorcycle.id).get_transform() if speed else None
            m_gap = polygon_distance(ego_body, body(motorcycle, pose(m_pose))) if speed else None
            truck_gap = polygon_distance(ego_body, body(truck, pose(truck.get_transform()))) if with_truck else None
            m_speed = None
            if speed:
                current_m = m_pose.location
                if i > 1:
                    m_speed = current_m.distance(previous_m) / DT * 3.6
                previous_m = current_m
            while not hits.empty():
                collision_events.append(hits.get())
            if m_gap is not None:
                minimum_gap = min(minimum_gap, m_gap)
            limited_by_sight = mode == 'occlusion' and precaution < reactive['target_m_s']
            if first_precaution is None and limited_by_sight:
                first_precaution = now
            if first_brake is None and brake > .1:
                first_brake = now
            if monitor:
                risk = limited_by_sight or reactive['target_m_s'] < target
                route_preview.draw(now, route, follower.index, state,
                                   'stop' if desired <= 0 else 'slow' if risk else 'drive')
                if limited_by_sight:
                    reason = '북쪽 접근로 가림 · 교차 구간 전 감속'
                    kind = 'occlusion'
                else:
                    reason = reactive['reason']
                    kind = 'turn'
                monitor.publish(
                    dict(**state, frame=frame, sim_s=now, speed_m_s=state['speed'], target_speed_m_s=desired,
                         throttle=throttle, brake=brake, steer=steer, state='가림 대응' if limited_by_sight else
                         '관측 후보 대응' if risk else '좌회전 접근', sensor_reason=reason),
                    lambda: [point for scan in preview for point in scan], tracking.tracks, route, follower.index,
                    decision=dict(active=risk, ids=[] if limited_by_sight or reactive['threat_id'] is None
                                  else [reactive['threat_id']], kind=kind,
                                  label='가림 감속' if limited_by_sight else '관측 후보',
                                  mode='slow' if desired > 0 else 'stop',
                                  probes=[[*point, level] for point, level in zip(PROBES, seen)]),
                    evaluation=dict(current_gap_m=m_gap, min_body_gap_m=minimum_gap if speed else None,
                                    gap_threshold_m=.5, motorcycle_command_kmh=speed,
                                    first_return_s=first_return, first_precaution_s=first_precaution,
                                    first_brake_s=first_brake, clearance_m=remaining))
            rows.append(dict(sim_s=now, x_m=state['x'], y_m=state['y'], speed_m_s=state['speed'],
                             brake=brake, target_m_s=desired, reaction_m_s=reactive['target_m_s'],
                             precaution_m_s=precaution, clearance_m=remaining,
                             sight='|'.join(seen), motorcycle_gap_m=m_gap, motorcycle_kmh=m_speed,
                             motorcycle_y_m=m_pose.location.y if m_pose else None, truck_gap_m=truck_gap,
                             path_error_m=info['rear_path_error_m'], track_id=reactive['threat_id']))
            if collision_events or (m_gap is not None and m_gap < .5) or (truck_gap is not None and truck_gap < .5):
                outcome = 'collision' if collision_events else 'near'
                break
            if state['x'] < -10.:
                outcome = 'completed'
                break
            if demo:
                time.sleep(max(0., DT - (time.monotonic() - tick)))
        metrology = meter.finish() if meter is not None else None
        meter = None
        observations = json.loads((out/'section-observations.json').read_text()) if speed else []
        approach_speeds = [r['motorcycle_kmh'] for r in rows if speed and r['motorcycle_kmh'] is not None
                           and -15. < r['motorcycle_y_m'] < 5.]
        result = dict(mode=mode, with_truck=with_truck, npc_speed_kmh=speed, planned_arrival_s=arrival if speed else None,
                      outcome=outcome, duration_s=rows[-1]['sim_s'],
                      minimum_gap_m=min(r['motorcycle_gap_m'] for r in rows) if speed else None,
                      minimum_truck_gap_m=min(r['truck_gap_m'] for r in rows) if with_truck else None,
                      measured_passage_npc_kmh=sum(approach_speeds) / len(approach_speeds) if approach_speeds else None,
                      passage_speed_samples=len(approach_speeds),
                      stopped_s=sum(DT for r in rows if r['sim_s'] > 1 and r['speed_m_s'] < .1),
                      blocked_frames=sum('blocked' in r['sight'] for r in rows),
                      first_return_s=next((r['sim_s'] for r in observations if r['points']), None),
                      first_precaution_s=first_precaution, first_brake_s=first_brake,
                      max_path_error_m=max(r['path_error_m'] for r in rows),
                      collision_events=collision_events, metrology=metrology)
        with (out / 'trace.csv').open('w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
        return result
    finally:
        if meter is not None:
            meter.active = False
        if monitor:
            status = {'timeout': '시간 제한 · 좌회전 미완료', 'near': '최소 간격 기준 중단',
                      'collision': '충돌 이벤트', 'completed': '좌회전 완료'}[outcome] if result else '시험 오류'
            monitor.close(status, evaluation=dict(outcome=outcome if result else 'error',
                                                   min_body_gap_m=None if minimum_gap == math.inf else minimum_gap,
                                                   first_return_s=first_return, first_precaution_s=first_precaution,
                                                   first_brake_s=first_brake))
        cleanup_owned(client, world, owned, original, out/'cleanup.json')
        if prior_view is not None:
            world.get_spectator().set_transform(prior_view)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--prepare', action='store_true', help='용암 맵을 서버에 새로 로드')
    parser.add_argument('--speed', nargs='+', type=int, default=[0, 110])
    parser.add_argument('--arrival', nargs='+', type=float, default=[4.])
    parser.add_argument('--demo', choices=['occlusion', 'reactive'], help='선택한 방식 한 회를 차량 화면과 모니터로 시연')
    parser.add_argument('--include-no-truck', action='store_true', help='트럭과 오토바이가 없는 비교 시험도 실행')
    args = parser.parse_args()
    if args.demo and (args.include_no_truck or len(args.speed) != 1 or len(args.arrival) != 1):
        parser.error('시연은 --speed 값 하나와 --arrival 값 하나를 사용합니다')
    if any(speed != 0 and not 60 <= speed <= 110 for speed in args.speed):
        parser.error('속도 0(대조) 또는 60~110 km/h만 가능')
    if any(not math.isfinite(t) or not 0 < t < 10 for t in args.arrival):
        parser.error('예정 도달 시각은 0초 초과 10초 미만')
    if not args.demo:
        args.output.mkdir(parents=True)
    client = carla.Client('localhost', 2000)
    client.set_timeout(50.)
    world = client.generate_opendrive_world(MAP.read_text()) if args.prepare else client.get_world()
    if world.get_map().to_opendrive() != MAP.read_text():
        raise RuntimeError('용암 맵 확인 실패. 전용 시험 서버에서 --prepare 사용')
    config = json.loads((ROOT/'configs/yongam/evaluation-intersection-rear-60.json').read_text())
    if args.demo:
        result = run(client, world, config, args.output, args.demo, args.speed[0], args.arrival[0], True, demo=True)
        (args.output/'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
        print(json.dumps(result, ensure_ascii=False), flush=True)
        return
    results = []
    cases = [(speed, arrival, True) for speed in args.speed
             for arrival in (args.arrival if speed else args.arrival[:1])]
    if args.include_no_truck:
        cases.append((0, args.arrival[0], False))
    for speed, arrival, with_truck in cases:
        obstacle = 'truck' if with_truck else 'open'
        for mode in ('reactive', 'occlusion'):
            result = run(client, world, config, args.output/f'{obstacle}-{speed}-{arrival:.3f}-{mode}',
                         mode, speed, arrival, with_truck)
            results.append(result)
            print(json.dumps(result, ensure_ascii=False), flush=True)
            (args.output/'summary.json').write_text(json.dumps(results, ensure_ascii=False, indent=2)+'\n')



if __name__ == '__main__':
    main()
