"""CARLA 용암 직선 도로에서 낮은 가로봉은 정지, 높은 가로봉은 통과하는 시험."""

import argparse
from collections import deque
import csv
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
from queue import Empty, Queue, SimpleQueue
from statistics import median
from struct import iter_unpack
import time
from types import SimpleNamespace

import carla

from carla_trial_cleanup import cleanup_owned
from lidar_height_clearance import gate_opening, observe
from yongam_follow_camera import fixed_follow
from t_junction_passage_test import steering_geometry
import yongam_parking_gate_scene as garage_scene
import yongam_market_frontage as market
import yongam_underground_deck as deck
from yongam_deck_parking import DeckParking
from yongam_follow_camera import FramePacer
from yongam_automatic_barrier import ParkingBarrier

HERE = Path(__file__).resolve().parents[1]
DT = 0.05
ROAD_ID = 4
START_S = 34.0
LIDAR_Z_M = 1.72
CUBE_M = 0.32
MARGIN_M = 0.18
MAX_MPS = 2.0
RAMP_MPS = 12.0 / 3.6  # parking-ramp-demo.xodr의 제한 속도


def ramp_target(station):
    """차단봉 뒤 회전이 풀리면 가속하고 주차층 1m 전까지 원래 속도로 복귀."""
    def blend(t):
        t = max(0., min(1., t))
        return t*t*(3.-2.*t)

    if station < garage_scene.RAMP_S:
        return 2.65 + (RAMP_MPS - 2.65)*blend((station-19.)/7.)
    return MAX_MPS + (RAMP_MPS - MAX_MPS)*blend((garage_scene.DECK_START_S-1.-station)/8.)


GATE_CHECK_WAIT_S = 6.0
CASES = {'high': (2.12, 'pass'), 'low': (1.17, 'stop'), 'unknown': (2.12, 'unknown-stop'),
         'auto': (1.04, 'entry')}


@dataclass
class ParkingHandoff:
    vehicle: carla.Vehicle
    lidar_id: int
    packets: SimpleQueue
    collisions: SimpleQueue
    rotation_hz: int
    sim_s: float
    cruise_m_s: float
    geometry: dict | None = None
    parked_cars: int | None = None
    paint_model: object = None
    snow_lidar: object = None
    falling_snow: object = None


def prepare_garage(world, owned, road):
    from functools import partial
    entry = partial(garage_scene.entrance_transform, road)
    garage_scene.structure(world, owned, road, partial(garage_scene.ramp_transform, road))
    garage_scene.entrance(world, owned, entry)
    market.build(world, owned, entry)
    return deck.build(world, owned, road, os.getenv("DECK_LAYOUT","original"))


def write_json(path, data):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    temporary.replace(path)


def transform_at(origin, forward, right, ahead, lateral, z):
    return carla.Transform(carla.Location(
        x=origin.x + ahead * forward[0] + lateral * right[0],
        y=origin.y + ahead * forward[1] + lateral * right[1],
        z=origin.z + z,
    ))


def spawn_beam(world, owned, transform, truth_height):
    bp = world.get_blueprint_library().find('static.prop.mesh')
    bp.set_attribute('mesh_path', '/Engine/BasicShapes/Cube.Cube')
    bp.set_attribute('scale', str(CUBE_M))
    bp.set_attribute('mass', '0')
    bp.set_attribute('role_name', 'yongam_clearance_demo')
    bar = []
    for tile in range(-4, 6):
        actor = world.spawn_actor(bp, transform(14.0, tile * CUBE_M, truth_height + CUBE_M / 2))
        owned.append(('bar-' + str(tile), actor))
        bar.append(actor)
    for rung in range(math.floor(truth_height / CUBE_M)):
        post = world.spawn_actor(bp, transform(14.0, 1.61, CUBE_M * (rung + 0.5)))
        owned.append((f'post-{rung}', post))
    return bar


def sensor_points(measurement, forward, right):
    rows = measurement.transform.get_matrix()
    forward_row = [rows[0][i]*forward[0] + rows[1][i]*forward[1] for i in range(4)]
    right_row = [rows[0][i]*right[0] + rows[1][i]*right[1] for i in range(4)]
    fx, fy, fz, f0 = forward_row
    rx, ry, rz, r0 = right_row
    zx, zy, zz, z0 = rows[2]
    # 길고 평평한 시험 도로에서 쓰는 좁은 띠만 저장한다.
    points = []
    for x, y, z, _ in iter_unpack('<ffff', measurement.raw_data):
        ahead = x*fx + y*fy + z*fz
        lateral = x*rx + y*ry + z*rz
        if 2.4 <= ahead <= 22.25 and abs(lateral) <= 1.5:
            points.append((ahead+f0, lateral+r0, x*zx+y*zy+z*zz+z0))
    return points


def draw_barrier(world, placement, height, decision):
    # 물리 물체 바로 앞 표면에 반사 띠를 표시한다. 이 선은 센서 입력에 포함되지 않는다.
    white, red, yellow = carla.Color(64, 62, 57), carla.Color(81, 9, 15), carla.Color(83, 53, 10)

    def stripe(y0, y1, z, color, thick):
        a, b = placement(13.829, y0, z), placement(13.829, y1, z)
        world.debug.draw_line(a.location, b.location, thickness=thick, color=color, life_time=.17)

    for z in (height+.08, height+.16, height+.24):
        stripe(-1.43, 1.72, z, white, .065)
    for y in (-1.18, -.36, .46, 1.28):
        stripe(y, y+.34, height+.16, red, .062)
    for z in (index * .115 for index in range(1, min(9, int(height/.115)))):
        stripe(1.46, 1.76, z, yellow, .078)
    if decision in ('pass', 'stop'):
        color = carla.Color(27, 74, 44) if decision == 'pass' else carla.Color(92, 29, 39)
        stripe(-1.43, 1.40, height-.03, color, .025)


def read_measurement(queue, frame, shared=False):
    deadline = time.monotonic() + 2.0
    try:
        while True:
            item = queue.get(timeout=max(0.0, deadline - time.monotonic()))
            if shared:
                scan_frame, _, transform, raw_data = item
                if scan_frame == frame:
                    return SimpleNamespace(transform=transform, raw_data=raw_data)
                continue
            if item.frame == frame:
                return item
    except Empty:
        return None


def capture_scene(world, owned, spectator, output, view=None):
    bp = world.get_blueprint_library().find('sensor.camera.rgb')
    bp.set_attribute('image_size_x', '960')
    bp.set_attribute('image_size_y', '600')
    bp.set_attribute('fov', '79')
    sensor = world.spawn_actor(bp, view if view is not None else spectator.get_transform())
    owned.append(('camera-' + output.stem, sensor))
    images = Queue()
    sensor.listen(images.put)
    for _ in range(9):
        world.tick(8)
        if not images.empty():
            images.get_nowait().save_to_disk(str(output))
            sensor.stop()
            return True
    sensor.stop()
    return False


def run_case(client, world, root, case, wall_pace, publish, garage, hold_final=0, gate_check=None, *, handoff=None, monitor=None):
    relative_height, expected = CASES[case]
    automatic = case == 'auto'
    if gate_check:
        expected = 'gate-wait'
    output = root / case
    output.mkdir()
    original = world.get_settings()
    spectator = world.get_spectator()
    old_camera = spectator.get_transform()
    original_ids = {actor.id for actor in world.get_actors()}
    owned = []
    journey = None
    traffic = None    # 12/16 선택 옵션: MARKET_TRAFFIC_SEED 가 있을 때만 교차 도로 무작위 차량(market_traffic.py)
    signal_cycle = None
    approach = None
    preview = assist = cross_check = None
    cross_track = None   # 12/16 보완: MARKET_CROSS_TRACK=1 이면 교차 차량을 물체별로 추적(market_cross_tracker.py)
    guide = []
    guide_segments = 0
    result = dict(mode=case, expected=expected, collisions=[], status='error')
    try:
        dt = original.fixed_delta_seconds if handoff else DT
        rotation_hz = handoff.rotation_hz if handoff else 10
        if handoff is None:
            settings = world.get_settings()
            settings.synchronous_mode = True
            settings.fixed_delta_seconds = dt
            world.apply_settings(settings)
        road = world.get_map()
        if garage:
            pose = garage_scene.start_pose(road)
            ramp = garage_scene.waypoint(road, garage_scene.RAMP_S)
            route, approach_count = garage_scene.route_points(road, 16.0 if handoff else 96.0, preview=guide)

        else:
            start = road.get_waypoint(carla.Location(x=-START_S, y=-1.65, z=0))
            end = road.get_waypoint(carla.Location(x=-START_S-21, y=-1.65, z=0))
            if (start.road_id != ROAD_ID or end.road_id != ROAD_ID or
                    abs(start.transform.location.z - end.transform.location.z) > 0.04 or
                    abs(start.transform.rotation.yaw + 180) > 0.5):
                raise RuntimeError('용암 서쪽 평지(road 4)에서 실행하세요. prepare-signal로 준비할 수 있어요.')
            pose, ramp = start.transform, start.transform
        origin = ramp.location
        yaw = math.radians(ramp.rotation.yaw)
        forward = (math.cos(yaw), math.sin(yaw))
        right = (-forward[1], forward[0])

        def placement(ahead, lateral, z):
            if garage:
                return garage_scene.ramp_transform(road, ahead, lateral, z)
            return transform_at(origin, forward, right, ahead, lateral, z)

        barrier = None
        if garage:


            def entry_placement(ahead, lateral, z):
                return garage_scene.entrance_transform(road, ahead, lateral, z)

            result['parked_cars'] = (handoff.parked_cars if handoff and handoff.parked_cars is not None
                                     else prepare_garage(world, owned, road))
            signs = market.sign_lines(entry_placement)
            cycle = round(1.25/dt)
        if automatic:
            barrier = ParkingBarrier(world, owned, entry_placement)
            gate_pose = garage_scene.waypoint(road, garage_scene.ENTRANCE_GATE_S)
            gate_yaw = math.radians(gate_pose.rotation.yaw)
            gate_forward = (math.cos(gate_yaw), math.sin(gate_yaw))
            gate_right = (-gate_forward[1], gate_forward[0])
            gate_location = gate_pose.location
            gate_x = gate_location.x*gate_forward[0] + gate_location.y*gate_forward[1]
            gate_y = gate_location.x*gate_right[0] + gate_location.y*gate_right[1]
            props = []
        else:
            props = spawn_beam(world, owned, placement, relative_height)
        if handoff:
            vehicle, lidar_id, packets = handoff.vehicle, handoff.lidar_id, handoff.packets
        else:
            vehicle_bp = world.get_blueprint_library().find('vehicle.tesla.model3')
            vehicle_bp.set_attribute('color', '28,87,174')
            vehicle = world.spawn_actor(vehicle_bp, carla.Transform(
                pose.location + carla.Location(z=.35), pose.rotation))
            owned.append(('ego', vehicle))
            vehicle.apply_control(carla.VehicleControl(brake=1))
            collision = world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),
                                          carla.Transform(), attach_to=vehicle)
            owned.append(('collision', collision))
            collision.listen(lambda event: result['collisions'].append(dict(frame=event.frame,
                             other=event.other_actor.type_id)))
            lidar_bp = world.get_blueprint_library().find('sensor.lidar.ray_cast')
            for key, value in {
                'channels': '64', 'range': '26', 'points_per_second': '220000',
                'rotation_frequency': '10', 'upper_fov': '25', 'lower_fov': '-30',
                'dropoff_general_rate': '0', 'dropoff_zero_intensity': '0',
                'noise_stddev': '0', 'sensor_tick': '0',
            }.items():
                lidar_bp.set_attribute(key, value)
            lidar = world.spawn_actor(lidar_bp, carla.Transform(carla.Location(z=LIDAR_Z_M)), attach_to=vehicle)
            owned.append(('lidar', lidar))
            lidar_id = lidar.id
            packets = Queue()
            lidar.listen(packets.put)
            fixed_follow(spectator, pose)
            for _ in range(16):
                frame = world.tick(8)
                read_measurement(packets, frame)
        if garage:
            market.mark(world, entry_placement)
        if garage and hold_final and handoff is None:
            garage_scene.mark_entrance(world, entry_placement)
            if automatic:
                barrier.draw()
            result['street_preview_saved'] = capture_scene(world, owned, spectator, output/'street-approach.png')

        # 차량 높이는 장착 시 입력 가능한 차체 치수다. 가로봉 설치 높이는
        # 아래의 결과 비교용이며 observe와 차량 제어에는 입력하지 않는다.
        box = vehicle.bounding_box
        vehicle_origin = vehicle.get_transform()
        ground_z = road.get_waypoint(vehicle_origin.location).transform.location.z if handoff else pose.location.z
        roof_m = box.location.z + box.extent.z + vehicle_origin.location.z - ground_z
        route_index = 0
        camera = None
        time_budget_s = 70.0 if garage else 20.0
        if garage:
            geometry = handoff.geometry if handoff and handoff.geometry else steering_geometry(
                vehicle.get_physics_control(), vehicle_origin, box)
            camera = garage_scene.GarageCamera(road, spectator, dt)
            if handoff:
                p = vehicle_origin.location
                route_index = min(range(approach_count), key=lambda index: math.dist((p.x, p.y), route[index]))
                time_budget_s += max(0., p.x - pose.location.x) / 1.5
                camera.pose = old_camera
                v = vehicle.get_velocity()
                result['handoff'] = dict(sim_s=handoff.sim_s, frame=world.get_snapshot().frame,
                                         x=p.x, y=p.y, speed_m_s=math.hypot(v.x, v.y))
                from yongam_t_signal import TSignal
                from yongam_signal_fusion import MarketApproach, install_backplate
                # 시험 환경이 신호를 운영하고, 차량은 별도 센서로 점등 상태를 판단한다.
                signal_config = dict(stop_s=100., stopped_hold_s=.9, cross_yellow_s=1.6, all_red_s=.8)
                signal_cycle = TSignal(world, signal_config)
                install_backplate(world, owned, signal_cycle.lights['91001'])
                stop = road.get_waypoint_xodr(4, -1, signal_config['stop_s']).transform.location
                # 앞차 한 대가 정지선 앞에 대기할 공간을 포함한다.
                # 12/16 선택 옵션: MARKET_NO_LEAD=1 이면 앞차를 빼고 원래 설계대로 정지선 2 m 앞에 선다
                no_lead = os.environ.get('MARKET_NO_LEAD') == '1'
                approach = MarketApproach(world, owned, vehicle, stop, output, stop_margin_m=2.0 if no_lead else 7.4)
                from yongam_journey import Journey
                from yongam_market_control import LaneAssist, CrossCheck
                from yongam_route_preview import RoutePreview
                preview = RoutePreview(world)
                cross_check = CrossCheck(stop)
                if handoff.paint_model is not None:
                    assist = LaneAssist(handoff.paint_model,route[route_index][1])
                if monitor is not None:
                    journey = Journey(monitor, handoff.sim_s, stop, gate_location, route)
                if os.environ.get('MARKET_CROSS_TRACK') == '1':
                    # 12/16 보완: 교차 차량을 물체별로 나눠 추적하고, 정지선을 지난 뒤에도 교차로 진입 전까지 양보한다.
                    from market_cross_tracker import CrossTracker
                    cross_track = CrossTracker(stop, box.extent.y, output=output)
                    cross_check = cross_track
                    if journey is not None:
                        journey.cross = cross_track
                # 203번 직진 연결로의 교차 차량. 동작은 시험 환경에서만 지정한다.
                def cross_pose(s):
                    if s < 27.2:
                        lane = road.get_waypoint_xodr(203, -1, s)
                    else:
                        lane = road.get_waypoint_xodr(5, -1, max(.05, s - 27.2))
                    pose = lane.transform
                    pose.location.z += .04
                    return pose
                if os.environ.get('MARKET_TRAFFIC_SEED'):
                    # 12/16 선택 옵션: 고정 교차 차량 1대 대신 교차 도로 양쪽 무작위 차량. 판단 코드에는 계획을 주지 않는다.
                    from market_traffic import MarketTraffic
                    traffic = MarketTraffic(client, world, road, owned, output, int(os.environ['MARKET_TRAFFIC_SEED']),
                                            os.environ.get('MARKET_TRAFFIC_RUNNER'), signal_cfg=signal_config, dt=dt,
                                            crossing=os.environ.get('MARKET_TRAFFIC_CROSSING') == '1')
                    print(f"교차 도로 무작위 차량 · 시드 {traffic.plan['seed']} · {len(traffic.cars)}대"
                          f" · 교차 녹색 잔여 {traffic.cross_green_s}초"
                          f" · 신호 위반 차량 {'있음' if traffic.plan['runner'] else '없음'}"
                          + (f" · 엇갈림 시연(녹색 뒤 {traffic.plan['crossing_pair']['base_offset_s']:+.2f}초, "
                             f"먼저 {'오른쪽' if traffic.plan['crossing_pair']['first'] == 'SB' else '왼쪽'})"
                             if traffic.plan.get('crossing_pair') else ''), flush=True)
                else:
                    cross_car = world.spawn_actor(world.get_blueprint_library().find('vehicle.audi.tt'),cross_pose(.1))
                    owned.append(('market-cross',cross_car))
                    cross_car.set_simulate_physics(False)
                # 검증용 지연은 배경 차량에만 적용한다. 제어 코드는 시간표를 받지 않는다.
                cross_delay = 5.6 if os.environ.get('YONGAM_LATE_CROSS')=='1' else 0.
                result['background_cross_delay_s']=cross_delay
                cross_start = None
                lead_departure = None
                left_length = 19.4792

                def lead_pose(distance):
                    if distance < 9.:
                        lane = road.get_waypoint_xodr(4, -1, 97. + distance)
                    elif distance < 9. + left_length:
                        lane = road.get_waypoint_xodr(202, -1, max(.05, distance - 9.))
                    else:
                        lane = road.get_waypoint_xodr(5, -1, max(.05, distance - 9. - left_length))
                    pose = lane.transform
                    pose.location.z += .07
                    return pose

                lead = world.spawn_actor(world.get_blueprint_library().find('vehicle.audi.tt'), lead_pose(0.))
                owned.append(('market-lead', lead))
                lead.set_simulate_physics(False)
                if no_lead:
                    lead.set_transform(carla.Transform(carla.Location(x=-600., y=-600., z=230.)))
        nose_m = box.extent.x + box.location.x
        beam_bottom = relative_height
        if props:
            beam_bottom = min(min(p.z for p in a.bounding_box.get_world_vertices(a.get_transform()))
                              for a in props) - placement(14.0, 0, 0).location.z
        result.update(placed_height_m=beam_bottom, roof_height_m=roof_m,
                      min_expected_clearance_m=MARGIN_M, control_speed_m_s=MAX_MPS, lidar_rotation_hz=rotation_hz,
                      ego_actor_id=vehicle.id, lidar_actor_id=lidar_id,
                      used_lidar_data=case != 'unknown', scene='garage' if garage else 'straight')

        window = deque(maxlen=2)
        ramp_window = deque(maxlen=2)
        samples = deque(maxlen=3)
        confirmed = None
        latest = {}
        evidence = None
        stopped_for = 0
        report_rows = []
        completed = False
        pacer = FramePacer(dt, wall_pace)
        parking = DeckParking(road, geometry, box, dt) if automatic and not gate_check else None
        sensor_mode=bool(parking and os.getenv("DECK_MODE","lidar")=="lidar")
        if sensor_mode:
            from lidar_parking_bridge import SensorParking, deck_sensor
            parking=SensorParking(road,geometry,box,dt)
        if parking:
            time_budget_s += 65
        turn_completed = not garage
        highest_grade = 0.0
        gate_events = {}
        gate_clear_s = 0.0
        gate_clear = False
        gate_blocked = 0
        gate_ray_groups = [0, 0, 0, 0]
        ground_loss = 0.0
        closed_photo = False
        last_gate_profile = []
        outdoor_snow = getattr(handoff, 'snow_lidar', None)
        flakes = getattr(handoff, 'falling_snow', None)
        snow_period = max(1, round(.1/dt))
        end_stop_frames = 0
        finish_s = garage_scene.DECK_STOP_S - garage_scene.RAMP_S if automatic else 20.0
        arrived = False
        for step in range(1, round(time_budget_s/dt)+1):
            pacer.wait()
            frame = world.tick(8)
            now = step*dt
            packet = read_measurement(packets, frame, shared=handoff is not None)
            if handoff:
                while not handoff.collisions.empty():
                    hit = handoff.collisions.get_nowait()
                    if hit['actor'] == 'A':
                        result['collisions'].append(hit)
            transform = vehicle.get_transform()
            location = transform.location
            path_s = (location.x - origin.x) * forward[0] + (location.y - origin.y) * forward[1]
            if outdoor_snow is not None:
                # 입구 s=0, 차단봉 s=5.4. 앞범퍼가 입구에 닿으면 실내로 한 번만 전환.
                entrance_gap = gate_x - location.x*gate_forward[0] - location.y*gate_forward[1] - nose_m
                if entrance_gap <= garage_scene.ENTRANCE_GATE_S:
                    outdoor_snow.stats['indoor_s'] = round(handoff.sim_s+now, 3)
                    outdoor_snow = None
                    if monitor:
                        monitor.metadata['scenario']['snow_switch'] = False
                else:
                    if step % snow_period == 0 and outdoor_snow.poll(handoff.sim_s+now):
                        cross_check.scans.clear()
                        if assist is not None:
                            assist.pending.clear()
                    if packet is not None:
                        x,y = location.x,location.y
                        packet.snow_world = outdoor_snow.process(
                            frame, packet.transform, packet.raw_data, (x-45,x+45,y-45,y+45), location.z)
            steering = 0.0
            custom = None
            if assist is not None and not approach.passed:
                gap = location.x - nose_m - approach.stop.x
                shift = assist.step(now,dt,gap,packet,transform)
                # 조향·도로 표시·모니터는 같은 보정 경로를 쓴다. 굽은 구간에는 적용하지 않는다.
                for k in range(route_index,min(route_index+100,approach_count)):
                    pt = guide[k]
                    if pt['x'] - approach.stop.x <= 10:
                        break
                    y = assist.base + shift
                    pt['y'] = y
                    route[k] = (pt['x'],y)
                    if journey is not None:
                        journey.route[k]['y']=y
            if sensor_mode and gate_clear and parking.queue is None and path_s >= garage_scene.DECK_START_S-garage_scene.RAMP_S-1.5:
                parking.queue=deck_sensor(world,owned,vehicle,dt)
                deck_spawn=step
            if sensor_mode and parking.queue is not None and step>deck_spawn:
                deck_packet=read_measurement(parking.queue,frame)
            if parking and gate_clear and ('deck_reached_s' in gate_events or path_s >= garage_scene.DECK_START_S-garage_scene.RAMP_S):
                if sensor_mode:
                    custom=parking.control(deck_packet if step>deck_spawn else None,now)
                    parking.display_and_grade(transform,camera)
                    packet=deck_packet if step>deck_spawn else None
                else:
                    custom = parking.update(transform, packet, vehicle.get_velocity().length(), now)
                    finish_s = parking.stop - garage_scene.RAMP_S
            if custom is not None:
                steering = custom.steer
                view_pose = camera.pose
            elif garage:
                steering, route_index = garage_scene.follow_route(transform, route, route_index, geometry)
                turn_angle = (transform.rotation.yaw-ramp.rotation.yaw+180)%360-180
                turn_completed |= path_s > 0 and abs(turn_angle) < 10
                station = garage_scene.continuous_station(location, route, route_index, approach_count)
                view_pose = camera.update(transform, station)
            else:
                view_pose = fixed_follow(spectator, transform)
            if outdoor_snow and flakes and step % snow_period == 0:
                outdoor_snow.stats['visible_snow_samples'] += flakes.draw(
                    world.debug, view_pose, handoff.sim_s+now, (step//snow_period)%2,
                    lifetime=(2*snow_period+1)*dt)
            if parking and parking.bay:
                parking.draw(world, camera, transform)
                view_pose = camera.pose
            velocity = vehicle.get_velocity()
            speed = math.hypot(velocity.x, velocity.y)
            if automatic:
                nose_distance = gate_x - location.x*gate_forward[0] - location.y*gate_forward[1] - nose_m
                if gate_check != 'closed':
                    barrier.update(client, now, nose_distance, speed)
                if barrier.request_time is not None:
                    gate_events.setdefault('request_s', barrier.request_time)
                if barrier.angle > 0:
                    gate_events.setdefault('lift_s', now)
                if barrier.angle > math.radians(89.8):
                    gate_events.setdefault('fully_raised_s', now)
                gate_packet = None if gate_check == 'blind' and barrier.request_time is not None else packet
                if not gate_clear and gate_packet is not None and 0 < nose_distance < 14:
                    window.append(sensor_points(gate_packet, gate_forward, gate_right))
                    gate_points = [(x, y-gate_y, z) for sweep in window for x,y,z in sweep]
                    sx = gate_packet.transform.location
                    lidar_position = (sx.x*gate_forward[0]+sx.y*gate_forward[1],
                                      sx.x*gate_right[0]+sx.y*gate_right[1]-gate_y, sx.z)
                    gate_blocked, gate_ray_groups = gate_opening(gate_points, lidar_position, gate_x, gate_location.z)
                    if gate_blocked >= 3:
                        gate_events.setdefault('closed_observed_s', now)
                    if step % 2 == 0:
                        open_seen = gate_blocked < 3 and min(gate_ray_groups) >= 2
                        gate_clear_s = gate_clear_s + 2*dt if open_seen else 0.
                    x_ego = location.x*gate_forward[0]+location.y*gate_forward[1]
                    last_gate_profile = [(x-x_ego, z-gate_location.z) for x,_,z in gate_points if x > x_ego]
                    # 차단봉이 차체 높이를 벗어나도 회전 중일 수 있어 1초 연속 관측한다.
                    if (nose_distance < 3.45 and gate_clear_s >= 1.-1e-9 and
                            'closed_observed_s' in gate_events):
                        gate_clear = True
                        gate_events['lidar_clear_s'] = now
                elif not gate_clear and gate_packet is None:
                    window.clear()
                    gate_clear_s = 0.0
                    gate_blocked = 0
                    gate_ray_groups = [0, 0, 0, 0]
                    last_gate_profile = []
            if automatic and gate_clear and not gate_events.get('crossed_s'):
                front_axis = location.x*gate_forward[0] + location.y*gate_forward[1] + nose_m
                if front_axis > gate_x:
                    gate_events['crossed_s'] = now
            if automatic:
                ground_loss = max(ground_loss, gate_location.z-location.z)
                if gate_clear and path_s >= garage_scene.DECK_START_S-garage_scene.RAMP_S:
                    gate_events.setdefault('deck_reached_s', now)
            if automatic:
                if turn_completed and packet is not None:
                    ramp_window.append(sensor_points(packet, forward, right))
                ramp_points = [point for sweep in ramp_window for point in sweep]
            elif packet is None or case == 'unknown' or not turn_completed:
                window.clear()
                ramp_points = [point for sweep in window for point in sweep]
            else:
                window.append(sensor_points(packet, forward, right))
                ramp_points = [point for sweep in window for point in sweep]
            anchor_x = location.x * forward[0] + location.y * forward[1]
            anchor_y = location.x * right[0] + location.y * right[1]
            points = [(x-anchor_x, y-anchor_y, z) for x,y,z in ramp_points]
            sensor_z = packet.transform.location.z if handoff and packet is not None else location.z + LIDAR_Z_M
            observation = observe(points, sensor_z, nose_m, box.extent.y + 0.08, inclined=garage)
            highest_grade = max(highest_grade, abs(observation.road_grade))
            near = observation.beam_distance is not None and observation.beam_distance <= 10.0
            if near and step % 2 == 0 and not automatic:
                height = observation.beam_z - observation.road_z
                samples.append((height, path_s + observation.beam_distance))
                if len(samples) == samples.maxlen:
                    heights, distances = zip(*samples)
                    if max(heights)-min(heights) <= 0.16 and max(distances)-min(distances) <= 0.55:
                        estimate = median(heights)
                        decision = 'pass' if estimate - roof_m >= MARGIN_M else 'stop'
                        # A newer low estimate can revoke clearance on the approach.
                        if confirmed is None or decision == 'stop' or confirmed[0] == 'pass':
                            confirmed = (decision, estimate, median(distances))
            elif not near:
                samples.clear()

            # The inspection line belongs to the route. It is the last place an
            # unconfirmed vehicle may approach even if sensor returns are missing.
            stop_line = 7.7
            command = confirmed[0] if confirmed else 'measuring'
            if command == 'stop':
                stop_line = min(stop_line, confirmed[2] - nose_m - 1.75)
            must_stop = command != 'pass' and path_s >= stop_line
            if automatic:
                command = 'pass' if gate_clear else ('stop' if nose_distance <= 3.0 else 'measuring')
                must_stop = command == 'stop'
                if must_stop and speed < .09:
                    gate_events.setdefault('vehicle_stopped_s', now)
                    if hold_final and not closed_photo:
                        garage_scene.mark_entrance(world, entry_placement)
                        market.mark(world, entry_placement)
                        barrier.draw()
                        closed_photo = capture_scene(world, owned, spectator, output/'entry-closed.png')
                if parking and parking.phase in ('parked','no-space','lost'):
                    must_stop = True
                    end_stop_frames = end_stop_frames+1 if speed < .08 else 0
            speed_limit = 2.65 if garage and not turn_completed else MAX_MPS
            if approach:
                # 서쪽 직선에서 순항하고, 입구 전에는 봉 앞에서 멈출 수 있도록 감속한다.
                if nose_distance > 12.:
                    entry_speed = 3.55 if approach.passed else 2.65
                    speed_limit = min(handoff.cruise_m_s, math.sqrt(entry_speed**2 + 2*1.9*(nose_distance-12.)))
                if approach.passed and not turn_completed:
                    # 입구 직선에서만 속도를 올리고, 차단봉 앞과 실내 곡선은 원래 속도로 돌아온다.
                    if gate_clear:
                        blend = max(0., min(1., (17.-station)/5.))
                    else:
                        blend = max(0., min(1., (nose_distance-6.)/4.))
                    speed_limit = max(speed_limit, 2.65 + .9*blend*blend*(3.-2.*blend))
                signal_gap = location.x - nose_m - approach.stop.x
                if lead_departure is not None and now - lead_departure < 5.6:
                    elapsed = now - lead_departure
                    travel = min(8*elapsed - 5, 39.) if elapsed >= 1.25 else 3.2*elapsed**2
                    lead.set_transform(lead_pose(travel))
                if cross_start is None and signal_gap < 10.:
                    cross_start = now
                if traffic is None and cross_start is not None and cross_delay <= now-cross_start < 9.+cross_delay:
                    cross_car.set_transform(cross_pose(min(52., .1+6.2*(now-cross_start-cross_delay))))
                if traffic is not None:
                    traffic.step(now, signal_cycle.stage)
                    if turn_completed or ('crossed' in approach.events and now - approach.events['crossed'] > 12.):
                        traffic.stop_updates()
                if cross_track is not None and not cross_track.cleared and signal_gap <= 30:
                    cross_track.feed(now, packet, location.z, transform, box)
                if not approach.passed:
                    if cross_start is not None and now - cross_start >= (traffic.cross_green_s if traffic else 4.4):
                        cross_clear = traffic is None or traffic.clear_for_ego_green()
                        signal_cycle.update(now, dict(pose=dict(x=location.x, y=location.y), speed=speed),
                                            [(location.x - nose_m, location.y)], cross_clear=cross_clear)
                    if (lead_departure is None and signal_cycle.stage == 'EGO_GREEN' and not no_lead
                            and (not cross_delay or now-cross_start > cross_delay+4.5)
                            and (traffic is None or traffic.lead_clear(now))):
                        lead_departure = now
                    if cross_track is None and signal_gap<=30 and step%3==0:
                        cross_check.update(now,packet,location.z)
                    speed_limit = approach.limit(now, frame, dt, signal_gap, speed, speed_limit,
                                                 cross_hold=cross_check.hold(now))
                    if speed_limit == 0.:
                        command = 'signal-stop'
                        must_stop = True
                if cross_track is not None and approach.committed and not cross_track.cleared:
                    # 출발 허용 뒤: 교차로에 들어서기 전(앞범퍼가 yield_x 전)이면 교차 차량에 양보해 멈춘다.
                    room = (location.x - nose_m) - cross_track.yield_x
                    if room < -.3:
                        cross_track.cleared = True
                        cross_track.stats['cleared_s'] = round(now, 3)
                    elif cross_track.hold(now):
                        limit = math.sqrt(2*2.5*max(0., room - .2))
                        if speed*speed/(2*4.5) < room + .2:
                            if 'yield' not in cross_track.stats:
                                cross_track.stats['yield'] = []
                            if not cross_track.stats['yield'] or now - cross_track.stats['yield'][-1][1] > .2:
                                cross_track.stats['yield'].append([round(now, 3), round(now, 3), round(room, 2),
                                                                   cross_track.hold_reason])
                                print(f'{now:.2f}초: 교차 차량 양보 정지 · {cross_track.hold_reason}', flush=True)
                            cross_track.stats['yield'][-1][1] = round(now, 3)
                            speed_limit = min(speed_limit, limit)
                            if speed_limit < .05:
                                command = 'cross-yield'
                                must_stop = True
            if (automatic and garage and gate_clear and not must_stop and custom is None
                    and 19. <= station < garage_scene.DECK_START_S and (not approach or approach.passed)):
                speed_limit = ramp_target(station)
            if must_stop:
                control = carla.VehicleControl(steer=steering, brake=0.62)
            else:
                if automatic and gate_clear and finish_s-path_s < 2.5:
                    speed_limit = min(speed_limit, max(.42, .65*(finish_s-path_s)))
                error = speed_limit - speed
                throttle_limit = .57 if approach and speed_limit > 3.5 else .38
                control = carla.VehicleControl(steer=steering, throttle=max(0.0, min(throttle_limit, error * 0.36)),
                                               brake=min(0.34, max(0.0, -error * 0.42)))
            if custom is not None:
                control = custom
                command = parking.phase
            if preview and custom is None and now-preview.last_draw_at+1e-8>=.15:
                preview.last_draw_at=now
                limit=None
                if parking and parking.bay:
                    # 주차 준비 정지 때 앞 범퍼가 닿을 곳까지만 표시한다.
                    limit=approach_count-1+round((parking.stop+nose_m)/garage_scene.ROUTE_STEP_M)
                guide_segments=preview.draw_route(guide,route_index,dict(x=location.x,y=location.y),
                    'stop' if must_stop or (not approach.passed and signal_gap<9 and not approach.allowed)
                    else 'drive',limit=limit)
            vehicle.apply_control(control)
            if must_stop and speed < 0.08:
                stopped_for += 1
            else:
                stopped_for = 0

            estimate = confirmed[1] if confirmed else None
            current_height = (observation.beam_z - observation.road_z
                              if observation.beam_z is not None else None)
            record = dict(time_s=round(now, 3), frame=frame, path_m=round(path_s, 3), speed_m_s=round(speed, 3),
                          clearance_m=round(estimate - roof_m, 3) if estimate is not None else None,
                          detected_height_m=round(current_height, 3) if current_height is not None else None,
                          confirmed_height_m=round(estimate, 3) if estimate is not None else None,
                          beam_distance_m=round(observation.beam_distance, 3) if observation.beam_distance is not None else None,
                          return_points=observation.beam_points, decision=command, brake=control.brake,
                          road_grade_pct=round(100*observation.road_grade, 2), turn_completed=turn_completed,
                          ego_x=round(location.x, 3), ego_y=round(location.y, 3), ego_z=round(location.z, 3),
                          yaw_deg=round(transform.rotation.yaw, 2), steer=round(steering, 3),
                          camera_x=round(view_pose.location.x, 4), camera_y=round(view_pose.location.y, 4),
                          camera_z=round(view_pose.location.z, 4))
            if automatic:
                record.update(gate_events=dict(gate_events), gate_angle_deg=round(math.degrees(barrier.angle), 1),
                              gate_blocking_points=gate_blocked, gate_ray_groups=gate_ray_groups,
                              gate_stage=('deck' if 'deck_reached_s' in gate_events
                                          else 'downhill' if turn_completed else 'entry' if gate_clear
                                          else 'confirm' if barrier.angle > 0 else 'waiting' if must_stop else 'approach'))
            if automatic:
                record['target_m_s'] = 0. if must_stop else round(speed_limit, 3)
            if approach:
                record.update(approach.record(signal_gap))
                record.update(guide_segments=guide_segments if custom is None else 0,
                              lane_source=assist.kind if assist else 'map',
                              lane_shift_m=round(assist.shift,4) if assist else 0.)
            if parking:
                record.update(parking_phase=parking.phase if 'deck_reached_s' in gate_events else '',
                              bay_s=parking.bay, reverse=control.reverse)
            if automatic:
                record['gate_gap_m'] = round(nose_distance,3)
            if journey and (step%3==0 or step==1 or (parking and parking.phase=='parked')):
                journey.send(record, packet, parking, route_index, control,
                             'green' if signal_cycle.stage=='EGO_GREEN' else 'red',
                             snow=outdoor_snow)
            report_rows.append(record)
            if traffic is not None and not traffic.finished:
                traffic.log(now, frame, record, cross_check=cross_check, approach=approach, ego=vehicle,
                            lead=lead, stage=signal_cycle.stage)
            if step % 3 == 0 or not latest:
                profile = last_gate_profile if automatic and not turn_completed else observation.profile
                stride = max(1, math.ceil(len(profile) / 850))
                latest = dict(record, roof_height_m=round(roof_m, 3), margin_m=MARGIN_M,
                              placed_height_m=round(beam_bottom, 3), points=[(round(x, 3), round(z, 3)) for x,z in profile[::stride]],
                              mode=case, scene=result['scene'])
                if near and confirmed and (evidence is None or
                        observation.beam_points > evidence['return_points']):
                    evidence = latest
                publish(live=latest)
                if automatic:
                    barrier.draw()
                else:
                    draw_barrier(world, placement, relative_height, command)
            if garage and step % 5 == 0 and station >= 0:
                garage_scene.mark_garage(world, placement)
            if garage and step % 7 == 0 and not turn_completed:
                garage_scene.mark_entrance(world, entry_placement)
            if garage and not turn_completed:
                market.repaint(world, signs[step % cycle::cycle])
            if gate_check and not gate_clear and stopped_for*dt >= GATE_CHECK_WAIT_S:
                completed = True
                break
            if (os.environ.get('MARKET_STOP_AFTER_GATE') == '1' and gate_events.get('crossed_s') is not None
                    and now - gate_events['crossed_s'] > 1.):
                completed = True   # 12/16 선택 옵션: 차단봉 통과 1초 뒤 끝냄(주차 생략)
                break
            arrived = end_stop_frames >= 5 if automatic else path_s > finish_s
            if result['collisions'] or arrived or (stopped_for >= 8 and not automatic):
                completed = True
                break
        if journey:
            result['traffic_flow_evaluation'] = journey.score
        result['tick_spacing'] = pacer.report()

        final = 'collision' if result['collisions'] else 'timeout'
        if not result['collisions'] and completed:
            final = 'pass' if arrived else ('stop' if confirmed else 'unknown-stop')
        if automatic and final == 'pass':
            entered_in_sequence = (gate_events.get('closed_observed_s', math.inf) <
                                   gate_events.get('vehicle_stopped_s', math.inf) <
                                   gate_events.get('lift_s', math.inf) <
                                   gate_events.get('fully_raised_s', math.inf) <=
                                   gate_events.get('lidar_clear_s', math.inf) <
                                   gate_events.get('crossed_s', math.inf) <
                                   gate_events.get('deck_reached_s', math.inf) < now and
                                   ground_loss > 1.5 and speed < .08)
            final = 'entry' if entered_in_sequence else 'entry-unverified'
        if gate_check and final == 'unknown-stop':
            observed_closed = 'closed_observed_s' in gate_events
            barrier_matches = (barrier.angle == 0 if gate_check == 'closed'
                               else 'fully_raised_s' in gate_events)
            if (observed_closed and barrier_matches and not gate_clear and
                    stopped_for*dt >= GATE_CHECK_WAIT_S and nose_distance > 0):
                final = 'gate-wait'
        if automatic:
            result.update(gate_events=gate_events, gate_opening_verified=gate_clear,
                          descended_m=round(ground_loss, 3), entry_preview_saved=closed_photo)
        if gate_check:
            result.update(gate_check=gate_check, waiting_s=round(stopped_for*dt, 2),
                          distance_before_gate_m=round(nose_distance, 2),
                          final_gate_angle_deg=round(math.degrees(barrier.angle), 1))
        result.update(status=final, frames=len(report_rows), duration_s=round(now, 3), final_speed_m_s=speed,
                      bumper_to_beam_m=round(14.0-CUBE_M/2-path_s-nose_m, 3) if final.endswith('stop') else None,
                      estimated_height_m=round(confirmed[1], 3) if confirmed else None,
                      estimated_clearance_m=round(confirmed[1]-roof_m, 3) if confirmed else None,
                      verified=(final == expected and not result['collisions'] and
                                (gate_check is not None or turn_completed)),
                      turn_completed=turn_completed, max_measured_grade_pct=round(highest_grade*100, 2))
        if parking:
            result['parking'] = parking.report()
            result['verified'] &= result['parking']['verified']
            if final == 'entry' and not result['verified']:
                result['status'] = parking.phase if parking.phase=='no-space' else 'parking-unverified'
        if approach:
            result['market_signal'] = approach.report()
            result['market_signal']['cross_observations'] = cross_check.observed
            if cross_track is not None:
                result['market_signal']['cross_tracker'] = cross_track.report()
                cross_track.close()
            result['lane_assist'] = dict(active_frames=assist.active,peak_m=round(assist.peak,4)) if assist else None
            result['market_signal']['cycle_for_evaluation'] = signal_cycle.events
            result['verified'] &= result['market_signal']['verified']
            if traffic is not None:
                lamp = signal_cycle.lights['91001'].get_light_boxes()[0].location
                result['market_traffic'] = traffic.summary(
                    vehicle, dict(x=round(lamp.x-.27, 3), y=round(lamp.y, 3), z=round(lamp.z, 3),
                                  note='install_backplate 와 같은 위치(등기구 x-0.27 m). 평가 전용'))
            if approach.reader:
                approach.reader.save_evidence()
        if confirmed:
            result['absolute_height_error_m'] = round(abs(confirmed[1]-beam_bottom), 3)
            result['verified'] &= result['absolute_height_error_m'] <= 0.15
        with (output / 'frames.csv').open('w', encoding='utf-8', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=report_rows[0])
            writer.writeheader()
            writer.writerows(report_rows)
        result['profile'] = evidence or latest
        publish(live=latest)
        if hold_final:
            vehicle.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
            if garage:
                garage_scene.mark_garage(world, placement)
                if automatic:
                    barrier.draw()
                else:
                    draw_barrier(world, placement, relative_height, command)
                result['scene_preview_saved'] = capture_scene(world, owned, spectator, output/'scene.png')
                if final == 'entry':
                    view = garage_scene.road_transform(road, 16.7, 0, 2.30)
                    view.rotation.pitch = -8
                    result['ramp_preview_saved'] = capture_scene(world, owned, spectator, output/'ramp-entry.png', view)
            print(f'화면 확인을 위해 마지막 장면을 {hold_final}초 유지합니다.', flush=True)
            deadline = time.monotonic() + hold_final
            while time.monotonic() < deadline:
                if automatic:
                    barrier.draw()
                    garage_scene.mark_entrance(world, entry_placement)
                else:
                    draw_barrier(world, placement, relative_height, command)
                if garage:
                    garage_scene.mark_garage(world, placement)
                for _ in range(3):
                    frame = world.tick(8)
                    read_measurement(packets, frame, shared=handoff is not None)
                time.sleep(.13)
        elif wall_pace:
            time.sleep(1.7)
    finally:
        if traffic is not None:
            traffic.close()
        try:
            try:
                if signal_cycle is not None:
                    signal_cycle.restore()
            finally:
                cleanup_owned(client, world, owned, original, output / 'cleanup.json')
            result['actors_restored'] = {actor.id for actor in world.get_actors()} == original_ids
            result['verified'] = result.get('verified', False) and result['actors_restored']
        finally:
            spectator.set_transform(old_camera)
            write_json(output / 'summary.json', result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('both', *CASES), default='both')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--garage', action='store_true', help='좌회전 뒤 내리막 주차장 맵 실행')
    parser.add_argument('--fast', action='store_true', help='검증용으로 실시간 대기 생략')
    parser.add_argument('--hold-final', type=int, choices=range(0, 181), default=0, metavar='초')
    parser.add_argument('--gate-check', choices=('closed', 'blind'),
                        help='자동 차단봉에서 봉 미개방 또는 개방 중 LiDAR 입력 유실 확인')
    args = parser.parse_args()
    if args.gate_check and args.mode != 'auto':
        parser.error('--gate-check는 자동 차단봉 시연 전용입니다.')
    if args.mode == 'auto':
        args.garage = True
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(10)
    world = client.get_world()
    if world.get_settings().synchronous_mode or any(
        a.type_id.startswith(('vehicle.', 'walker.', 'sensor.')) for a in world.get_actors()
    ):
        raise RuntimeError('진행 중인 CARLA 주행을 종료한 뒤 실행하세요.')
    args.output.mkdir(parents=True, exist_ok=False)
    if args.garage:
        world = garage_scene.load_garage(client, world, args.output)
    live_path = HERE / 'results/live-monitor/clearance.json'
    live_path.parent.mkdir(parents=True, exist_ok=True)
    state = dict(run=args.output.name, live=None, cases={}, finished=False)
    def publish(**changes):
        state.update(changes)
        write_json(live_path, state)
    publish()
    modes = ('high', 'low') if args.mode == 'both' else (args.mode,)
    try:
        for mode in modes:
            hold_final = args.hold_final if mode == modes[-1] else 0
            result = run_case(client, world, args.output, mode, not args.fast, publish,
                              args.garage, hold_final, args.gate_check)
            state['cases'][mode] = result
            publish()
            print(json.dumps({k: v for k, v in result.items() if k != 'profile'}, ensure_ascii=False), flush=True)
    finally:
        publish(finished=True)
        write_json(args.output / 'comparison.json', state)
    return 0 if all(case['verified'] for case in state['cases'].values()) else 1


if __name__ == '__main__':
    raise SystemExit(main())
