"""용암 교차로에서 배경 차량과 보행자 사이의 LiDAR 좌회전 부분 시연."""
import argparse
from bisect import bisect_left
from collections import deque
import csv
import gc
from itertools import combinations
import json
import math
import os
from pathlib import Path
from queue import SimpleQueue
import random
import select
from statistics import median
import sys
import time

import carla

from carla_trial_cleanup import cleanup_owned
from collect_busy_overtake_runs import collect
from flow_lanes import FlowLanes, LaneFollow, LaneTruth, offset_route, retarget
from paint_lanes import PaintLaneDetector, PaintReflectivity, paint_override
from tracking_eval import TrackingRecorder
from static_gate import RobustLidar
from yongam_side_entry import BlindEdge, entering_ids
from minimal_drive_stop import pose
from route_obstacle_guard import CrosswalkApproach, RouteObstacleGuard
from fusion_observation import FusionObservation
from t_junction_fixture import polygon_distance
from t_junction_passage_test import steering_geometry
from turn_route_follower import RouteFollower
from yongam_flow_guard import conflict_window
from yongam_follow_camera import fixed_follow, FramePacer
from yongam_lidar_follow import WestLidar, world_points
from yongam_north_occlusion import NorthOcclusion
from yongam_north_occlusion_trial import MAP, PROBES, body, spawn
from yongam_road_occupancy import RoadOccupancy
from yongam_route_preview import RoutePreview
from yongam_routes import build_route, paved_contains_for_overtaker, road_contains, straight_lane_axis
from yongam_snow_lidar_trial import ATTENUATION, DEMO_FRACTION
from yongam_snow_scene import FallingSnow, SnowLidar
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


def overtake_position(y, pass_x=-1.65, start_y=OVERTAKE_START_Y):
    y = max(-28., y)
    entering = y >= 10.
    progress = min(1., max(0., ((start_y if entering else 6.5)-y)/OVERTAKE_SHIFT_LENGTH_M))
    blend = progress**2*(3.-2.*progress)
    start_x, end_x = (1.65, pass_x) if entering else (pass_x, 1.65)
    x = start_x + (end_x - start_x)*blend
    dx_per_m = (end_x - start_x)*6.*progress*(1.-progress)/OVERTAKE_SHIFT_LENGTH_M
    return carla.Transform(carla.Location(x, y, .22),
                           carla.Rotation(yaw=math.degrees(math.atan2(-1., dx_per_m))))


def overtake_block_reason(ego, bike, first_crosswalk_completed, start_y=OVERTAKE_START_Y, minimum_ego_y=None):
    if not first_crosswalk_completed:
        return '첫 보행자가 아직 횡단 중입니다'
    state = pose(ego.get_transform())
    ego_rear_y = max(y for _, y in body(ego, state))
    shift_end_y = start_y - OVERTAKE_SHIFT_LENGTH_M
    bike_front_reach = bike.bounding_box.extent.x + abs(bike.bounding_box.location.x)
    if shift_end_y - bike_front_reach - ego_rear_y < .5:
        return '오토바이가 옆으로 빠질 공간이 아직 부족합니다'
    if minimum_ego_y is not None and state['y'] < minimum_ego_y:
        return '추월 요청 구간을 지났습니다'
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


TRUCK_MODELS = ('vehicle.carlamotors.european_hgv', 'vehicle.carlamotors.carlacola',
                'vehicle.mitsubishi.fusorosa', 'vehicle.tesla.cybertruck')


def truck_blueprint(world):
    lib = world.get_blueprint_library()
    for name in TRUCK_MODELS:
        if lib.filter(name):
            return name
    raise RuntimeError('트럭 차량 모델을 찾지 못했습니다')


def lane_height_table(road_map, y0=-110., y1=60., step=.5):
    """남북 차로 높이(y → z). 북쪽 도로는 내리막이라 지도에서 읽는다(차량이 땅속에 묻히지 않게)."""
    ys, zs, z = [], [], 0.
    k = 0
    while y0 + k * step <= y1 + 1e-9:
        y = y0 + k * step
        w = None
        if y < -10.6:
            w = road_map.get_waypoint_xodr(3, 1, -y - 10.6)
        elif y > 10.6:
            w = road_map.get_waypoint_xodr(1, -1, y - 10.6)
        else:
            z = 0.
        if w is not None:
            z = w.transform.location.z
        ys.append(y)
        zs.append(z)
        k += 1

    def lane_z(y):
        if y <= ys[0]:
            return zs[0]
        if y >= ys[-1]:
            return zs[-1]
        i = int((y - y0) // step)
        f = (y - ys[i]) / step
        return zs[i] + (zs[i + 1] - zs[i]) * f
    return lane_z


def actor_transform(actor, x, y, yaw, lane_z):
    """차체 중심 (x, y)·방향 yaw 에 놓을 actor 위치. 차로 높이와 오르막·내리막 기울기를 반영한다."""
    box = actor.bounding_box
    r = math.radians(yaw)
    fx, fy, rx, ry = math.cos(r), math.sin(r), -math.sin(r), math.cos(r)
    ox = x - (box.location.x * fx + box.location.y * rx)
    oy = y - (box.location.x * fy + box.location.y * ry)
    pitch = math.degrees(math.atan2(lane_z(oy + .5 * fy) - lane_z(oy - .5 * fy), 1.))
    return carla.Transform(carla.Location(ox, oy, lane_z(oy) + .05), carla.Rotation(pitch=pitch, yaw=yaw))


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


def latest_lane_memory(results):
    """흔적 기억으로 쓸 가장 최근의 맑은 날 demo-lanes 완료 회차."""
    for source in sorted(results.glob('demo-lanes-2*/flow-lanes-input.jsonl'), key=lambda p: p.stat().st_mtime, reverse=True):
        try:
            summary = json.loads((source.parent / 'summary.json').read_text(encoding='utf-8'))
        except (OSError, ValueError):
            continue
        if summary.get('outcome') == 'completed' and 'snow' not in summary:
            return source.parent
    return None


def nearby_tracks(tracks, polygon, radius):
    """평가용 다각형 거리 계산 전에 축별로 이미 먼 후보를 제외한다."""
    xs, ys = zip(*polygon)
    left, right = min(xs)-radius, max(xs)+radius
    low, high = min(ys)-radius, max(ys)+radius
    for track in tracks:
        if not track['observed']:
            continue
        lo, hi = track['lo'], track['hi']
        if hi[0] >= left and lo[0] <= right and hi[1] >= low and lo[1] <= high:
            yield track


def run(out, *, add_west_traffic=False, motorcycle=False, rolling=False, enter_overtake=False,
        overtake_seed=None, snow_mode=None, snow_seed=72, manual_crosswalk=False, truck_occlusion=False,
        lidar_channels=None, lidar_pps=None, flow_lanes=False,
        lane_follow=False, map_offset=0., lane_memory=None, paint_lanes=False, record_tracking=False, robust_tracking=False,
        ego_speed=None, truck_turn=False, west_walker=False, bike_now=False, overtake_kmh=None,
        record_space=False, forward_guard=False, road_occupancy=False, presentation_tuning=False,
        bike_close_start=False, simulation_hz=30, continue_to_parking=False,
        lidar_hz=None, tracker_update_s=None, tracker_window_s=None, tracker_along_gate_speed=None,
        rear_follow_filter=False, rear_bike=False, contact_stop_only=False, tracker_along_guard=False, front_lidar=None, fast_horizon=False, clear_through_option=False,
        yield_planner_option=False):
    # ego_speed: 자율차 최고 목표 속도(m/s). 없으면 기존 값(눈 2.6, 맑음 3.5).
    # truck_turn: 맞은편 트럭이 오토바이를 보내고 우리 차가 지나간 뒤 서쪽 도로(바깥 차로)로 우회전. 트럭 장면 전용.
    # west_walker: 수동 보행자를 횡단보도 대신 서쪽 도로 정차 밴 앞 사각지대에 둠(yongam_west_walker). 보행자 창 장면 전용.
    # bike_now: 트럭 뒤 오토바이가 Space 순간 바로 최대 가속으로 출발(우리 차 시각에 맞추지 않음). 트럭 장면 전용.
    # overtake_kmh: 우리 뒤 추월 오토바이 최고 속도(기본 62 km/h).
    if (truck_turn or bike_now) and not truck_occlusion:
        raise ValueError('트럭 우회전·Space 즉시 출발은 트럭 뒤 오토바이 장면(--truck-occlusion)에서만 씁니다')
    if bike_close_start and not bike_now:
        raise ValueError('가까운 오토바이 출발 위치는 Space 출발 장면에서만 씁니다')
    if simulation_hz not in (20, 30) or (simulation_hz != 30 and not truck_occlusion):
        raise ValueError('20 Hz 시뮬레이션은 트럭 뒤 오토바이 장면에서 지원합니다')
    dt = 1 / simulation_hz
    # 12/14 F4 비교용 옵션(모두 기본 None = 12/13과 동일): lidar_hz=LiDAR 회전 속도, tracker_update_s=추적 결과 갱신 최소 간격,
    # tracker_window_s=추적에 합치는 스캔 시간 폭.
    if lidar_hz is not None and not 1 <= lidar_hz <= simulation_hz:
        raise ValueError('LiDAR Hz는 1 이상, 시뮬레이션 Hz 이하로 지정하세요(한 틱에 한 바퀴보다 많이 돌 수 없음)')
    if tracker_update_s is not None and not .01 <= tracker_update_s <= .3:
        raise ValueError('추적 갱신 간격은 0.01~0.3초로 지정하세요')
    if tracker_along_gate_speed is not None and not 5. <= tracker_along_gate_speed <= 60.:
        raise ValueError('도로 방향 연결 기준 속도는 5~60 m/s로 지정하세요')
    if tracker_window_s is not None and not .03 <= tracker_window_s <= .4:
        raise ValueError('추적 스캔 시간 폭은 0.03~0.4초로 지정하세요')
    if west_walker and not manual_crosswalk:
        raise ValueError('서쪽 도로 보행자는 보행자 창 장면(--manual-crosswalk)에서만 씁니다')
    if continue_to_parking and not (truck_occlusion and west_walker):
        raise ValueError('주차장 연결은 맞은편 트럭과 서쪽 도로 보행자 장면에서 사용합니다')
    if (record_space or forward_guard) and not west_walker:
        raise ValueError('공간 기록과 전방 관측 확인은 서쪽 밴 시연에서 지원합니다')
    if ego_speed is not None and not 1. <= ego_speed <= 8.:
        raise ValueError('자율차 속도는 1~8 m/s 범위로 지정하세요')
    if overtake_kmh is not None and not 40. <= overtake_kmh <= 90.:
        raise ValueError('추월 오토바이 속도는 40~90 km/h 범위로 지정하세요')
    if rear_bike and not (truck_occlusion and enter_overtake):
        raise ValueError('우리 뒤 오토바이 추가(--rear-bike)는 맞은편 트럭 장면에서만 씁니다')
    release_s = None
    rear_release_s = None              # 12/15 통합장면: 우리 뒤 오토바이 출발 시각(두 번째 Space)
    rear_moto = None
    recorder = None
    observation = None
    paint_model = detector = None
    paint_errors = []
    lanes = lane_truth = keeper = None
    lane_seen = None
    lane_evaluation, lane_evaluated_at = None, -math.inf
    lane_alerts = {}
    keeper_planned = None
    drive_errors = []
    drive_test = flow_lanes and (lane_follow or map_offset != 0.)
    pending_launch_frame = None
    if enter_overtake:
        from yongam_manual_moto import dist_profile

        motorcycle = True
        launch_y = 34. if manual_crosswalk else OVERTAKE_START_Y
        initial_speed, target_speed = 52. / 3.6, (overtake_kmh or 62.) / 3.6
        if overtake_seed is None:
            overtake_seed = random.SystemRandom().getrandbits(32)
        target_gap = random.Random(overtake_seed).uniform(*PASS_GAP_RANGE_M)
        pass_x = -1.65
        along_y = None
        if overtake_kmh is not None:
            # --overtake-kmh(12월 4일 demo-rear-bike): 최고 속도를 실제 이동 속도로 지킴. 옆으로 빠지는·돌아오는 구간도
            # 경로 길이로 따져 y 를 찾는다(기존 방식은 y 방향 진행만 세서 차로를 바꾸는 동안 실제 속도가 15% 안팎 빠름).
            # 기존 장면(demo-busy-enter·demo-busy-snow, 62 km/h)은 그대로 둔다.
            ys = [launch_y - .05 * k for k in range(int((launch_y + 28.) / .05) + 1)]
            arc = [0.]
            for y0, y1 in zip(ys, ys[1:]):
                p0 = overtake_position(y0, pass_x, start_y=launch_y).location
                p1 = overtake_position(y1, pass_x, start_y=launch_y).location
                arc.append(arc[-1] + math.hypot(p1.x - p0.x, p1.y - p0.y))

            def along_y(d):
                if d >= arc[-1]:
                    return ys[-1]
                i = max(1, bisect_left(arc, d))
                u = (d - arc[i - 1]) / (arc[i] - arc[i - 1]) if arc[i] > arc[i - 1] else 0.
                return ys[i - 1] + u * (ys[i] - ys[i - 1])

        def path_after_release(elapsed):
            d = dist_profile(elapsed, initial_speed, target_speed, 7.)
            y = launch_y - d if along_y is None else along_y(d)
            return overtake_position(y, pass_x, start_y=launch_y)

        def bike_path(now):
            return path_after_release(0. if release_s is None else now - release_s)
        rear_path_after_release = path_after_release
    else:
        bike_path = overtake_pose
    truck_scene = None
    if truck_occlusion:
        if not manual_crosswalk:
            raise ValueError('트럭 뒤 오토바이 장면은 수동 횡단(보행자 창)과 함께만 씁니다')
        # 맞은편 트럭 뒤 오토바이(트럭 시험 스크립트 경로 필요: run_demo.sh 가 PYTHONPATH 에 넣음)
        from yongam_truck_cross import TruckBikeScene, TruckTurn, center_line_s, route_arc, route_position, truck_step
    if west_walker:
        import yongam_west_walker as ww
    turn = None                       # 트럭 우회전(truck_turn)
    truck_frames = []                 # 트럭 우회전 기록(truck_motion.csv)
    crossing = crossing_index = None  # 수동 보행자(W1): 횡단보도 옆, west_walker 면 서쪽 도로 정차 밴 앞 사각지대
    van = west_eval = None            # 서쪽 도로 정차 밴과 보행자 평가(west_walker)
    client = carla.Client('localhost', 2000)
    client.set_timeout(15)
    world = client.get_world()
    original = world.get_settings()
    if original.synchronous_mode or any(a.type_id.startswith(('vehicle.', 'walker.', 'sensor.')) for a in world.get_actors()):
        raise RuntimeError('다른 시연이 진행 중입니다')
    if not continue_to_parking and world.get_map().to_opendrive() != MAP.read_text():
        raise RuntimeError('용암 맵을 먼저 준비하세요')
    out.mkdir(parents=True)
    if continue_to_parking:
        from yongam_parking_gate_scene import load_garage
        world = load_garage(client, world, out)
        original = world.get_settings()
    road_map = world.get_map()
    if record_tracking:
        recorder = TrackingRecorder(out)   # 평가 전용 기록
    owned, other, movers, walkers = [], [], [], []
    scans, hits = SimpleQueue(), SimpleQueue()
    front_scans, front_lidar_actor, front_snow, front_pending = SimpleQueue(), None, None, None
    front_profile = dict(packets=0, wait_ms=0., process_ms=0., points=0)   # 12/15 전방 LiDAR 처리 시간 기록
    front_fast = None
    # 12/15 GC 기록: auto = 틱 처리 중 저절로 돈 수집, idle = 틱 사이 남는 시간에 돌린 수집
    gc_stats = dict(idle_mode=False, auto=0, auto_ms=0., auto_max_ms=0., idle=0, idle_ms=0., idle_max_ms=0., idle_skipped=0)
    gc_busy = [0., False, 0.]   # [이번 틱 자동 GC ms, 쉬는 시간 수집 중인지, 수집 시작 시각]

    def gc_watch(phase, info):
        if phase == 'start':
            gc_busy[2] = time.perf_counter()
            return
        ms = (time.perf_counter() - gc_busy[2]) * 1000
        kind = 'idle' if gc_busy[1] else 'auto'
        gc_stats[kind] += 1
        gc_stats[kind + '_ms'] += ms
        gc_stats[kind + '_max_ms'] = max(gc_stats[kind + '_max_ms'], ms)
        if not gc_busy[1]:
            gc_busy[0] += ms
    monitor = None
    walker_ui = None
    walker_frames = []
    extra = 3 if add_west_traffic else 0
    moving_cars = 0 if manual_crosswalk else 5
    point_support = snow_mode is not None or manual_crosswalk
    result = dict(cpu_pinning=dict(CPU_PINNING) or None,
                  robust_tracking=robust_tracking, outcome='error', collisions=[], events=[], min_body_gap_m=None,
                  minimum_background_gap_m=None, cars=moving_cars+extra+3, moving_cars=moving_cars+extra,
                  pedestrians=4, west_traffic=extra, west_vehicle_risk={},
                  first_crosswalk_completed_s=None,
                  motorcycle=int(motorcycle), rolling_approach=rolling, enter_overtake=enter_overtake,
                  motorcycle_risk=None, motorcycle_observed=None, motorcycle_peak_kmh=None,
                  motorcycle_outside_road_frames=0, motorcycle_launch_s=None, north_clear_s=None)
    if enter_overtake:
        result.update(enter_s=None, launch_requests=[], planned_launch_s=None,
                      input_source='pedestrian_window' if manual_crosswalk else 'terminal' if sys.stdin.isatty() else 'redirected',
                      motorcycle_pass_seed=overtake_seed, motorcycle_target_gap_m=target_gap,
                      motorcycle_initial_kmh=initial_speed * 3.6, motorcycle_target_kmh=target_speed * 3.6,
                      motorcycle_target_gap_range_m=PASS_GAP_RANGE_M, motorcycle_observed_after_enter_s=None,
                      motorcycle_risk_after_enter_s=None, motorcycle_brake_s=None,
                      motorcycle_min_gap_after_enter_m=None, motorcycle_gap_at_pass_m=None)
    if manual_crosswalk:
        result.update(first_input_s=None, walker_brake_s=None, walker_resume_s=None, minimum_walker_gap_m=None,
                      walker_zone='west_van' if west_walker else 'crosswalk')
    if truck_occlusion:
        result.update(truck_turn=truck_turn, bike_now=bike_now)
    snow_lidar = SnowLidar(out, snow_mode, snow_seed, adaptive=continue_to_parking) if snow_mode else None
    snow = snow_lidar.stats if snow_lidar else None
    if snow is not None:
        snow.update(crossing_observed_s=None, crossing_risk_s=None,
                    crossing_risk_during_brake_s=None, resumed_after_crosswalk_s=None)
        result['snow'] = snow
    west_ids, north_ids, bike = {}, set(), None
    spectator = world.get_spectator()
    previous_view = spectator.get_transform()
    road_view = RoadOccupancy(world.debug) if road_occupancy else None
    try:
        settings = world.get_settings()
        settings.synchronous_mode, settings.no_rendering_mode = True, False
        settings.fixed_delta_seconds = dt
        world.apply_settings(settings)
        route = build_route(road_map, 'A', 9.)
        if truck_occlusion and bike_now and not rear_bike and presentation_tuning:
            # 용암 북쪽 트럭 장면에서 진입 직선을 더 유지하는 좌회전 경로.
            from yongam_north_occlusion import delayed_turn
            route = delayed_turn(route)
        if map_offset:
            # 시험 조건: 지도·위치 오차를 일부러 넣는다. 차량은 정답 위치에서 출발하고 경로만 옆으로 어긋난다.
            route = offset_route(route, map_offset)
        if drive_test:
            result['lane_drive'] = dict(mode='follow' if lane_follow else 'map', map_offset_m=map_offset)
        start = road_map.get_waypoint_xodr(1, 1, 9.).transform
        start.location.z += .3
        bp = world.get_blueprint_library().find('vehicle.tesla.model3')
        bp.set_attribute('color', '20,120,255')
        ego = world.spawn_actor(bp, start)
        owned.append(('A', ego))
        ego.apply_control(carla.VehicleControl(brake=1.))

        north_positions = () if manual_crosswalk else (-21., -29., -37.)
        for i, (y, model) in enumerate(zip(north_positions,
                                            ('vehicle.audi.tt', 'vehicle.lincoln.mkz_2020', 'vehicle.mercedes.coupe'))):
            path = lambda t, y=y: north_pose(road_map, y + 4.8*t)
            v = spawn(world, owned, model, path(0), f'N{i+1}')
            v.set_simulate_physics(False)
            movers.append((v, path))
            other.append(v)
            north_ids.add(v.id)
        east_positions = () if manual_crosswalk else (24., 33.)
        for i, (x, model) in enumerate(zip(east_positions, ('vehicle.mini.cooper_s', 'vehicle.audi.a2'))):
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
        if motorcycle and truck_occlusion:
            # 북쪽 정지선에 서서 우리 좌회전에 양보하는 트럭과, 그 뒤 같은 차로에 가려진 오토바이.
            # 크기는 생성한 뒤 실제 차체로 재고 제자리로 옮긴다(물리 끔, 정해진 위치로만 이동).
            stop_line_y = road_map.get_waypoint_xodr(3, 1, 6.45).transform.location.y
            parked = lambda y: carla.Transform(carla.Location(-1.65, y, 40.), carla.Rotation(yaw=90.))
            truck = spawn(world, owned, truck_blueprint(world), parked(-70.), 'T')
            truck.set_simulate_physics(False)
            bike = spawn(world, owned, 'vehicle.kawasaki.ninja', parked(-85.), 'M')
            bike.set_simulate_physics(False)
            tb, mb = truck.bounding_box, bike.bounding_box
            truck_scene = TruckBikeScene(overtake_seed, stop_line_y, 2. * tb.extent.x, tb.extent.y,
                                         2. * mb.extent.x, mb.extent.y, manual=bike_now, close_start=bike_close_start)
            lane_z = lane_height_table(road_map)
            truck.set_transform(actor_transform(truck, truck_scene.lane_x, truck_scene.truck_center_y, 90., lane_z))

            def bike_path(now):
                if rear_bike:
                    # 12/15 통합장면: 우리 뒤 오토바이 장면에서는 트럭 뒤 오토바이를 쓰지 않음(장면 밖에 둠)
                    return carla.Transform(carla.Location(-300., -300., 120.))
                x, yc, yaw = truck_scene.center_at(truck_scene.s)
                return actor_transform(bike, x, yc, yaw, lane_z)
            bike.set_transform(bike_path(0.))
            movers.append((bike, bike_path))
            if truck_turn:
                # 오토바이를 보내고 우리 차가 지나간 뒤 서쪽 도로 바깥 차로로 우회전(위치는 칸마다 turn.update 가 정함).
                # TruckTurn 은 서쪽 바깥 차로에 선 차량(밴 또는 P3) 위치를 안 뒤에 아래에서 만듦
                def truck_path(now):
                    x, yc, yaw = turn.center_yaw()
                    return actor_transform(truck, x, yc, yaw, lane_z)
                movers.append((truck, truck_path))
            other.extend((truck, bike))
            if rear_bike:
                # 12/15 통합장면: 12/4 demo-rear-bike 의 우리 뒤 추월 오토바이를 트럭 장면에 넣는다.
                # 트럭 뒤 오토바이는 빼고(위 bike_path), Space에 이 오토바이가 출발한다.
                rear_moto = spawn(world, owned, 'vehicle.yamaha.yzf', parked(-100.), 'R')
                rear_moto.set_simulate_physics(False)
                rear_far = carla.Transform(carla.Location(300., 300., 120.))

                def rear_path(now):
                    elapsed = 0. if rear_release_s is None else now - rear_release_s
                    if elapsed > 8.:
                        return rear_far            # 추월을 마치고 멈춘 뒤에는 장면 밖으로(주차장 이동 경로를 막지 않게)
                    t = rear_path_after_release(elapsed)
                    return actor_transform(rear_moto, t.location.x, t.location.y, t.rotation.yaw, lane_z)
                rear_moto.set_transform(rear_path(0.))

                movers.append((rear_moto, rear_path))
                other.append(rear_moto)
                result['rear_bike'] = dict(model=rear_moto.type_id, target_kmh=overtake_kmh or 62., launch_s=None,
                                           requests=[], min_gap_ego_m=None, truck_bike='장면에서 뺌')
            result['cars'] += 1                                     # 트럭(주차 차량처럼 cars 에만 셈)
            result.update(scenario='truck_occlusion_bike', truck_model=truck.type_id,
                          motorcycle_target_kmh=truck_scene.p['kmh'], motorcycle_initial_kmh=0.,
                          motorcycle_target_gap_m=None, motorcycle_target_gap_range_m=None)
        elif motorcycle:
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
        if west_walker:
            parked_poses = (east_pose(17., 4.95, 0), east_pose(26., 4.95, 0))      # P3 자리는 아래 정차 밴(V)
        else:
            # 주차 차량 P3 는 서쪽 도로 서쪽 방향 바깥 차로(트럭이 들어갈 차로)에 있으므로 트럭 우회전 장면에서는 반대편 바깥 차로로
            parked_poses = (east_pose(17., 4.95, 0), east_pose(26., 4.95, 0),
                            east_pose(-39., 4.95, 0) if truck_turn else east_pose(-39., -4.95))
        for i, tr in enumerate(parked_poses):
            v = spawn(world, owned, 'vehicle.citroen.c3', tr, f'P{i+1}')
            v.set_simulate_physics(False)
            other.append(v)
            crossing_traffic += ((v, lambda _, tr=tr: tr),)
        west_spot = None
        if west_walker:
            # 서쪽 도로 갓길(서쪽 방향 바깥 차로)의 정차 밴. 차체 중심이 VAN_CENTER_X 에 오게 실제 차체로 맞춤(물리 끔)
            van = spawn(world, owned, ww.VAN_MODEL, carla.Transform(carla.Location(ww.VAN_CENTER_X, ww.LANE_Y - 30., 40.),
                                                                     carla.Rotation(yaw=180.)), 'V')
            van.set_simulate_physics(False)
            vb = van.bounding_box
            van_tr = carla.Transform(carla.Location(ww.VAN_CENTER_X + vb.location.x, ww.LANE_Y + vb.location.y, .12),
                                     carla.Rotation(yaw=180.))
            van.set_transform(van_tr)
            other.append(van)
            crossing_traffic += ((van, lambda _, tr=van_tr: tr),)
            van_len, van_w = 2. * vb.extent.x, 2. * vb.extent.y
            west_spot = ww.walker_spot(ww.VAN_CENTER_X, van_len)
            # 우리 차 LiDAR(차 중심, 뒤 차축에서 약 1.4 m 앞)가 경로를 따라오는 동안 보행자가 처음 보이는 곳(계산)
            box = ww.van_box(ww.VAN_CENTER_X, van_len, van_w)
            sensors = [(p['x'] + 1.4 * math.cos(math.radians(p['yaw'])), p['y'] + 1.4 * math.sin(math.radians(p['yaw'])))
                       for p in route]
            result['west_layout'] = dict(van_model=van.type_id, van_center=[ww.VAN_CENTER_X, ww.LANE_Y],
                                         van_size_m=[round(van_len, 3), round(van_w, 3), round(2. * vb.extent.z, 3)],
                                         walker=[round(west_spot[0], 3), west_spot[1]], walker_ahead_of_van_m=ww.WALKER_AHEAD_M,
                                         blind_check=ww.first_visible(sensors, west_spot, box))
        if truck_turn:
            # 트럭은 서쪽 바깥 차로에 선 차량 3 m 뒤에서 멈춤(밴 뒤끝 = 동쪽 끝)
            stop_front_x = (ww.VAN_CENTER_X + van_len / 2. + 3.) if west_walker else -31.
            truck_pace = dict(a_acc=1.65, v_turn=4.7, v_straight=6.6) if presentation_tuning else {}
            turn = TruckTurn(truck_scene.truck_front_y, 2. * tb.extent.x, tb.extent.y,
                             stop_front_x=stop_front_x, **truck_pace)

        side_walkers = []                                          # 보도 위를 잠깐 걷는 보행자(W2~W4)와 방향
        first_walker = (west_spot[0], west_spot[1], ww.WALKER_YAW) if west_walker else (7.2, 12.55, 180.)
        for i, (x, y, yaw) in enumerate((first_walker, (8.3, 15.0, 90.),
                                         (-8.6, -14., -90.), (8.5, -13., 90.))):
            w = spawn(world, owned, 'walker.pedestrian.0001',
                      carla.Transform(carla.Location(x, y, .8), carla.Rotation(yaw=yaw)), f'W{i+1}')
            w.apply_control(carla.WalkerControl(speed=0.))
            walkers.append(w)
            if i == 0:
                crossing = w
            else:
                side_walkers.append((w, (1., -1., -1.)[i - 1]))
        other.extend(walkers)

        for name, actor in tuple(owned):
            sensor = world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),
                                       carla.Transform(), attach_to=actor)
            sensor.listen(lambda event, name=name: hits.put(dict(actor=name, frame=event.frame,
                          other=event.other_actor.type_id)))
            owned.append((name+'_collision', sensor))

        lidar_bp = world.get_blueprint_library().find('sensor.lidar.ray_cast')
        # 기본값은 기존 시연과 같음. 트럭 뒤 오토바이 시연은 run_demo.sh 가 더 촘촘한 값(64채널 등)을 넘김
        channels = lidar_channels or 32
        points_per_second = lidar_pps or (96000 if snow is not None else 128000)
        rotation_hz = lidar_hz or (simulation_hz // 2 if presentation_tuning else 10)
        result['simulation_hz'] = simulation_hz
        result['lidar'] = dict(channels=channels, points_per_second=points_per_second, rotation_hz=rotation_hz, range_m=45,
                               upper_fov_deg=5, lower_fov_deg=-35, points_per_packet=round(points_per_second * dt),
                               horizontal_step_deg=round(360. * rotation_hz * channels / points_per_second, 3),
                               vertical_step_deg=round(40. / (channels - 1), 3))
        for key, value in dict(channels=channels, range=45, points_per_second=points_per_second, rotation_frequency=rotation_hz,
                               upper_fov=5, lower_fov=-35, dropoff_general_rate=0.,
                               atmosphere_attenuation_rate=ATTENUATION).items():
            lidar_bp.set_attribute(key, str(value))
        lidar = world.spawn_actor(lidar_bp, carla.Transform(carla.Location(z=2.2)), attach_to=ego)
        owned.append(('LiDAR', lidar))
        lidar.listen(lambda d: scans.put((d.frame, d.timestamp, d.transform, bytes(d.raw_data))))
        if front_lidar:
            # 12/15 늦은 출발: 같은 자리(차 위 2.2 m)에 앞쪽만 보는 장거리 LiDAR를 하나 더 단다(실차의 전방 장거리 LiDAR와 같은 역할).
            # 같은 점 수를 좁은 가로 시야에 몰아 먼 곳의 작은 물체(오토바이)에 맞는 점을 늘린다. 합성 눈·눈 필터도 똑같이 적용한다.
            fbp = world.get_blueprint_library().find('sensor.lidar.ray_cast')
            fcfg = dict(channels=64, range=front_lidar['range_m'], points_per_second=front_lidar['pps'], rotation_frequency=rotation_hz,
                        horizontal_fov=front_lidar['fov_deg'], upper_fov=2, lower_fov=-8, dropoff_general_rate=0.,
                        atmosphere_attenuation_rate=ATTENUATION)
            for key, value in fcfg.items():
                fbp.set_attribute(key, str(value))
            front_lidar_actor = world.spawn_actor(fbp, carla.Transform(carla.Location(z=2.2), carla.Rotation(yaw=front_lidar['yaw_deg'])), attach_to=ego)
            owned.append(('FrontLiDAR', front_lidar_actor))
            if snow_mode and front_lidar.get('fast', True):
                # 12/15 프레임 드랍 대응(front_lidar_fast.py): 같은 눈 합성·필터를 배열 연산으로, 추적 높이대 점만,
                # 15 cm 격자. 센서 콜백이 받자마자 작업 프로세스로 넘겨 주 LiDAR 처리와 동시에 처리한다.
                # 작업 프로세스 없이 주 프로세스에서 처리하려면 FRONT_LIDAR_PARALLEL=0
                from front_lidar_fast import FastFrontSnow
                # 전방 장거리 LiDAR는 맞은편(남북) 도로를 보려고 단 것이므로 남북 도로 띠(x -6~5 m)만 처리한다.
                # 옆 건물·서쪽 도로 점은 주 LiDAR가 본다(12/15 이전과 같음).
                front_roi = (max(ROI[0], -6.), min(ROI[1], 5.), ROI[2], ROI[3])
                front_fast = FastFrontSnow(snow_mode, snow_seed + 1000, roi=front_roi, band=(.55 if point_support else .3, 2.3),
                                           parallel=os.environ.get('FRONT_LIDAR_PARALLEL', '1') == '1')
                front_lidar_actor.listen(front_fast.on_packet)
            else:
                front_lidar_actor.listen(lambda d: front_scans.put((d.frame, d.timestamp, d.transform, bytes(d.raw_data))))
                if snow_mode:
                    front_snow = SnowLidar(out, snow_mode, snow_seed + 1000)
            result['front_lidar'] = dict(fcfg, horizontal_step_deg=round(front_lidar['fov_deg'] * rotation_hz * 64 / front_lidar['pps'], 3),
                                         vertical_step_deg=round(10. / 63, 3), snow_filter=front_snow is not None, yaw_deg=front_lidar['yaw_deg'],
                                         fast_processing=front_fast is not None,
                                         roi=list(front_fast.cfg['roi']) if front_fast is not None else list(ROI),
                                         parallel_worker=bool(front_fast is not None and front_fast.stats.get('parallel')))
        if continue_to_parking:
            from yongam_height_clearance_trial import prepare_garage
            parked_cars = prepare_garage(world, owned, world.get_map())
            result.update(ego_actor_id=ego.id, lidar_actor_id=lidar.id)

        monitor = Telemetry(out)
        title = f'혼잡 교차로 · 차량 {result["cars"]}대와 보행자 4명'
        if motorcycle:
            title += ' · 오토바이 추월'
        if manual_crosswalk and west_walker:
            from yongam_walker_native import NativeWalker
            # 보행자 창은 그대로(보행자 뒤 카메라, 방향키 보행). 4 = 우리 뒤 오토바이, 5 = 트럭 뒤 오토바이
            walker_ui = NativeWalker(world, (walkers[0],), owned, initial_yaws=(ww.WALKER_YAW,),
                                     overtake=5 if truck_occlusion and not rear_bike else 4, smooth_camera=presentation_tuning,
                                     simulation_hz=simulation_hz)
            title = '서쪽 도로 밴 뒤 보행자 · ' + ('맞은편 트럭 뒤 오토바이' if truck_occlusion else
                                              f'우리 뒤 추월 오토바이(최고 {overtake_kmh or 62.:.0f} km/h)')
        elif manual_crosswalk:
            from yongam_walker_native import NativeWalker
            walker_ui = NativeWalker(world, (walkers[0],), owned, initial_yaws=(180.,),
                                     overtake=2 if truck_occlusion else True)
            title = '교차로 수동 횡단 · 맞은편 트럭 뒤 오토바이' if truck_occlusion else '교차로 수동 횡단 · 오토바이 추월'
        if ego_speed is not None:
            title += f' · 자율차 {ego_speed * 3.6:.1f} km/h'
        if flow_lanes:
            # 지도 차로는 평가 파일로만 남긴다. 흐름 차선 계산에는 LiDAR 추적 후보와 자기 위치만 넣는다.
            lane_truth = LaneTruth.from_map(road_map, ROI)
            lane_truth.save(out / 'flow-lanes-truth.json')
            lanes = FlowLanes(log_path=out / 'flow-lanes-input.jsonl')
            title += ' · LiDAR 흐름 차선'
            if lane_memory:
                memory_run = latest_lane_memory(out.parent) if lane_memory == 'auto' else Path(lane_memory)
                if memory_run is None or not (memory_run / 'flow-lanes-input.jsonl').is_file():
                    raise RuntimeError('기억할 이전 흐름 차선 주행이 없습니다. 먼저 demo-lanes를 실행하세요')
                result['flow_lanes_memory'] = lanes.preload(memory_run)
                title += ' · 이전 주행 흔적 기억'
            if map_offset:
                title += f' · 지도 경로 오차 {map_offset:+.1f} m'
            if drive_test:
                title += ' · 흐름 차선으로 차로 유지' if lane_follow else ' · 지도 경로만 추종(비교)'
        bike_status = getattr(walker_ui, 'show_bike_status', None)
        monitor.configure(route=route, sensor=dict(channels=channels, range=45, rotation_frequency=rotation_hz, points_per_second=points_per_second),
                          scenario=dict(demo='traffic', journey=continue_to_parking, title=title, enter_overtake=enter_overtake, manual_crosswalk=manual_crosswalk,
                                        west_walker=west_walker, bike_now=bike_now, truck_turn=truck_turn, ego_speed=ego_speed,
                                        snow_mode=snow_mode, snow_fraction=DEMO_FRACTION if snow_mode else None,
                                        snow_point_support=point_support, snow_switch=snow is not None,
                                        road_occupancy=road_occupancy,
                                        flow_lanes=flow_lanes, paint_lanes=paint_lanes, lane_follow=lane_follow, map_offset=map_offset,
                                        bounds=[-43, 27, -26, 31] if west_walker else
                                        [-34, 30, -36, 38] if flow_lanes else [-31, 27, -26, 31]))
        if lane_truth is not None:
            monitor.metadata['lane_truth'] = lane_truth.outline()
        if paint_lanes:
            title = (title + ' · LiDAR 도색 반사' if manual_crosswalk else
                     'LiDAR 차선 인식(도색 반사) · 혼잡 교차로' + (f' · 일부러 틀린 지도 {map_offset:+.1f} m' if map_offset else ''))
            monitor.metadata['scenario']['title'] = title
            # 시뮬레이터 쪽 센서 모델(도색 반사율)과 인식 쪽 검출기를 분리한다. 검출기는 도색 위치를 모른다.
            scene = json.loads((Path(__file__).resolve().parents[1] / 'maps/yongam-parking-v3/korean-shops-signal-v14.json').read_text())
            paint_model = PaintReflectivity(MAP.read_text(), scene.get('marking_clear_ranges'))
            detector = PaintLaneDetector()
            result['paint_lanes'] = dict(sensor_model='도색 반사율을 LiDAR 노면 점에 추가(CARLA 기본 LiDAR에 없음)')
        waiting = '보행자 창에서 Enter를 눌러주세요' if walker_ui else '교차로 시연 준비'
        monitor.write(dict(run_id=out.name, mode='waiting', phase=waiting, metadata=monitor.metadata))
        camera = fixed_follow(spectator, start)
        falling_snow = FallingSnow(snow_seed, count=48 if presentation_tuning else 94) if snow is not None else None
        walker_snow = FallingSnow(snow_seed + 1, count=18, aspect=16/9) if falling_snow and west_walker else None
        preview_period = max(1, round(simulation_hz / 10))
        snow_period = preview_period if presentation_tuning else 2
        snow_lifetime = 2 * dt * snow_period + dt

        def draw_snow(frame_index, elapsed, ego_camera):
            if falling_snow is None or frame_index % snow_period:
                return
            phase = frame_index // snow_period % 2
            snow['visible_snow_samples'] += falling_snow.draw(
                world.debug, ego_camera, elapsed, phase, lifetime=snow_lifetime)
            if walker_snow is not None:
                snow['walker_visible_snow_samples'] = snow.get('walker_visible_snow_samples', 0) + walker_snow.draw(
                    world.debug, walker_ui.camera_pose, elapsed, phase, lifetime=snow_lifetime)

        wait_frames = 0
        if walker_ui:
            deadline = time.monotonic() + 300
            while not walker_ui.ready or (continue_to_parking and wait_frames < 16):
                if time.monotonic() >= deadline:
                    raise RuntimeError('보행자 창 주행 시작 입력 대기 시간 초과')
                wait_tick = time.monotonic()
                draw_snow(wait_frames, wait_frames * dt, camera)
                world.tick(10)
                wait_frames += 1
                while not scans.empty():
                    scans.get_nowait()
                next(walker_ui.controls())
                time.sleep(max(0., dt - (time.monotonic() - wait_tick)))
        else:
            for wait_frame in range(45):
                draw_snow(wait_frame, wait_frame * dt, camera)
                world.tick()
                time.sleep(.03)
            wait_frames = 45
        geometry = steering_geometry(ego.get_physics_control(), ego.get_transform(), ego.bounding_box)
        follower = RouteFollower(route, geometry['wheelbase_m'], geometry['rear_x_m'],
                                 geometry['max_angle_deg'], lookahead=2.7, steer_rate=1.2)
        if lane_follow:
            keeper = LaneFollow(route)
        # robust_tracking: 벽면·작은 조각에 붙은 가짜 속도를 0으로(static_gate.py). 기본은 기존 추적기.
        tracking = (RobustLidar if robust_tracking else WestLidar)(roi=ROI, merge_gap=None if point_support else .65,
                             max_velocity=23. if motorcycle else 18., max_group_y_m=7.,
                             bootstrap_association=True, require_edge_motion=True, point_support=point_support, display_tracking=True,
                             display_vehicle_points=paint_lanes or flow_lanes or presentation_tuning,
                             update_interval=tracker_update_s or (.066 if presentation_tuning else .099),
                             scan_window=tracker_window_s or (.101 if presentation_tuning else .15))
        tracking.tracker.along_gate_speed = tracker_along_gate_speed
        if tracker_along_guard:
            tracking.tracker.along_min_width, tracking.tracker.along_max_dt = .15, .15
            result['tracker_along_guard'] = dict(min_width_m=.15, max_dt_s=.15)
        result['tracker'] = dict(update_interval_s=tracking.update_interval, scan_window_s=tracking.scan_window,
                                 association_gate_m=tracking.tracker.gate, along_gate_speed_m_s=tracker_along_gate_speed, lidar_hz=rotation_hz)
        crosswalk = None
        if manual_crosswalk and not west_walker:
            crosswalk_center = road_map.get_waypoint_xodr(1, 1, 3.)
            crosswalk = CrosswalkApproach(pose(crosswalk_center.transform), crosswalk_center.lane_width)
        quick_restart = truck_occlusion and presentation_tuning
        import os as _os
        from yongam_blind_grid import BlindGrid
        use_blind_grid = continue_to_parking and _os.getenv('BLIND_GRID', '0') == '1'
        result['blind_grid_enabled'] = use_blind_grid
        blind_edge = BlindGrid() if use_blind_grid else BlindEdge()
        guard = RouteObstacleGuard(point_support=point_support, crosswalk=crosswalk, rear_follow_filter=rear_follow_filter,
                                   fast_horizon=fast_horizon)
        result['fast_horizon'] = fast_horizon
        clear_through = None
        if clear_through_option:
            from clear_through import ClearThrough
            # 시험용 덮어쓰기(설정하지 않으면 기본값): CLEAR_GO_SPEED, CLEAR_ACCEL, CLEAR_MARGIN_S, CLEAR_SPEED_FACTOR
            clear_through = ClearThrough(**{key: float(os.environ[env]) for key, env in (
                ('go_speed', 'CLEAR_GO_SPEED'), ('accel', 'CLEAR_ACCEL'), ('margin_s', 'CLEAR_MARGIN_S'),
                ('speed_factor', 'CLEAR_SPEED_FACTOR')) if os.environ.get(env)})
            result['clear_through'] = dict(go_speed_m_s=clear_through.go_speed, accel_m_s2=clear_through.accel,
                                           margin_s=clear_through.margin_s, speed_factor=clear_through.speed_factor)
        yield_planner = None
        if yield_planner_option:
            from yield_planner import YieldPlanner
            # 시험용 덮어쓰기: YIELD_MIN_CRAWL, YIELD_AFTER_MARGIN_S, YIELD_FIRST_MARGIN_S, YIELD_CAP_DECEL
            yield_planner = YieldPlanner(**{key: float(os.environ[env]) for key, env in (
                ('min_crawl', 'YIELD_MIN_CRAWL'), ('after_margin_s', 'YIELD_AFTER_MARGIN_S'),
                ('first_margin_s', 'YIELD_FIRST_MARGIN_S'), ('cap_decel', 'YIELD_CAP_DECEL'),
                ('early_min_vy', 'YIELD_EARLY_MIN_VY'), ('occluded_speed', 'YIELD_OCC_SPEED'),
                ('occluded_decel', 'YIELD_OCC_DECEL')) if os.environ.get(env)},
                early=os.environ.get('YIELD_EARLY', '1') == '1',   # 조기 위협(속도 확정 전 미리 서행). 끄려면 YIELD_EARLY=0
                occluded_approach=os.environ.get('OCCLUDED_APPROACH', '1') == '1')   # 가림 접근 서행. 끄려면 OCCLUDED_APPROACH=0
            result['yield_planner'] = yield_planner.params()
            clear_through = None   # 서행 양보 판단기가 정지/빠져나가기까지 함께 맡는다.
        if rear_follow_filter:
            result['rear_follow_events'] = guard.rear_events
        preview = RoutePreview(world)
        preview.stabilize_traffic = paint_lanes or flow_lanes or presentation_tuning
        preview.fit_full_vehicles = presentation_tuning
        if presentation_tuning:
            preview.road_contains = lambda x, y: road_contains(road_map, x, y)
            preview.road_axis = lambda x, y: straight_lane_axis(road_map, x, y)
        cloud = deque(maxlen=3)
        north_sight = NorthOcclusion(PROBES) if truck_occlusion and presentation_tuning else None
        minimum, background_minimum = math.inf, math.inf
        was_stopped = False
        actual_stop = False
        rolling_seconds = stopped_seconds = 0.
        last_bike_location = None
        clear_to_move_since = None
        free_speed = ego_speed if ego_speed is not None else 2.6 if snow is not None else 3.5
        exit_speed = min(8., free_speed + 1.7) if presentation_tuning else free_speed
        if continue_to_parking:
            exit_speed = min(8., free_speed + 4.5)
        if bike_now and presentation_tuning:
            # 교차로 기준 속도를 낮춰도 회전 후 직선의 기존 목표 속도는 유지한다.
            exit_speed = max(exit_speed, 8. if continue_to_parking else 5.2)
        result['ego_free_speed_m_s'] = free_speed
        result['ego_exit_speed_m_s'] = exit_speed
        last_target = free_speed
        last_brake = 0.
        result['outcome'] = 'timeout'
        input_enabled = enter_overtake and not manual_crosswalk
        key_name = 'Space' if manual_crosswalk else 'Enter'
        minimum_ego_y = 11.8 if manual_crosswalk else None
        overtake_message = ''
        crosswalk_clear = west_walker      # 서쪽 보행자 장면은 횡단보도 보행자가 없어 오토바이 요청을 막지 않음
        pending_space = False
        if west_walker:
            west_eval = ww.WestWalkerEval(west_spot)
        if truck_scene is not None:
            route_s = route_arc(route)
            s_center = center_line_s(route, route_s, lambda p: body(ego, p))
            result['ego_center_line_route_s'] = s_center
            ego_pose0 = pose(ego.get_transform())
            walker_poly0 = body(crossing, pose(crossing.get_transform()))
            # 오토바이 차로 앞 보행자(횡단보도)만 오토바이가 양보. 서쪽 보행자는 트럭 우회전만 피함(west_poly)
            prev = dict(ego=dict(ego_pose0, speed=0.), ego_poly=body(ego, ego_pose0),
                        walker_poly=None if west_walker else walker_poly0,
                        west_poly=walker_poly0 if west_walker else None)
            cap_until_s = None
            if crosswalk is not None:
                # 횡단보도 옆 보행자 때문에 저속 접근(CrosswalkApproach)이 풀리는 경로 위치: 횡단보도 중심 2 m 지난 곳
                fx, fy = crosswalk.forward
                cap_until_s = route_position(route, route_s, crosswalk.x + 2. * fx, crosswalk.y + 2. * fy)
                result['crosswalk_cap_until_route_s'] = round(cap_until_s, 3)
        if truck_scene is not None and bike_now:
            # Enter 로 우리 차가 바로 출발. 오토바이는 Space 를 누른 순간 출발(사람이 시각을 정함)
            print('주행 중 · Space를 누르면 그 순간 ' + ('우리 뒤 오토바이' if rear_moto is not None else '트럭 뒤 오토바이')
                  + '가 출발합니다 · 밴 앞 보행자는 방향키', flush=True)
        elif truck_scene is not None:
            # 시연용 시작 대기: 첫 입력(방향키 = 횡단 시작, Space = 트럭 뒤 오토바이)까지 우리 차는 출발 위치에서 기다림.
            # 사람이 Space를 서둘러 누르지 않아도 오토바이 출발 시각을 맞출 수 있게 하려는 것(자율차 판단과는 무관)
            phase = '방향키(횡단) 또는 Space(트럭 뒤 오토바이)를 누르면 자율차가 출발합니다(횡단은 선택)'
            monitor.write(dict(run_id=out.name, mode='waiting', phase=phase, metadata=monitor.metadata))
            print(phase, flush=True)
            wait_started = time.monotonic()
            while True:
                if time.monotonic() - wait_started > 600:
                    raise RuntimeError('시작 입력 대기 시간 초과')
                draw_snow(wait_frames, wait_frames * dt, camera)
                world.tick(10)
                wait_frames += 1
                while not scans.empty():
                    scans.get_nowait()
                _, first_control = next(walker_ui.controls())
                if walker_ui.take_launch_request():
                    pending_space = True
                    break
                if first_control.speed > 0.:
                    break
                time.sleep(.03)
            result['start_trigger'] = 'space' if pending_space else 'walk'
            result['start_wait_s'] = round(time.monotonic() - wait_started, 2)
            print('시작 · ' + ('Space(트럭 뒤 오토바이 예약)' if pending_space else '방향키(횡단)'), flush=True)
        elif walker_ui and west_walker:
            print('주행 중 · 우리 차가 교차로에 들어가기 전에 Space로 뒤 오토바이 출발 · 밴 앞 보행자는 방향키', flush=True)
        elif walker_ui:
            print('방향키로 횡단한 뒤 보행자 창에서 Space로 오토바이 출발을 요청하세요.', flush=True)
        elif input_enabled:
            print(f'주행 중입니다. 원하는 순간 Enter로 오토바이 출발 · 목표 옆 간격 {target_gap:.2f} m · q 뒤 Enter로 종료',
                  flush=True)
        pawns = [ego, *other]
        crossing_index = pawns.index(crossing) if crossing is not None else None
        bike_index = pawns.index(bike) if bike is not None else None
        if record_space or forward_guard:
            scene = 'west_truck' if truck_occlusion else 'west_rear'
            observation = FusionObservation(out, route, scene, forward_guard, record_space)
        duration_limit = 45 if snow is not None or manual_crosswalk or drive_test else 35 if add_west_traffic else 25
        last_frame = duration_limit * simulation_hz
        started_wall = time.monotonic()
        if walker_ui is not None and hasattr(walker_ui, 'start_camera_measurement'):
            walker_ui.start_camera_measurement()
        paint_view = None
        paint_points = []
        paint_stride = 2 if simulation_hz == 20 else 1
        timing_rows = []
        pacer = FramePacer(dt)
        input_profile = [] if _os.environ.get('PROFILE_INPUT') == '1' else None
        # 12/15 프레임 드랍 대응: 파이썬 순환 GC가 틱 처리 한가운데서 돌지 않게, 시작 전 객체를 고정(gc.freeze)하고
        # 자동 GC를 끈 뒤 틱 사이 남는 시간(다음 틱을 기다리기 직전)에 젊은 세대만 수집한다. 예전처럼 하려면 GC_IDLE=0.
        # 계산 결과는 바뀌지 않는다(언제 메모리를 정리하느냐만 바뀜). frame_times.csv의 gc_ms = 틱 처리 중 자동 GC 시간.
        gc_idle = _os.environ.get('GC_IDLE', '1') == '1'
        gc_stats.update(idle_mode=gc_idle)
        gc.callbacks.append(gc_watch)
        if gc_idle:
            gc.collect()
            gc.freeze()
            gc.disable()
        for i in range(1, last_frame + 1):
            tm_start = time.perf_counter()
            gc_busy[0] = 0.
            now = i * dt
            # 수동 시연은 차선 표시를 10 Hz로 갱신해 보행자 카메라와 눈 처리 부하를 줄인다.
            update_paint = detector is not None and (not manual_crosswalk or (i - 1) % preview_period == 0)
            measure_paint = detector is not None and (update_paint or paint_stride > 1)
            if snow_lidar is not None and (i - 1) % preview_period == 0 and snow_lidar.poll(now):
                # 처리 방식이 다른 점을 합치지 않도록 관측 창만 다시 시작한다.
                if use_blind_grid:
                    blind_edge = BlindGrid()
                cloud.clear()
                tracking.window.clear()
                tracking.last_update = -math.inf
                if road_view is not None:
                    road_view.packets.clear()
            request_launch = False
            if walker_ui:
                walker, control = next(walker_ui.controls())
                walker.apply_control(control)
                if control.speed > 0. and result['first_input_s'] is None:
                    result['first_input_s'] = now
                request_launch = walker_ui.take_launch_request()
                if pending_space:                              # 시작 대기 중에 누른 Space
                    request_launch, pending_space = True, False
            elif input_enabled and select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline()
                if not line:
                    input_enabled = False
                elif line.strip().lower() == 'q':
                    result['outcome'] = 'cancelled'
                    break
                request_launch = line in ('\n', '\r\n')
            _pa = time.perf_counter()
            if request_launch and rear_moto is not None:
                request_launch = False                         # 트럭 뒤 오토바이는 없으므로 Space는 우리 뒤 오토바이 몫
                if rear_release_s is None:
                    rear_release_s = now
                    result['rear_bike'].update(launch_s=round(now, 3))
                    result['rear_bike']['requests'].append(dict(enter_s=round(now, 3), ego_y=round(ego.get_location().y, 2)))
                    overtake_message = '우리 뒤 오토바이 출발'
                    print(f'{now:.2f}초 · Space · 우리 뒤 오토바이 출발(최고 {overtake_kmh or 62.:.0f} km/h)', flush=True)
                    if bike_status is not None:
                        bike_status('running', '우리 뒤 오토바이 출발')
            bike_was_braking = truck_scene is not None and truck_scene.halt_s is not None and truck_scene.v > 0.
            if request_launch and truck_scene is not None:
                previous_halt = truck_scene.halt_s
                if truck_scene.halt(now - dt):
                    request_launch = False
                    result['motorcycle_halt_log'] = list(truck_scene.halt_log)
                    if previous_halt != truck_scene.halt_s:
                        braking = truck_scene.halt_s is not None
                        if braking and truck_scene.v > 0.:
                            state, message = 'braking', '오토바이 제동 중 · 완전히 멈출 때까지 대기'
                        elif braking:
                            state, message = 'stopped', '오토바이 정지 완료 · Space로 재출발'
                        else:
                            state, message = 'running', '오토바이 재출발'
                        print(f'{now:.2f}초 · {message}', flush=True)
                        if bike_status is not None:
                            bike_status(state, message)
                        bike_was_braking = braking and truck_scene.v > 0.
            if truck_scene is not None:
                # 직전 칸의 우리 차·보행자 상태로 판단하고, 이번 칸 오토바이 위치를 정한 뒤 시뮬레이션을 한 칸 진행
                was_hidden = truck_scene.reveal is None
                st = truck_step(truck_scene, now, dt, request_launch, prev, route, route_s, s_center,
                                follower.index, free_speed)
                if st['request'] and st['reason'] is None and result.get('enter_s') is None:
                    result['enter_s'] = now - dt
                if request_launch and bike_status is not None and st['event'] != 'launch':
                    if st['reason'] is None:
                        bike_status('queued', '출발 요청 접수 · 트럭 뒤에서 대기 중')
                    else:
                        launch_state = 'running' if truck_scene.release_s is not None else 'queued'
                        bike_status(launch_state, st['reason'])
                if st['event'] == 'launch':
                    release_s = truck_scene.release_s
                    result['planned_launch_s'] = release_s
                    if bike_status is not None:
                        bike_status('running', '오토바이 출발 · 아직 트럭 뒤에 있어요')
                if truck_scene.halt_s is not None:
                    if bike_was_braking and truck_scene.v == 0.:
                        print(f'{now:.2f}초 · 오토바이 완전 정지', flush=True)
                        if bike_status is not None:
                            bike_status('stopped', '오토바이 정지 완료 · Space로 재출발')
                elif was_hidden and truck_scene.reveal is not None and bike_status is not None:
                    bike_status('running', '트럭 옆으로 나오는 중 · CARLA 화면 확인')
                for message in st['messages']:
                    overtake_message = message
                    print(f'{now:.2f}초 · {message}', flush=True)
                if turn is not None:
                    # 트럭: 오토바이가 지나가고 우리 차가 충분히 서쪽으로 간 뒤 우회전(직전 칸 우리 차 차체 기준)
                    event = turn.update(now, dt, truck_scene.front_y() - truck_scene.moto_len, prev['ego_poly'],
                                        others=(prev['west_poly'],) if prev.get('west_poly') else ())
                    if event in ('start', 'stop'):
                        overtake_message = ('트럭 우회전 시작 · 우리 차 뒤에서 서쪽 도로로' if event == 'start'
                                            else '트럭 정지 · 서쪽 바깥 차로')
                        print(f'{now:.2f}초 · {overtake_message}', flush=True)
                    if turn.turned_s == now:
                        print(f'{now:.2f}초 · 트럭이 서쪽 도로에 들어감', flush=True)
            if request_launch and truck_scene is None and release_s is None and pending_launch_frame is None:
                request_frame = i - 1
                requested_s = request_frame * DT
                reason = overtake_block_reason(ego, bike, crosswalk_clear, launch_y, minimum_ego_y)
                launch_frame = None
                if reason is None:
                    launch_frame = clear_overtake_frame(request_frame, bike, path_after_release, crossing_traffic)
                    if launch_frame is None:
                        reason = '배경 교통과 추월 경로가 겹칩니다'
                request = dict(enter_s=requested_s, accepted=launch_frame is not None)
                result['launch_requests'].append(request)
                if launch_frame is None:
                    request['block_reason'] = reason
                    overtake_message = f'출발 보류 · {reason}'
                    if bike_status is not None:
                        bike_status('blocked', overtake_message)
                else:
                    pending_launch_frame = launch_frame
                    request['planned_launch_s'] = launch_frame * DT
                    ego_location = ego.get_location()
                    result.update(enter_s=requested_s, planned_launch_s=launch_frame * DT, enter_ego_y=ego_location.y,
                                  enter_bike_distance_m=ego_location.distance(bike.get_location()))
                    delay = (launch_frame - request_frame) * DT
                    overtake_message = '즉시 출발' if delay == 0 else f'교차 차량 때문에 {delay:.1f}초 뒤 출발 예정'
                    if bike_status is not None:
                        bike_status('queued', overtake_message)
                print(f'{key_name} 입력 {requested_s:.2f}초 · {overtake_message}', flush=True)
            if pending_launch_frame is not None and i > pending_launch_frame:
                reason = overtake_block_reason(ego, bike, crosswalk_clear, launch_y, minimum_ego_y)
                if reason is None:
                    release_s = pending_launch_frame * DT
                    if bike_status is not None:
                        bike_status('running', '오토바이 출발 · 자율차 뒤에서 접근 중')
                else:
                    result['launch_requests'][-1]['cancel_reason'] = reason
                    overtake_message = f'출발 예약 취소 · {reason}'
                    if bike_status is not None:
                        bike_status('blocked', overtake_message)
                    print(overtake_message, flush=True)
                pending_launch_frame = None
            bike_in_motion = release_s is not None and now > release_s
            _pb = time.perf_counter()
            commands = [carla.command.ApplyTransform(v.id, path(now)) for v, path in movers]
            for response in client.apply_batch_sync(commands, False):
                if response.has_error():
                    raise RuntimeError(response.error)
            _pc = time.perf_counter()
            # 교통 참가자의 입력은 시연 진행용이다. 자율차 제어는 자신의 상태와 LiDAR를 쓴다.
            if walker_ui is None and crossing is not None:
                crossing.apply_control(carla.WalkerControl(direction=carla.Vector3D(-1., 0., 0.),
                                                           speed=2.15 if now > .35 and not crosswalk_clear else 0.))
            for walker, sign in side_walkers:
                walker.apply_control(carla.WalkerControl(direction=carla.Vector3D(0, sign, 0),
                                                        speed=1.15 if now < 4. else 0.))
            tm_input = time.perf_counter()
            if input_profile is not None:   # 12/14 측정 전용(PROFILE_INPUT=1): input 구간 세분
                input_profile.append((round(now, 3), *(round(1000*(b-a), 2) for a, b in
                                      zip((tm_start, _pa, _pb, _pc), (_pa, _pb, _pc, tm_input)))))
            if gc_idle:
                if pacer.last is not None and pacer.last + dt - time.monotonic() > .004:
                    gc_busy[1] = True
                    gc.collect(1)
                    gc_busy[1] = False
                else:
                    gc_stats['idle_skipped'] += 1
            pacer.wait()
            tm_tick = time.perf_counter()
            frame = world.tick()
            snapshot = world.get_snapshot()
            camera = fixed_follow(spectator, snapshot.find(ego.id).get_transform())
            while True:
                scan_frame, timestamp, sensor_pose, raw = scans.get(timeout=2.)
                if scan_frame < frame and i == 1 and (snow_lidar is not None or observation is not None):
                    continue
                tm_raw = time.perf_counter()
                if observation is not None:
                    observation.measure(scan_frame, timestamp, sensor_pose, raw)
                if snow_lidar is not None:
                    points = snow_lidar.process(scan_frame, sensor_pose, raw, ROI)
                else:
                    points = world_points(sensor_pose, raw, ROI, height_band=(-2.5, 3.3))
                front_extra = ()
                if front_fast is not None:
                    # 12/15: 같은 프레임의 전방 점(작업 프로세스에서 이미 처리됨)을 받아 추적에만 더한다.
                    _fw = time.perf_counter()
                    front_extra = front_fast.result(scan_frame)
                    front_profile['packets'] += 1
                    front_profile['points'] += len(front_extra)
                    front_profile['wait_ms'] += (time.perf_counter() - _fw) * 1000
                elif front_lidar_actor is not None:
                    # 같은 프레임의 전방 LiDAR 패킷을 합친다(두 센서 모두 같은 틱에 한 패킷씩 낸다).
                    _fw = time.perf_counter()
                    while front_pending is None or front_pending[0] < scan_frame:
                        front_pending = front_scans.get(timeout=2.)
                    _fp = time.perf_counter()
                    if front_pending[0] == scan_frame:
                        f_frame, _, f_pose, f_raw = front_pending
                        front_pending = None
                        extra = (front_snow.process(f_frame, f_pose, f_raw, ROI) if front_snow is not None
                                 else world_points(f_pose, f_raw, ROI, height_band=(-2.5, 3.3)))
                        if front_lidar.get('fast', True):
                            # 12/15 프레임 드랍 대응: 전방 점은 추적에만 더한다. 노면·가림·도색·시야 확인은
                            # 12/15 이전처럼 주 LiDAR 점만 쓴다(점마다 도는 파이썬 처리가 전방 점 수만큼 늘지 않게).
                            front_extra = extra
                        else:
                            points = list(points) + list(extra)
                        front_profile['packets'] += 1
                        front_profile['points'] += len(extra)
                        front_profile['process_ms'] += (time.perf_counter() - _fp) * 1000
                    front_profile['wait_ms'] += (_fp - _fw) * 1000
                tm_filter = time.perf_counter()
                if road_view is not None:
                    road_view.measure(timestamp, sensor_pose.location, points)
                if north_sight is not None and sensor_pose.location.x > -6. and sensor_pose.location.y < 19.:
                    north_sight.ingest(timestamp, sensor_pose.location, [p for p in points if p[2] > 1.5])
                if use_blind_grid:
                    blind_edge.measure(timestamp, sensor_pose.location, points)
                cloud.append(points)
                if measure_paint:
                    location = sensor_pose.location
                    sensor_xyz = (location.x, location.y, location.z)
                    # 20 Hz에서는 연속 두 패킷이 한 바퀴다. 둘 다 읽어야 좌우 도색을 표시할 수 있다.
                    paint_points.extend(paint_model.measure(points[::paint_stride] if paint_stride > 1 else points, sensor_xyz))
                tracked_points = [p for p in points if (.55 if point_support else .3) < p[2] < 2.3]
                if north_sight and not rear_bike and sensor_pose.location.x > -6.:
                    north_sight.scan_approach(timestamp, tracked_points)
                if front_extra:
                    tracked_points += [p for p in front_extra if (.55 if point_support else .3) < p[2] < 2.3]
                if recorder is not None:
                    recorder.scan(timestamp, tracked_points)
                if presentation_tuning and truck_scene is not None:
                    # 교차로에서 멀리 떨어진 이륜차 반사점을 한 묶음에 모으고, 서쪽 도로에서는 원래 해상도를 사용한다.
                    tracking.support_cell = .52 if sensor_pose.location.x > -8. else .38
                tracking.ingest_points(timestamp, tracked_points)
                if scan_frame == frame:
                    break
                if scan_frame > frame:
                    raise RuntimeError('LiDAR 프레임이 일치하지 않습니다')
            tm_track = time.perf_counter()
            own = snapshot.find(ego.id)
            transform = own.get_transform()
            state = dict(**pose(transform), speed=own.get_velocity().length())
            if update_paint:
                detection = detector.update(now, paint_points, sensor_xyz, state)
                paint_points.clear()
                paint_view = detector.view()
                if detection['status'] in ('both', 'one') and lane_truth is not None:
                    # 평가 전용: 검출한 내 차로 중심(5 m 앞)이 지도 차로 중심에서 벗어난 거리.
                    yaw = math.radians(state['yaw'])
                    ax, ay = state['x'] + 5. * math.cos(yaw), state['y'] + 5. * math.sin(yaw)
                    cl = detection['c0'] + detection['c1'] * 5.
                    error = lane_truth.lateral_error(ax + cl * math.sin(yaw), ay - cl * math.cos(yaw), state['yaw'])
                    if error is not None:
                        paint_errors.append((now, error, detection['status']))
                        paint_view['truth_error_m'] = round(error, 3)
                paint_view['detected_ratio'] = round(detector.detected_frames / detector.frames, 3)
            lane_view = None
            if lanes is not None:
                # 표시·기록 전용. 아래 제어 판단(guard, 속도)은 흐름 차선을 읽지 않는다.
                if tracking.last_update != lane_seen:
                    lane_seen = tracking.last_update
                    lanes.observe(lane_seen, tracking.tracks, (state['x'], state['y']))
                lane_view = lanes.view(now, ego=state)
                if now - lane_evaluated_at >= 1.:
                    lane_evaluated_at = now
                    lane_evaluation = lane_truth.evaluate(lane_view)
                lane_view['evaluation'] = lane_evaluation
                for alert in lane_view['alerts']:
                    lane_alerts.setdefault((alert['id'], alert['kind']), dict(alert, first_s=now, matched_motorcycle=False))
                lane_view['events'] = {kind + '_s': min((a['first_s'] for a in lane_alerts.values() if a['kind'] == kind),
                                                        default=None) for kind in ('center_line', 'wrong_way')}
                if keeper is not None:
                    # 주행 연결: 흐름 차선이 갱신되면 보정 목표를 다시 잡고, 경로를 조금씩 옮긴다.
                    if lanes.last_extract != keeper_planned:
                        keeper_planned = lanes.last_extract
                        keeper.plan(lanes)
                    if detector is not None:
                        paint_override(keeper, detection)   # 도색 차선 > 흐름 차선 > 지도 경로
                    keeper.step(dt)
                    keeper.apply(route)
                    retarget(follower, route)
                if drive_test:
                    info = keeper.at(follower.index) if keeper is not None else dict(kind=None, shift_m=0., target_m=0., active=False)
                    # 평가 전용: 정답 지도 차로 중심에서 자기 차량이 벗어난 거리.
                    error = lane_truth.lateral_error(state['x'], state['y'], state['yaw'])
                    if error is not None and state['speed'] > .3:
                        drive_errors.append((now, error, info['active']))
                    if info['active'] and 'first_active_s' not in result['lane_drive']:
                        result['lane_drive']['first_active_s'] = now
                    lane_view['drive'] = dict(info, mode='follow' if keeper is not None else 'map', map_offset_m=map_offset,
                                              truth_error_m=None if error is None else round(error, 3),
                                              map_route=keeper.map_route(follower.index) if keeper is not None and map_offset else None,
                                              first_active_s=result['lane_drive'].get('first_active_s'))
            tm_lane = time.perf_counter()
            steer, _ = follower.update(state['x'], state['y'], math.radians(state['yaw']), now)
            coverage = observation.evaluate(snapshot.timestamp.elapsed_seconds, state) if observation else None
            hold = coverage is not None and coverage['hold']
            west_straight = (presentation_tuning and route[follower.index].get('road_id') == 4
                             and state['x'] < -10.3 and abs(abs(state['yaw']) - 180.) < 12.)
            speed_limit = exit_speed if west_straight else free_speed
            if continue_to_parking and state['x'] < -3. and abs(state['yaw']) > 135.:
                # 회전이 풀리는 만큼 가속한다. 밴 옆 시야가 가리는 구간은 기존 접근 속도로 제한한다.
                west_straight = True
                turn_limit = free_speed + (abs(state['yaw']) - 135.) * .12
                speed_limit = min(exit_speed, turn_limit)
                if not use_blind_grid and state['x'] > ww.VAN_CENTER_X - 6.:
                    van_x = ww.VAN_CENTER_X
                    braking_room = max(0., state['x'] - (van_x + 6.))
                    speed_limit = min(speed_limit, math.sqrt(5.2**2 + 2*1.9*braking_room))
            early_ids = set()
            edge_slowing = False
            if continue_to_parking and west_straight and not hold:
                cap = blind_edge.limit(now, state, tracking.tracks, speed_limit)
                if cap < speed_limit:
                    edge_slowing = True
                    result.setdefault('side_approach_s', now)
                    speed_limit = cap
                early_ids = entering_ids(state, tracking.tracks, tracking.history, timestamp)
                if early_ids:
                    result.setdefault('side_entry_brake_s', now)
            yield_active = yield_planner is not None and state['x'] > -8.
            yield_ids = yield_planner.handled_ids(tracking.tracks) if yield_active else ()
            decision = guard.update(now, state, tracking.tracks, route, follower.index, speed_limit,
                                    ignore_ids=yield_ids,
                                    early_ids=early_ids,
                                    fresh=not hold,
                                    straight_history=tracking.history if west_walker and west_straight else None,
                                    visibility_points=[p for scan in cloud for p in scan])
            if edge_slowing and not decision['stop']:
                decision['reason'] = '정차 물체 옆 가려진 구간에 감속 접근'
            if hold:
                decision['reason'] = '서쪽 직선 · 전방 LiDAR 관측 확인 중'
            rolling_speed = rolling_target(state, decision, route, follower.index, tracking.tracks) if rolling else 0.
            if point_support:
                rolling_speed = 0.
            if rolling and decision.get('inspection_m_s'):
                rolling_speed = decision['inspection_m_s']
            desired = rolling_speed if decision['stop'] else speed_limit
            curb_approach = decision.get('crosswalk_caution') and not decision['stop']
            if curb_approach:
                desired = min(desired, 1.05)
                decision['reason'] = '횡단보도 가장자리에 물체가 있어 저속 접근'
            curb_cap = desired if curb_approach else None
            yield_cmd = None
            if yield_active:
                # 12/15: 맞은편 고속 물체 → 계속 / 서행 / 맞은편 차로 앞 정지 / 빠져나가기 (yield_planner.py)
                view_blocked = (north_sight is not None and state['x'] > -6.
                                and north_sight.blocked_approach(snapshot.timestamp.elapsed_seconds))
                try:
                    yield_cmd = yield_planner.update(now, state, tracking.tracks, route, follower.index, speed_limit, dt,
                                                     view_blocked=view_blocked)
                except Exception as error:   # 판단기 오류로 시연이 멈추지 않게: 이 틱은 기존 판단만 쓰고 기록한다
                    errors = result.setdefault('yield_errors', [])
                    if len(errors) < 20:
                        errors.append(dict(sim_s=round(now, 2), error=repr(error)))
                        print(f'서행 양보 판단 오류 {now:.2f}초: {error!r} (이 틱은 기존 판단 사용)', flush=True)
            north_caution = False
            north_recovery = False
            north_safety_cap = None
            approach_box = None
            turn_stage = None
            if north_sight is not None and state['x'] > -6.:
                window = conflict_window(route, follower.index, state, 1.)
                if window:
                    north_sight.watch_crossing(now, window, tracking.tracks)
                    approach_box = north_sight.approach_box
                    fast_box = north_sight.imminent_return(
                        snapshot.timestamp.elapsed_seconds, window, state['speed'])
                    # 12/16 합본: 서행 양보 판단기(yield_planner)가 맡는 동안에는 팀원 선제 제동이 판단기 결정을 덮지 않는다
                    # (판단기가 '차로 안에서 빠져나가기'를 고른 경우 차로 안 급정지를 막기 위해). 같이 쓰려면 NORTH_PREBRAKE=1
                    prebrake_ok = yield_cmd is None or os.environ.get('NORTH_PREBRAKE') == '1'
                    if prebrake_ok and (fast_box or snapshot.timestamp.elapsed_seconds < north_sight.yield_until) and not decision['stop']:
                        approach_box = fast_box or approach_box
                        decision = dict(decision, stop=True, reason='맞은편 반사점 빠른 접근 · 선제 제동')
                        desired = 0.
                        turn_stage = 'braking'
                        result.setdefault('north_alert_s', now)
                    if decision['ids'] and decision['stop']:
                        turn_stage = 'braking'
                    elif approach_box is not None and not decision['stop']:
                        turn_stage = 'approaching'
                if (window and desired > 0. and not decision['stop'] and yield_cmd is None
                        and north_sight.blocked_approach(snapshot.timestamp.elapsed_seconds)):
                    # 좁아진 회전 반경에 맞춰 진입 전에만 서서히 속도를 조절한다.
                    if bike_now and not rear_bike and state['x'] > 0. and not north_sight.passage_confirmed:
                        approach_cap = max(2.10, last_target - .45*dt)
                        desired = min(desired, approach_cap)
                    if north_sight.passage_confirmed:
                        north_recovery = True
                        turn_stage = 'passed'
                        decision['reason'] = '맞은편 물체 통과 확인 · 좌회전 속도 회복'
                        result.setdefault('north_passage_recovery_s', now)
                    # 강한 감속은 실제 접근 움직임이 확인된 경우에만 적용한다.
                    elif north_sight.needs_caution(now, require_motion=bike_now):
                        room = window['t_in']   # 1 m/s로 계산한 접근 거리
                        cap = north_sight.crossing_limit(speed_limit, room)
                        if bike_now and room <= 1.1:
                            # 접근이 확인되고 교차 지점까지 여유가 없으면 서행 재가속을 막는다.
                            decision = dict(decision)
                            desired = 0.
                            turn_stage = 'braking'
                            decision['reason'] = '맞은편 물체 접근 · 교차 지점 앞 정지'
                            if approach_box is not None:
                                decision['ids'] = [approach_box['id']]
                            decision['stop'] = True
                        elif desired > cap:
                            north_safety_cap = north_sight.crossing_safety_limit(desired, room)
                            desired = cap
                            north_caution = True
                            turn_stage = turn_stage or ('approaching' if bike_now else 'occluded')
                            decision['reason'] = ('맞은편 물체 접근 감지 · 좌회전 감속' if bike_now or approach_box is not None
                                                  else '북쪽 시야 가림 · 좌회전 진입 감속')
                            result.setdefault('north_occlusion_slow_s', now)
            clear_go = None
            if clear_through is not None and state['x'] > -8.:
                # 12/15 늦은 출발: 지금 서면 맞은편 고속 물체의 길을 막는 경우, 가속해 빠져나가는 편이 안전하면 그렇게 한다.
                clear_go = clear_through.update(now, state, tracking.tracks, route, follower.index,
                                                bool(decision['stop']) or desired == 0., speed_limit)
                if clear_go == 0.:
                    clear_go = None
                    if desired > 0.:
                        decision = dict(decision, stop=True, reason='맞은편 고속 물체 · 지금 서야 길을 막지 않음')
                        desired = 0.
                        turn_stage = 'braking'
                        result.setdefault('clear_through_stop_s', round(now, 2))
                elif clear_go is not None:
                    decision = dict(decision, stop=False, reason='맞은편 고속 물체 · 서면 길을 막아 교차 구간을 빠져나감')
                    desired = clear_go
                    north_caution = False
                    turn_stage = 'clearing'
                    result.setdefault('clear_through_s', round(now, 2))
            yield_go = yield_slow = False
            if yield_cmd is not None:
                mode = yield_cmd['mode']
                if mode == 'go':
                    if not decision['stop']:
                        desired, yield_go = yield_cmd['speed'], True
                        north_caution = False
                        turn_stage = 'clearing'
                        decision = dict(decision, reason=yield_cmd['reason'])
                        result.setdefault('yield_go_s', round(now, 2))
                elif mode == 'keep':
                    if not decision['stop'] and desired > 0.:
                        decision = dict(decision, reason=yield_cmd['reason'])
                else:
                    cap = yield_cmd['speed']
                    if mode in ('crawl', 'caution'):
                        cap = max(cap, last_target - yield_planner.cap_decel * dt)   # 서행은 부드럽게 줄인다
                    if cap < desired or (cap == 0. and desired == 0.):
                        desired = min(desired, cap)
                        decision = dict(decision, reason=yield_cmd['reason'],
                                        ids=sorted(set(decision['ids']) | set(yield_cmd['ids'])))
                        if desired == 0.:
                            decision['stop'] = True
                            turn_stage = 'braking'
                            result.setdefault('yield_stop_s', round(now, 2))
                        else:
                            yield_slow = True
                            turn_stage = turn_stage or 'approaching'
                            result.setdefault('yield_slow_s', round(now, 2))
            accelerating_from_stop = False
            if rolling:
                if desired == 0.:
                    clear_to_move_since = None
                elif last_target == 0.:
                    if clear_to_move_since is None:
                        clear_to_move_since = now
                    restart_wait = 0. if quick_restart and not decision['stop'] else .30
                    if now-clear_to_move_since < restart_wait:
                        desired = 0.
                accelerating_from_stop = (quick_restart and not decision['stop'] and clear_to_move_since is not None
                                          and now - clear_to_move_since <= 1.)
                acceleration = 2.25 if west_straight else 1.5
                if accelerating_from_stop:
                    acceleration = 3.0 if west_straight else 2.7
                elif north_recovery:
                    acceleration = 2.4
                if clear_go is not None:
                    acceleration = clear_through.accel
                if yield_go:
                    acceleration = yield_planner.go_accel
                ramp_target = last_target + acceleration*dt
                if accelerating_from_stop and last_target == 0.:
                    ramp_target = max(.75, ramp_target)
                if north_caution:
                    desired = min(north_safety_cap, max(desired, last_target - 1.35*dt))
                desired = min(desired, ramp_target)
                last_target = desired
            stopping = desired == 0.
            low_speed = (decision['stop'] or curb_approach or north_caution or yield_slow) and not stopping
            rolling_seconds += dt if low_speed and state['speed'] >= .1 else 0.
            stopped_seconds += dt if stopping and state['speed'] < .1 else 0.
            speed_error = desired - state['speed']
            initial_throttle = .16 if accelerating_from_stop and state['speed'] < .65 and speed_error > .30 else 0.
            throttle = min(.56 if west_straight else .42, .42*speed_error + initial_throttle) if speed_error > 0 else 0.
            if (clear_go is not None or yield_go) and speed_error > 0:
                throttle = min(.8, .42*speed_error + .2)   # 12/15: 빠져나가는 동안은 계산한 가속(3 m/s²)이 나오도록 페달 상한을 올린다
            brake = 1. if stopping else min(.7 if rolling else .55, max(0., -.3*speed_error))
            if north_caution and not bike_now:
                brake = north_sight.approach_brake(state['speed'], desired, last_brake, dt)
            ego.apply_control(carla.VehicleControl(steer=steer, throttle=throttle, brake=brake))
            last_brake = brake
            tm_control = time.perf_counter()
            visual_frame = wait_frames + i - 1
            draw_snow(visual_frame, visual_frame * dt, camera)
            preview_position = dict(state, ground_z=route[follower.index]['z']) if presentation_tuning else state
            preview.draw(now, route, follower.index, preview_position, 'stop' if stopping else 'slow' if low_speed else 'drive',
                         tracks=tracking.tracks, focus_ids=decision['ids'], show_context=motorcycle and (snow is None or point_support),
                         context_min_hits=2 if presentation_tuning else 3 if point_support else 1 if enter_overtake else 2,
                         compact_context=point_support,
                         projection_time=snapshot.timestamp.elapsed_seconds, approach_box=approach_box)
            if road_view is not None:
                road_view.draw(now, snapshot.timestamp.elapsed_seconds, route, follower.index, state)
            tm_draw = time.perf_counter()
            if stopping != was_stopped:
                result['events'].append(dict(sim_s=now, stop=stopping, ids=decision['ids']))
                was_stopped = stopping
            actual_stop |= stopping and state['speed'] < .1

            states = [pose(snapshot.find(actor.id).get_transform()) for actor in pawns]
            polygons = [body(actor, p) for actor, p in zip(pawns, states)]
            if recorder is not None:
                names = {actor.id: name for name, actor in owned}
                recorder.truth(snapshot.timestamp.elapsed_seconds, state,
                               [(names.get(actor.id, '?'), actor, st) for actor, st in zip(pawns[1:], states[1:])])
            if truck_scene is not None:
                # 다음 칸 오토바이 판단 재료(우리 차 상태·저속 접근 상한, 보행자 차체)
                prev.update(ego=dict(state), ego_poly=polygons[0],
                            walker_poly=None if west_walker else polygons[crossing_index],
                            west_poly=polygons[crossing_index] if west_walker else None, ego_target=desired,
                            cap_speed=curb_cap, cap_until_s=cap_until_s if curb_cap is not None else None)
                if result.get('ego_center_line_s') is None and min(x for x, _ in polygons[0]) <= 0.:
                    result['ego_center_line_s'] = now
                if result.get('bike_line_s') is None and truck_scene.front_y() >= truck_scene.stop_y:
                    result['bike_line_s'] = now
            if turn is not None:
                truck_poly = polygons[pawns.index(truck)]
                truck_state = states[pawns.index(truck)]
                truck_gap = polygon_distance(polygons[0], truck_poly)
                result['minimum_truck_gap_m'] = min(result.get('minimum_truck_gap_m', math.inf), truck_gap)
                truck_frames.append(dict(sim_s=round(now, 3), truck_state=('wait' if turn.start_s is None else
                                                                          'stop' if turn.stopped_s is not None else 'move'),
                                         truck_x=round(truck_state['x'], 3), truck_y=round(truck_state['y'], 3),
                                         truck_yaw=round(truck_state['yaw'], 2), truck_speed_m_s=round(turn.v, 3),
                                         bike_rear_y=round(truck_scene.front_y() - truck_scene.moto_len, 3),
                                         ego_x=round(state['x'], 3), ego_y=round(state['y'], 3),
                                         ego_speed_m_s=round(state['speed'], 3), ego_truck_gap_m=round(truck_gap, 3),
                                         space_requested=request_launch))
            if west_eval is not None:
                # 서쪽 도로 밴 앞 보행자 평가: LiDAR 후보가 보행자 차체 0.35 m 안이면 관측, 그 후보가 위험 판단에 들면 위험
                walker_state = states[crossing_index]
                walker_poly = polygons[crossing_index]
                seen = risk = False
                for track in nearby_tracks(tracking.tracks, walker_poly, .35):
                    lo, hi = track['lo'], track['hi']
                    box = [lo[:2], (hi[0], lo[1]), hi[:2], (lo[0], hi[1])]
                    if polygon_distance(box, walker_poly) < .35:
                        seen = True
                        risk |= track['id'] in decision['ids']
                walker_gap = polygon_distance(polygons[0], walker_poly)
                west_eval.update(now, (walker_state['x'], walker_state['y']), control.speed, seen, risk, brake,
                                 state['speed'], state['x'], walker_gap)
                minimum_walker_gap = result['minimum_walker_gap_m']
                result['minimum_walker_gap_m'] = walker_gap if minimum_walker_gap is None else min(minimum_walker_gap, walker_gap)
                walker_frames.append(dict(sim_s=now, walker_x=walker_state['x'], walker_y=walker_state['y'],
                                          input_speed_m_s=control.speed, input_x=control.direction.x,
                                          input_y=control.direction.y, space_requested=request_launch,
                                          ego_x=state['x'], ego_y=state['y'], ego_speed_m_s=state['speed'],
                                          brake=brake, walker_gap_m=walker_gap, walker_seen=seen, walker_risk=risk,
                                          control_reason=decision['reason']))
            elif crossing_index is not None:
                # 횡단보도 보행자(W1) 평가
                walker_state = states[crossing_index]
                crosswalk_clear = walker_state['x'] <= CROSSWALK_FAR_SIDE_X
                if manual_crosswalk:
                    walker_gap = polygon_distance(polygons[0], polygons[crossing_index])
                    minimum_walker_gap = result['minimum_walker_gap_m']
                    result['minimum_walker_gap_m'] = walker_gap if minimum_walker_gap is None else min(minimum_walker_gap, walker_gap)
                    walker_frames.append(dict(sim_s=now, walker_x=walker_state['x'], walker_y=walker_state['y'],
                                              input_speed_m_s=control.speed, input_x=control.direction.x,
                                              input_y=control.direction.y, space_requested=request_launch,
                                              ego_x=state['x'], ego_y=state['y'], ego_speed_m_s=state['speed'],
                                              brake=brake, walker_gap_m=walker_gap, control_reason=decision['reason']))
                if crosswalk_clear and result['first_crosswalk_completed_s'] is None:
                    result['first_crosswalk_completed_s'] = now
                    overtake_message = ''
                if (snow is not None and result['first_crosswalk_completed_s'] is not None
                        and snow['crossing_risk_during_brake_s'] is not None and snow['resumed_after_crosswalk_s'] is None
                        and state['speed'] > .15 and brake <= .1):
                    snow['resumed_after_crosswalk_s'] = now
                if (snow is not None or manual_crosswalk) and result['first_crosswalk_completed_s'] is None:
                    walker_poly = polygons[crossing_index]
                    for track in tracking.tracks:
                        if not track['observed']:
                            continue
                        lo, hi = track['lo'], track['hi']
                        box = [lo[:2], (hi[0], lo[1]), hi[:2], (lo[0], hi[1])]
                        if polygon_distance(box, walker_poly) >= .35:
                            continue
                        if snow is not None and snow['crossing_observed_s'] is None:
                            snow['crossing_observed_s'] = now
                        if track['id'] in decision['ids']:
                            if snow is not None:
                                if snow['crossing_risk_s'] is None:
                                    snow['crossing_risk_s'] = now
                                if brake > .1 and snow['crossing_risk_during_brake_s'] is None:
                                    snow['crossing_risk_during_brake_s'] = now
                            if (manual_crosswalk and brake > .1 and result['first_input_s'] is not None
                                    and result['walker_brake_s'] is None):
                                result['walker_brake_s'] = now
                if (manual_crosswalk and crosswalk_clear and result['walker_brake_s'] is not None
                        and result['walker_resume_s'] is None and state['speed'] > .5 and brake <= .1):
                    result['walker_resume_s'] = now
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
                if lane_view is not None and abs(bike_location.y) > 10.6:
                    # 평가 전용: CARLA 위치로 본 오토바이의 중앙선(x=0) 침범 시각과 흐름 차선 경고를 맞춘다.
                    truth_events = result.setdefault('flow_lanes_truth', dict(motorcycle_touch_center_s=None,
                                                                             motorcycle_center_left_s=None))
                    if truth_events['motorcycle_touch_center_s'] is None and min(x for x, _ in bike_poly) < 0.:
                        truth_events['motorcycle_touch_center_s'] = now
                    if truth_events['motorcycle_center_left_s'] is None and bike_location.x < 0.:
                        truth_events['motorcycle_center_left_s'] = now
                    for alert in lane_view['alerts']:
                        if math.hypot(alert['x'] - bike_location.x, alert['y'] - bike_location.y) < 1.5:
                            lane_alerts[(alert['id'], alert['kind'])]['matched_motorcycle'] = True
                if result['north_clear_s'] is None and all(min(y for _,y in pp) > 10.6
                                                           for actor,pp in zip(pawns,polygons) if actor.id in north_ids):
                    result['north_clear_s'] = now
                first_after_enter = bike_in_motion and result['motorcycle_observed_after_enter_s'] is None
                if bike_in_motion:
                    gap = polygon_distance(polygons[0], bike_poly)
                    prior_gap = result['motorcycle_min_gap_after_enter_m']
                    result['motorcycle_min_gap_after_enter_m'] = gap if prior_gap is None else min(prior_gap, gap)
                    southbound = truck_scene is not None
                    if ('bike_pass_ego_s' not in result and last_bike_location is not None
                            and ((last_bike_location.y < state['y'] <= bike_location.y) if southbound
                                 else (last_bike_location.y > state['y'] >= bike_location.y))
                            and abs(bike_location.x - state['x']) < (8. if southbound else 5.)):
                        result['bike_pass_ego_s'] = now
                        result['motorcycle_gap_at_pass_m'] = gap
                if result['motorcycle_observed'] is None or first_after_enter:
                    for track in nearby_tracks(tracking.tracks, bike_poly, .35):
                        lo,hi=track['lo'],track['hi']
                        box=[lo[:2],(hi[0],lo[1]),hi[:2],(lo[0],hi[1])]
                        if polygon_distance(box,bike_poly)<.35:
                            if result['motorcycle_observed'] is None:
                                result['motorcycle_observed'] = dict(sim_s=now, track_id=track['id'])
                            if first_after_enter:
                                result['motorcycle_observed_after_enter_s'] = now
                            break
                if last_bike_location is not None:
                    speed_kmh = bike_location.distance(last_bike_location)*3.6/dt
                    # 트럭 장면은 예약 뒤 트럭 뒤로 천천히 다가가는 것(출발 전)을 실제 출발로 세지 않음
                    if speed_kmh > 5. and result['motorcycle_launch_s'] is None and (truck_scene is None or bike_in_motion):
                        result['motorcycle_launch_s'] = now
                        if enter_overtake:
                            print(f'오토바이 실제 출발 {now:.2f}초', flush=True)
                    result['motorcycle_peak_kmh'] = max(result['motorcycle_peak_kmh'] or 0., speed_kmh)
                last_bike_location = bike_location
            ego_gap = min(polygon_distance(polygons[0], poly) for poly in polygons[1:])
            minimum = min(minimum, ego_gap)
            if rear_moto is not None and rear_release_s is not None and now > rear_release_s:
                rb = result['rear_bike']
                gap = polygon_distance(polygons[0], polygons[pawns.index(rear_moto)])
                rb['min_gap_ego_m'] = round(gap if rb['min_gap_ego_m'] is None else min(rb['min_gap_ego_m'], gap), 3)
            for a, b in combinations(range(1, len(pawns)), 2):
                if truck_scene is not None and {pawns[a].id, pawns[b].id} == {truck.id, bike.id}:
                    continue        # 오토바이가 트럭 옆을 0.3~0.8 m 로 일부러 스쳐 지나감(배경 간격 중단에서 제외)
                if van is not None and {pawns[a].id, pawns[b].id} == {van.id, crossing.id}:
                    continue        # 보행자가 정차 밴 바로 앞에 숨어 있음(사람 조작, 자율차 안전과 무관)
                if abs(states[a]['x']-states[b]['x']) < 8 and abs(states[a]['y']-states[b]['y']) < 8:
                    background_minimum = min(background_minimum, polygon_distance(polygons[a], polygons[b]))
            while not hits.empty():
                hit = hits.get()
                if hit['actor'].startswith('W') and hit['other'].startswith('static.'):
                    continue
                if van is not None and ((hit['actor'] == 'W1' and hit['other'] == van.type_id)
                                        or (hit['actor'] == 'V' and hit['other'].startswith('walker.'))):
                    result.setdefault('walker_van_contacts', []).append(hit)   # 보행자가 밴에 닿음(기록만)
                    continue
                result['collisions'].append(hit)
            measurement = dict(current_gap_m=ego_gap, min_body_gap_m=minimum, gap_threshold_m=.5)
            if use_blind_grid:
                measurement['blind_grid'] = blind_edge.latest
            if road_view is not None:
                measurement['road_occupancy'] = road_view.latest
            if observation is not None:
                measurement['forward_lidar_coverage'] = coverage
                walker_xy = [states[crossing_index][k] for k in ('x', 'y')]
                bike_xy = [states[bike_index][k] for k in ('x', 'y')] if bike_in_motion else None
                try:
                    observation.record(now, snapshot.timestamp.elapsed_seconds, state, follower.index,
                                       walker_xy, bike_xy, bool(control.speed), request_launch, stopping,
                                       coverage, snow['mode'] if snow else None)
                except OSError as error:
                    result.setdefault('recording_errors', []).append(f'공간 기록 저장: {error}')
                    try:
                        observation.close()
                    except OSError as close_error:
                        result['recording_errors'].append(f'공간 기록 닫기: {close_error}')
            if snow_lidar is not None:
                measurement.update(snow_lidar.monitor_fields())
                measurement['first_crosswalk_completed_s'] = result['first_crosswalk_completed_s']
            if enter_overtake:
                for key in ('enter_s', 'motorcycle_launch_s', 'motorcycle_observed_after_enter_s', 'motorcycle_risk_after_enter_s',
                            'motorcycle_brake_s', 'motorcycle_target_gap_m', 'motorcycle_min_gap_after_enter_m',
                            'motorcycle_gap_at_pass_m', 'bike_pass_ego_s'):
                    measurement[key] = result.get(key)
                if truck_scene is not None:
                    for key in ('bike_line_s', 'ego_center_line_s', 'planned_launch_s'):
                        measurement[key] = result.get(key)
            if manual_crosswalk:
                if west_eval is not None and west_eval.entered_s is not None and west_eval.returned_s is None:
                    step = '밴 앞 보행자 차도 진입 · 자율차 대응 확인'
                elif west_eval is not None and west_eval.returned_s is not None and west_eval.resume_s is None \
                        and west_eval.brake_s is not None:
                    step = '보행자 복귀 · 자율차 재출발 확인'
                elif west_eval is not None and state['x'] < -10.3:
                    step = ('트럭 우회전 중 · ' if turn is not None and turn.start_s is not None and turn.turned_s is None
                            else '') + '서쪽 도로 · 밴 앞 보행자는 방향키로'
                elif turn is not None and turn.turned_s is not None:
                    step = '트럭 서쪽 도로 진입 · 우리 차 좌회전 완료'
                elif turn is not None and turn.start_s is not None:
                    step = '트럭 우회전 중 · 우리 차 뒤에서 서쪽 도로로'
                elif result.get('bike_pass_ego_s') is not None:
                    step = '오토바이 통과 · 자율차 좌회전 확인'
                elif bike_in_motion:
                    step = '트럭 뒤 오토바이 접근 중' if truck_scene is not None else '오토바이 추월 중'
                elif truck_scene is not None:
                    step = overtake_message or ('Space로 트럭 뒤 오토바이 바로 출발' if bike_now else
                                                '오토바이 출발 대기 · 우리 차 중앙선 진입에 맞춤' if truck_scene.armed_s is not None
                                                else 'Space로 트럭 뒤 오토바이 출발 (횡단은 선택)')
                elif west_eval is not None:
                    step = overtake_message or 'Space로 우리 뒤 오토바이 출발(교차로 들어가기 전)'
                else:
                    step = overtake_message or ('횡단 완료 · Space로 오토바이 요청' if crosswalk_clear else '방향키로 횡단보도를 건너세요')
                measurement['demo_step'] = step
                measurement.update(first_input_s=result['first_input_s'],
                                   walker_brake_s=result['walker_brake_s'], walker_resume_s=result['walker_resume_s'],
                                   first_crosswalk_completed_s=result['first_crosswalk_completed_s'])
                if west_eval is not None:
                    measurement.update(walker_brake_s=west_eval.brake_s, walker_resume_s=west_eval.resume_s,
                                       walker_seen_s=west_eval.first_seen_s, walker_seen_dx_m=west_eval.first_seen_dx_m,
                                       walker_blind_spot_held=west_eval.seen_early_frames == 0)
                if turn is not None:
                    measurement.update(truck_turn_start_s=turn.start_s, truck_turned_s=turn.turned_s,
                                       truck_speed_m_s=round(turn.v, 2))
            tm_eval = time.perf_counter()
            monitor.publish(
                dict(**state, frame=frame, sim_s=now, speed_m_s=state['speed'], target_speed_m_s=desired,
                     brake=brake, throttle=throttle, steer=steer,
                     state='위험 정지' if stopping else '저속 접근' if low_speed else '주행',
                     sensor_reason='교차 차량과 간격을 두고 저속 접근'
                     if low_speed and not (curb_approach or north_caution) and not decision.get('inspection_m_s') else decision['reason']),
                lambda: [p for scan in cloud for p in scan if p[2] > .3], tracking.tracks, route, follower.index,
                decision=dict(active=decision['stop'], ids=decision['ids'], kind='traffic', label='교차로 위험',
                              mode='slow' if low_speed else 'stop', turn_stage=turn_stage,
                              approach_box=approach_box),
                evaluation=measurement, projection_time=snapshot.timestamp.elapsed_seconds,
                extra={k: v for k, v in (('lanes', lane_view), ('paint', paint_view),
                                         ('vehicle_boxes', preview.vehicle_overlays(snapshot.timestamp.elapsed_seconds,
                                                                                   moving_only=paint_lanes and not manual_crosswalk)
                                          if preview.stabilize_traffic else None)) if v is not None} or None)
            marks = (tm_start, tm_input, tm_tick, tm_raw, tm_filter, tm_track, tm_lane,
                     tm_control, tm_draw, tm_eval, time.perf_counter())
            timing_rows.append((round(now,3),round(state['x'],3),round(state['speed'],3),
                                round(pacer.samples[-1],2) if pacer.samples else '',
                                *(round(1000*(b-a),2) for a,b in zip(marks, marks[1:])), round(gc_busy[0], 2)))
            if contact_stop_only:
                # 12/15 늦은 출발: 0.5 m 근접은 기록만 하고 주행을 계속한다. 충돌 센서 이벤트나 차체 겹침(간격 0)일 때만 멈춘다.
                # 오토바이·트럭은 물리를 끄고 위치로 움직이므로 충돌 센서가 울리지 않을 수 있어 차체 겹침도 충돌로 본다.
                if min(ego_gap, background_minimum) < .5 and result.get('near_miss') is None:
                    result['near_miss'] = dict(sim_s=round(now, 2), gap_m=round(min(ego_gap, background_minimum), 3))
                    print(f'근접 {now:.2f}초 · 간격 {min(ego_gap, background_minimum):.2f} m (기록만, 주행 계속)', flush=True)
                if min(ego_gap, background_minimum) <= 0. and not result['collisions']:
                    result['collisions'].append(dict(actor='A', frame=frame, other='차체 겹침(간격 0)'))
                if result['collisions']:
                    result['outcome'] = 'collision'
                    break
            elif result['collisions'] or min(ego_gap, background_minimum) < .5:
                result['outcome'] = 'near' if not result['collisions'] else 'collision'
                break
            # 주행 연결 시험은 좌회전 뒤 서쪽 직선 구간에서 차로 유지까지 보도록 더 간다.
            # 서쪽 보행자 장면은 밴 앞 보행자 구간을 지날 때까지(x < -40) 보고, 트럭이 우회전 중이면 다 들어갈 때까지
            # (최대 4 m 더) 본다. Space 를 누르지 않아 오토바이가 나오지 않았으면 트럭은 그대로 서 있음.
            done_x = -30. if drive_test else ww.DONE_X if west_walker else -16.
            if state['x'] < done_x and (turn is None or turn.turned_s is not None or truck_scene.release_s is None
                                        or state['x'] < done_x - 4.):
                result['outcome'] = 'completed'
                break
        result['tick_spacing'] = pacer.report()
        gc.enable()   # 주차 구간 등 이후는 예전처럼 자동 GC
        result['gc'] = {k: round(v, 2) if isinstance(v, float) else v for k, v in gc_stats.items()}
        # 구간별 병목 확인용. 주행 중 파일 쓰기가 측정값에 섞이지 않게 한 번에 저장한다.
        with (out/'frame_times.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow('sim_s x_m speed_m_s interval_ms input wait server filter tracking lanes control draw evaluation monitor gc_ms'.split())
            writer.writerows(timing_rows)
        if input_profile:
            with (out/'input_profile.csv').open('w', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow('sim_s walker_ui_ms truck_scene_ms apply_batch_sync_ms rest_ms'.split())
                writer.writerows(input_profile)
        if lanes is not None:
            lanes.last_extract = -math.inf
            final_lanes = lanes.view(now, ego=state)
            result['flow_lanes'] = dict(lanes.summary(), evaluation=lane_truth.evaluate(final_lanes),
                                        alerts=sorted(lane_alerts.values(), key=lambda alert: alert['first_s']))
        def spread(values):
            ordered = sorted(abs(v) for v in values)
            if not ordered:
                return None
            return dict(frames=len(ordered), median_m=round(median(ordered), 3),
                        p90_m=round(ordered[int(.9 * (len(ordered) - 1))], 3), max_m=round(ordered[-1], 3),
                        mean_signed_m=round(sum(values) / len(values), 3))
        if detector is not None:
            result['paint_lanes'].update(frames=detector.frames, detected_frames=detector.detected_frames,
                                         center_error=spread([e for _, e, _ in paint_errors]),
                                         center_error_both=spread([e for _, e, s in paint_errors if s == 'both']))
        if drive_test:
            def spread(values):
                ordered = sorted(abs(v) for v in values)
                if not ordered:
                    return None
                return dict(frames=len(ordered), median_m=round(median(ordered), 3),
                            p90_m=round(ordered[int(.9 * (len(ordered) - 1))], 3), max_m=round(ordered[-1], 3),
                            mean_signed_m=round(sum(values) / len(values), 3))
            result['lane_drive'].update(
                scope='CARLA 지도 차로 중심과 비교(평가 전용) · 교차로 안·정지 중 제외 · 왼쪽 +',
                all=spread([e for _, e, _ in drive_errors]),
                lidar_active=spread([e for _, e, active in drive_errors if active]),
                map_only=spread([e for _, e, active in drive_errors if not active]),
                disagreements=keeper.disagreements if keeper is not None else None)
            with (out / 'lane-drive-errors.csv').open('w', encoding='utf-8', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['sim_s', 'lateral_error_m', 'lidar_lane_active'])
                writer.writerows([(round(t, 3), round(e, 4), int(a)) for t, e, a in drive_errors])
        result.update(min_body_gap_m=minimum if math.isfinite(minimum) else None,
                      minimum_background_gap_m=background_minimum if math.isfinite(background_minimum) else None,
                      actual_stop=actual_stop, duration_s=now, rolling_seconds=rolling_seconds,
                      stopped_seconds=stopped_seconds, driving_wall_s=round(time.monotonic()-started_wall, 3))
        if walker_ui is not None and hasattr(walker_ui, 'camera_summary'):
            result['walker_camera'] = walker_ui.camera_summary(result['driving_wall_s'])
        if clear_through is not None:
            result['clear_through_events'] = clear_through.events[:200]
        if yield_planner is not None:
            result['yield_events'] = yield_planner.events[:300]
            result['yield_stats'] = yield_planner.stats
            if os.environ.get('YIELD_DEBUG') == '1':
                result['yield_debug'] = yield_planner.debug
        if front_lidar_actor is not None and front_profile['packets']:
            n = front_profile['packets']
            # main_thread_ms: 주 루프가 전방 점을 기다리거나 처리한 시간(작업 프로세스면 결과 받는 시간만)
            processing = dict(packets=n, mean_main_thread_ms=round((front_profile['wait_ms'] + front_profile['process_ms']) / n, 2),
                              mean_points=round(front_profile['points'] / n, 1))
            if front_fast is not None:
                fs = front_fast.stats
                m = max(1, fs.get('packets', 0))
                processing.update(parallel=fs.get('parallel'), worker_packets=fs.get('packets'),
                                  **{f'mean_{k}': round(fs.get(k, 0.) / m, 2)
                                     for k in ('snow_ms', 'filter_ms', 'support_ms', 'processing_total_ms')},
                                  snow_points=fs.get('snow_points'), snow_points_in_band=fs.get('snow_points_in_band'),
                                  removed_snow_points=fs.get('removed_snow_points'), voxel_dropped=fs.get('voxel_dropped'))
            result['front_lidar']['processing'] = processing
        if front_lidar_actor is not None and front_lidar_actor.is_alive:
            front_lidar_actor.stop()   # 교차로 구간이 끝나면 전방 LiDAR 수신을 멈춘다(주차 구간은 기존 LiDAR만 사용)
        if front_fast is not None:
            front_fast.close()
        if continue_to_parking:
            result['intersection_outcome'] = result['outcome']
            if result['intersection_outcome'] == 'completed':
                from yongam_height_clearance_trial import ParkingHandoff, run_case

                result['outcome'] = 'error'
                crossing.apply_control(carla.WalkerControl(speed=0.))
                if walker_ui is not None:
                    if hasattr(walker_ui, 'camera'):
                        walker_ui.camera.stop()
                    walker_ui.close()
                    walker_ui = None
                parking_output = out / 'parking'
                parking_output.mkdir()
                print('교차로와 보행자 구간 통과 · 같은 차량으로 주차 차단봉에 접근합니다.', flush=True)
                handoff = ParkingHandoff(ego, lidar.id, scans, hits, rotation_hz, now, exit_speed, geometry, parked_cars, paint_model,
                                         snow_lidar=snow_lidar, falling_snow=falling_snow)
                parking = run_case(client, world, parking_output, 'auto', True, lambda **_: None,
                                   True, handoff=handoff, monitor=monitor)
                result['parking'] = {k: v for k, v in parking.items() if k != 'profile'}
                result['parking']['summary'] = 'parking/auto/summary.json'
                result['collisions'].extend(parking['collisions'])
                result['outcome'] = ('completed' if parking['verified'] else
                                     'collision' if parking['collisions'] else 'timeout')
                result['total_duration_s'] = round(now + parking['duration_s'], 3)
    finally:
        gc.enable()
        if gc_watch in gc.callbacks:
            gc.callbacks.remove(gc_watch)
        if front_fast is not None:
            front_fast.close()   # 오류로 끝나도 전방 LiDAR 작업 프로세스를 정리한다(이미 닫혔으면 아무것도 안 함)
        if road_view is not None:
            result['road_occupancy'] = road_view.summary()
        if observation is not None and observation.stream is not None:
            try:
                observation.close()
                result['space_replay'] = dict(file='space-replay.jsonl.gz', packets=observation.count,
                                              forward_guard=forward_guard)
            except OSError as error:
                result.setdefault('recording_errors', []).append(f'공간 기록 닫기: {error}')
        if recorder is not None:
            recorder.close()
        if lanes is not None and lanes.log:
            lanes.log.close()
        if walker_ui:
            walker_ui.close()
        if walker_frames:
            try:
                with (out/'manual_input.csv').open('w', encoding='utf-8', newline='') as f:
                    writer = csv.DictWriter(f, fieldnames=walker_frames[0].keys())
                    writer.writeheader()
                    writer.writerows(walker_frames)
            except OSError as error:
                result.setdefault('recording_errors', []).append(f'보행자 조작 저장: {error}')
        if truck_frames:
            try:
                with (out/'truck_motion.csv').open('w', encoding='utf-8', newline='') as f:
                    writer = csv.DictWriter(f, fieldnames=truck_frames[0].keys())
                    writer.writeheader()
                    writer.writerows(truck_frames)
            except OSError as error:
                result.setdefault('recording_errors', []).append(f'트럭 움직임 저장: {error}')
        if monitor:
            status = {'error':'시연 오류','timeout':'시간 제한 · 좌회전 미완료','near':'간격 기준 중단',
                      'collision':'충돌 이벤트','completed':'좌회전 완료','cancelled':'시연 취소'}[result['outcome']]
            if result.get('intersection_outcome') == 'completed':
                if result['outcome'] == 'completed':
                    status = '후진 주차 완료'
                elif result['outcome'] == 'timeout':
                    status = '주차장 진입 미확인'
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
        if truck_scene is not None:
            result['truck_bike'] = truck_scene.summary()
            result['launch_requests'] = truck_scene.requests
            # 목표: 오토바이가 우리 차 앞끝 중앙선 진입 0~1 초 전에 정지선 통과(truck_bike.params.line_offset_s)
            result['meet_target_s'] = truck_scene.p['line_offset_s']
            reveal = truck_scene.reveal or {}
            if result.get('bike_line_s') is not None:
                if result.get('ego_center_line_s') is not None:
                    # 실제 차이. 우리 차가 오토바이를 보고 서면 그만큼 커짐(자율차 반응 포함)
                    result['meet_offset_s'] = round(result['bike_line_s'] - result['ego_center_line_s'], 3)
                if reveal.get('target_line_s') is not None:
                    # 장면 실행 정확도: 보이기 시작할 때 정한 목표 시각 대비 오토바이 정지선 통과 오차
                    result['bike_line_error_s'] = round(result['bike_line_s'] - reveal['target_line_s'], 3)
            if result.get('ego_center_line_s') is not None and reveal.get('ego_center_pred_s') is not None:
                # 오토바이가 보인 뒤 우리 차가 예상보다 늦게 중앙선에 닿은 시간(+ = 양보·감속)
                result['ego_delay_after_reveal_s'] = round(result['ego_center_line_s'] - reveal['ego_center_pred_s'], 3)
            if turn is not None:
                result['truck_turn_detail'] = turn.summary()
                if 'minimum_truck_gap_m' in result:
                    result['minimum_truck_gap_m'] = round(result['minimum_truck_gap_m'], 3)
            if bike_now:
                result['meet_target_s'] = None                 # 사람이 정한 시각이라 목표 차이 없음(meet_offset_s 는 실제 값)
        if west_eval is not None:
            result['west_walker'] = west = west_eval.summary()
            result.update(walker_brake_s=west['brake_s'], walker_resume_s=west['resume_s'])
        summary = out / 'summary.json'
        pending_summary = summary.with_suffix('.json.tmp')
        pending_summary.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        pending_summary.replace(summary)
        if enter_overtake and snow is None and truck_scene is None:
            try:
                collect(out.parent)
            except (OSError, ValueError) as error:
                print(f'그래프용 CSV 갱신 실패 · 원본은 {summary}에 저장했습니다 · {error}', file=sys.stderr)
    print(json.dumps(result, ensure_ascii=False), flush=True)
    return result


CPU_PINNING = {}


def pin_performance_cores():
    """12/15 프레임 드랍 대응: 성능 코어와 저전력 코어가 섞인 CPU(예: 이 노트북 Core Ultra 5 226V, 0~3번 4.5 GHz,
    4~7번 3.5 GHz)에서 시연 프로세스를 가장 빠른 코어에 묶는다. 이후 만드는 스레드와 전방 LiDAR 작업 프로세스도 따른다.
    모든 코어가 같거나 정보를 읽을 수 없으면 아무것도 하지 않는다. 끄려면 PIN_PCORES=0.
    CARLA 서버나 다른 프로그램, 시스템 설정은 건드리지 않는다(이 프로세스의 실행 코어만 정함).
    """
    if os.environ.get('PIN_PCORES', '1') != '1' or not hasattr(os, 'sched_setaffinity'):
        return {}
    try:
        allowed = sorted(os.sched_getaffinity(0))
        top = {cpu: int(Path(f'/sys/devices/system/cpu/cpu{cpu}/cpufreq/cpuinfo_max_freq').read_text())
               for cpu in allowed}
    except (OSError, ValueError):
        return {}
    fastest = max(top.values())
    chosen = [cpu for cpu in allowed if top[cpu] == fastest]
    if len(chosen) == len(allowed) or len(chosen) < 2:
        return {}
    os.sched_setaffinity(0, chosen)
    print(f'시연 프로세스를 성능 코어 {chosen}에 묶음(최대 {fastest/1e6:.1f} GHz · 끄려면 PIN_PCORES=0)', flush=True)
    return dict(cpus=chosen, max_ghz=round(fastest / 1e6, 2), all_cpus=allowed)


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
    parser.add_argument('--manual-crosswalk', action='store_true', help='횡단보도는 방향키, 오토바이 출발은 Space')
    parser.add_argument('--lidar-channels', type=int, help='LiDAR 채널 수(기본 32)')
    parser.add_argument('--lidar-pps', type=int, help='LiDAR 초당 점 수(기본 눈 96000, 맑음 128000)')
    parser.add_argument('--truck-occlusion', action='store_true',
                        help='오토바이를 맞은편 트럭 뒤에서 나오게(--manual-crosswalk 와 함께, 횡단은 선택)')
    parser.add_argument('--flow-lanes', action='store_true',
                        help='LiDAR 추적 후보의 이동 흔적으로 차로를 추론해 모니터에 표시')
    parser.add_argument('--lane-follow', action='store_true',
                        help='직선 구간의 차로 안 좌우 위치를 흐름 차선 중심으로 맞춰 주행(--flow-lanes 필요)')
    parser.add_argument('--map-offset', type=float, default=0.,
                        help='시험용 지도 경로 오차(m, 진행 방향 왼쪽 +). 차량은 정답 위치에서 출발')
    parser.add_argument('--paint-lanes', action='store_true',
                        help='도색 반사율 센서 모델 + 반사 강도 차선 검출(주행 연결은 --lane-follow와 함께)')
    parser.add_argument('--robust-tracking', action='store_true', help='가짜 이동 억제 추적기 사용')
    parser.add_argument('--record-tracking', action='store_true', help='추적 평가용 LiDAR 입력·정답 위치 저장')
    parser.add_argument('--lane-memory', help='이전 주행의 흐름 차선 흔적을 미리 쌓음: 회차 폴더 또는 auto(최근 맑은 날 demo-lanes)')
    parser.add_argument('--ego-speed', type=float,
                        help='자율차 최고 목표 속도 m/s(기본: 눈 2.6, 맑음 3.5). 오토바이 출발 시각 예측에도 같은 값을 씀')
    parser.add_argument('--truck-turn', action='store_true',
                        help='트럭 장면: 오토바이를 보내고 우리 차가 지나간 뒤 트럭이 서쪽 도로(바깥 차로)로 우회전')
    parser.add_argument('--west-walker', action='store_true',
                        help='수동 보행자를 횡단보도 대신 서쪽 도로 정차 밴 앞 LiDAR 사각지대에 둠(--manual-crosswalk 와 함께)')
    parser.add_argument('--bike-now', action='store_true',
                        help='트럭 장면: Space 를 누른 순간 트럭 뒤 오토바이가 바로 출발(우리 차 시각에 맞추지 않음)')
    parser.add_argument('--bike-close-start', action='store_true', help='트럭 뒤 빠져나오는 위치 가까이에서 오토바이 대기')
    parser.add_argument('--overtake-kmh', type=float, help='우리 뒤 추월 오토바이 최고 속도 km/h(기본 62)')
    parser.add_argument('--record-space', action='store_true', help='공간 재생과 방향별 관측 상태 기록')
    parser.add_argument('--forward-guard', action='store_true', help='시험용: 서쪽 직선에서 관측 공백 시 정지')
    parser.add_argument('--road-occupancy', action='store_true', help='CARLA 도로 위에 LiDAR 공간 관측 칸 표시')
    parser.add_argument('--presentation-tuning', action='store_true', help='오토바이 센서 갱신, 주변 차량 박스, 좌회전 뒤 속도 조정')
    parser.add_argument('--continue-to-parking', action='store_true', help='서쪽 도로에서 차단봉과 지하 주차층까지 연속 주행')
    parser.add_argument('--lidar-hz', type=int, help='LiDAR 회전 속도(기본: 조작 모드는 시뮬레이션 Hz의 절반, 아니면 10). F4 비교용')
    parser.add_argument('--tracker-update-s', type=float, help='추적 결과 갱신 최소 간격 초(기본 .066/.099). F4 비교용')
    parser.add_argument('--tracker-window-s', type=float, help='추적에 합치는 스캔 시간 폭 초(기본 .101/.15). F4 비교용')
    parser.add_argument('--tracker-along-gate-speed', type=float, help='도로 방향 연결 기준을 max(1.5 m, 이 속도(m/s)×경과시간)까지 넓힘(기본 끔). F4 비교용')
    parser.add_argument('--rear-follow-filter', action='store_true', help='우리 뒤에서 같은 방향으로 따라오는 후보는 정지 대상에서 빼고 뒤차 접근으로 기록(12/14 비교용)')
    parser.add_argument('--clear-through', action='store_true', help='12/15: 서면 맞은편 고속 물체 길을 막을 때 가속해 빠져나감')
    parser.add_argument('--yield-planner', action='store_true',
                        help='12/15: 맞은편 고속 물체를 서행 양보(계속/서행/차로 앞 정지/빠져나가기)로 다룸. --clear-through 대신 씀')
    parser.add_argument('--front-lidar-slow', action='store_true', help='전방 LiDAR 눈 처리를 예전 방식(점별 반복, 노면 점 포함)으로')
    parser.add_argument('--fast-horizon', action='store_true', help='12/15: 빠른 후보는 내 차가 교차 지점을 다 지날 때까지 겹침 검사')
    parser.add_argument('--front-lidar', action='store_true', help='12/15: 전방 장거리 LiDAR 추가(같은 위치, 좁은 가로 시야)')
    parser.add_argument('--front-lidar-pps', type=int, default=220000)
    parser.add_argument('--front-lidar-fov', type=float, default=60.)
    parser.add_argument('--front-lidar-range', type=float, default=70.)
    parser.add_argument('--front-lidar-yaw', type=float, default=0., help='차 정면 기준 오른쪽(+) 회전 각도. 좌회전하면 맞은편 도로가 오른쪽으로 돈다')
    parser.add_argument('--tracker-along-guard', action='store_true', help='12/15: 넓힌 도로 방향 연결을 폭 0.15 m 이상 검출·경과 0.15초까지만 허용')
    parser.add_argument('--contact-stop-only', action='store_true', help='12/15: 0.5 m 근접 중단 없이 충돌(센서·차체 겹침)일 때만 멈춤')
    parser.add_argument('--rear-bike', action='store_true', help='12/15 통합장면: 맞은편 트럭 장면에서 트럭 뒤 오토바이 대신 우리 뒤 추월 오토바이(Space에 출발)')
    parser.add_argument('--simulation-hz', type=int, choices=(20, 30), default=30,
                        help='트럭 시연에서 20 Hz 화면 조작 모드 선택')
    args = parser.parse_args()
    CPU_PINNING.update(pin_performance_cores())
    if args.truck_occlusion and not args.manual_crosswalk:
        parser.error('--truck-occlusion에는 --manual-crosswalk가 필요합니다')
    if (args.truck_turn or args.bike_now) and not args.truck_occlusion:
        parser.error('--truck-turn, --bike-now에는 --truck-occlusion이 필요합니다')
    if args.west_walker and not args.manual_crosswalk:
        parser.error('--west-walker에는 --manual-crosswalk가 필요합니다')
    if args.ego_speed is not None and not 1. <= args.ego_speed <= 8.:
        parser.error('--ego-speed는 1~8 m/s 범위로 지정하세요')
    if args.overtake_kmh is not None and not 40. <= args.overtake_kmh <= 90.:
        parser.error('--overtake-kmh는 40~90 범위로 지정하세요')
    if args.lane_memory and not args.flow_lanes:
        parser.error('--lane-memory에는 --flow-lanes가 필요합니다')
    if args.manual_crosswalk and not args.enter_overtake:
        parser.error('--manual-crosswalk에는 --enter-overtake가 필요합니다')
    if (args.lane_follow or args.map_offset) and not args.flow_lanes:
        parser.error('--lane-follow, --map-offset에는 --flow-lanes가 필요합니다')
    if not -1. <= args.map_offset <= 1.:
        parser.error('--map-offset은 -1~1 m 범위로 지정하세요')
    report = run(args.output, add_west_traffic=args.west_traffic, motorcycle=args.motorcycle,
        rolling=args.rolling, enter_overtake=args.enter_overtake, overtake_seed=args.overtake_seed,
        snow_mode=args.snow_mode, snow_seed=args.snow_seed, manual_crosswalk=args.manual_crosswalk,
        truck_occlusion=args.truck_occlusion, lidar_channels=args.lidar_channels, lidar_pps=args.lidar_pps,
        flow_lanes=args.flow_lanes, lane_follow=args.lane_follow, map_offset=args.map_offset,
        lane_memory=args.lane_memory, paint_lanes=args.paint_lanes, record_tracking=args.record_tracking,
        robust_tracking=args.robust_tracking, ego_speed=args.ego_speed, truck_turn=args.truck_turn,
        west_walker=args.west_walker, bike_now=args.bike_now, overtake_kmh=args.overtake_kmh,
        record_space=args.record_space, forward_guard=args.forward_guard, road_occupancy=args.road_occupancy,
        presentation_tuning=args.presentation_tuning, bike_close_start=args.bike_close_start,
        simulation_hz=args.simulation_hz, continue_to_parking=args.continue_to_parking,
        lidar_hz=args.lidar_hz, tracker_update_s=args.tracker_update_s, tracker_window_s=args.tracker_window_s,
        tracker_along_gate_speed=args.tracker_along_gate_speed,
        rear_follow_filter=args.rear_follow_filter, rear_bike=args.rear_bike, contact_stop_only=args.contact_stop_only,
        tracker_along_guard=args.tracker_along_guard,
        front_lidar=dict(pps=args.front_lidar_pps, fov_deg=args.front_lidar_fov, range_m=args.front_lidar_range, yaw_deg=args.front_lidar_yaw, fast=not args.front_lidar_slow) if args.front_lidar else None,
        fast_horizon=args.fast_horizon, clear_through_option=args.clear_through, yield_planner_option=args.yield_planner)
    if args.continue_to_parking and report['outcome'] != 'completed':
        raise SystemExit(1)
