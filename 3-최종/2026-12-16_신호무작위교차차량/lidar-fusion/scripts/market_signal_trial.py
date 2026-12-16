"""마트 앞 T자 교차로(신호 대기)부터 지하 주차까지만 실행하는 반복 시험. 교차로·보행자 구간은 건너뛴다.

발표 흐름(demo-cross-truck-parking)에서 교차로 구간이 끝나 주차 구간으로 넘어가는 순간의 상태를 그대로 만든 뒤,
기존 run_case(신호·차단봉·주차, yongam_height_clearance_trial.py)를 그대로 호출한다.
- 우리 차: 서쪽 도로 1차로 x=-40.16(도로 4 s=29.86), 서쪽으로 5.1 m/s (12/16 발표 흐름 기록의 넘겨받는 순간)
- 기본 LiDAR: 64채널·초당 22만 점·10 Hz·45 m·위 5°~아래 35°, 차 위 2.2 m (20 Hz 발표 설정과 같음)
- 합성 눈(hybrid, 시드 72)과 눈 필터(classic-fast), 내리는 눈 표시, 도색 반사 차선 모델, 마트·지하 주차장 장면
- 지하 주차층 배치는 DECK_LAYOUT(기본 narrow, 발표 설정)

실행(lidar-fusion 폴더): .venv-carla/bin/python -B -u scripts/market_signal_trial.py --output results/market-<태그>
교차 도로 무작위 차량: MARKET_TRAFFIC_SEED=<시드> [MARKET_TRAFFIC_RUNNER=0/1]  (없으면 기존 고정 교차 차량 1대)
12/16 저녁부터 기본: 앞차 없음(MARKET_NO_LEAD=1), 교차 차량 물체별 추적(MARKET_CROSS_TRACK=1, market_cross_tracker.py). 0을 주면 끈다.
MARKET_STOP_AFTER_GATE=1 이면 차단봉 통과 1초 뒤 끝낸다(주차 생략).
--real-time 을 주면 20 Hz 실시간으로 보여 준다(기본은 검증용으로 대기 없이 빠르게).
"""
import argparse
import json
import math
import os
from pathlib import Path
from queue import SimpleQueue
import sys
import time

import carla

ROOT = Path(__file__).resolve().parents[1]
START_X = -40.16
START_SPEED = 5.1
CRUISE = 8.0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--real-time', action='store_true')
    parser.add_argument('--snow-mode', choices=('hybrid', 'raw', 'none'), default='hybrid')
    parser.add_argument('--snow-seed', type=int, default=72)
    parser.add_argument('--hz', type=int, default=20)
    parser.add_argument('--lidar-pps', type=int, default=220000)
    args = parser.parse_args()
    os.environ.setdefault('DECK_LAYOUT', 'narrow')
    # 12/16: T자 교차로 시험은 앞차 없이(MARKET_NO_LEAD), 교차 차량 물체별 추적(MARKET_CROSS_TRACK)을 기본으로 한다. 0을 주면 끈다.
    os.environ.setdefault('MARKET_NO_LEAD', '1')
    os.environ.setdefault('MARKET_CROSS_TRACK', '1')
    if args.snow_mode == 'hybrid' and not (os.environ.get('YONGAM_SNOW_FILTER') or os.environ.get('YONGAM_SNOW_OPTICS')):
        try:
            import scipy.spatial  # noqa: F401  run_demo.sh 와 같은 조건으로 빠른 눈 필터 사용
            os.environ['YONGAM_SNOW_FILTER'] = 'classic-fast'
        except ImportError:
            pass

    from carla_trial_cleanup import cleanup_owned
    from paint_lanes import PaintReflectivity
    from t_junction_passage_test import steering_geometry
    from yongam_height_clearance_trial import ParkingHandoff, prepare_garage, run_case
    from yongam_north_occlusion_trial import MAP
    from yongam_parking_gate_scene import load_garage
    from yongam_snow_lidar_trial import ATTENUATION, DEMO_FRACTION
    from yongam_snow_scene import FallingSnow, SnowLidar
    from yongam_telemetry import Telemetry

    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(20)
    world = client.get_world()
    if world.get_settings().synchronous_mode or any(
            a.type_id.startswith(('vehicle.', 'walker.', 'sensor.')) for a in world.get_actors()):
        raise RuntimeError('다른 시연이 진행 중입니다. 끝난 뒤 실행하세요.')
    out = args.output.resolve()
    out.mkdir(parents=True)
    world = load_garage(client, world, out)
    road = world.get_map()
    original = world.get_settings()
    dt = 1. / args.hz
    owned = []
    hits, scans = SimpleQueue(), SimpleQueue()
    snow_mode = None if args.snow_mode == 'none' else args.snow_mode
    summary = dict(start='마트 T자 교차로 신호 구간부터(교차로·보행자 구간 생략)', start_x=START_X, start_speed_m_s=START_SPEED,
                   real_time=args.real_time, simulation_hz=args.hz, deck_layout=os.environ['DECK_LAYOUT'],
                   snow_mode=snow_mode, snow_seed=args.snow_seed, snow_filter=os.environ.get('YONGAM_SNOW_FILTER'),
                   market_traffic_seed=os.environ.get('MARKET_TRAFFIC_SEED'),
                   market_traffic_runner=os.environ.get('MARKET_TRAFFIC_RUNNER'),
                   no_lead=os.environ.get('MARKET_NO_LEAD') == '1', cross_track=os.environ.get('MARKET_CROSS_TRACK') == '1',
                   stop_after_gate=os.environ.get('MARKET_STOP_AFTER_GATE') == '1', outcome='error', collisions=[])
    started = time.monotonic()
    try:
        settings = world.get_settings()
        settings.synchronous_mode, settings.no_rendering_mode, settings.fixed_delta_seconds = True, False, dt
        world.apply_settings(settings)
        library = world.get_blueprint_library()
        bp = library.find('vehicle.tesla.model3')
        bp.set_attribute('color', '20,120,255')
        start = road.get_waypoint_xodr(4, -1, -10.3 - START_X)
        pose = start.transform
        pose.location.z += .3
        ego = world.spawn_actor(bp, pose)
        owned.append(('A', ego))
        ego.apply_control(carla.VehicleControl(brake=1.))
        collision = world.spawn_actor(library.find('sensor.other.collision'), carla.Transform(), attach_to=ego)
        owned.append(('A_collision', collision))
        collision.listen(lambda e: hits.put(dict(actor='A', frame=e.frame, other=e.other_actor.type_id)))
        rotation_hz = args.hz // 2
        lidar_bp = library.find('sensor.lidar.ray_cast')
        for key, value in dict(channels=64, range=45, points_per_second=args.lidar_pps, rotation_frequency=rotation_hz,
                               upper_fov=5, lower_fov=-35, dropoff_general_rate=0.,
                               atmosphere_attenuation_rate=ATTENUATION).items():
            lidar_bp.set_attribute(key, str(value))
        lidar = world.spawn_actor(lidar_bp, carla.Transform(carla.Location(z=2.2)), attach_to=ego)
        owned.append(('LiDAR', lidar))
        lidar.listen(lambda d: scans.put((d.frame, d.timestamp, d.transform, bytes(d.raw_data))))
        parked_cars = prepare_garage(world, owned, road)
        monitor = Telemetry(out)
        monitor.configure(sensor=dict(channels=64, range=45, rotation_frequency=rotation_hz, points_per_second=args.lidar_pps),
                          scenario=dict(demo='traffic', journey=True,
                                        title='마트 신호부터 지하 주차까지' + (' · 교차 도로 무작위 차량'
                                                                         if os.environ.get('MARKET_TRAFFIC_SEED') else ''),
                                        snow_mode=snow_mode, snow_fraction=DEMO_FRACTION if snow_mode else None,
                                        snow_point_support=True, snow_switch=snow_mode is not None, paint_lanes=True,
                                        bounds=[-150, -20, -30, 30]))
        monitor.write(dict(run_id=out.name, mode='waiting', phase='마트 신호 구간 준비', metadata=monitor.metadata))
        scene = json.loads((ROOT / 'maps/yongam-parking-v3/korean-shops-signal-v14.json').read_text())
        paint_model = PaintReflectivity(MAP.read_text(), scene.get('marking_clear_ranges'))
        snow_lidar = SnowLidar(out, snow_mode, args.snow_seed, adaptive=True) if snow_mode else None
        falling_snow = FallingSnow(args.snow_seed, count=48) if snow_mode else None
        for _ in range(16):          # 차가 노면에 자리 잡고 센서가 돌기 시작할 때까지
            world.tick(10)
            while not scans.empty():
                scans.get_nowait()
        geometry = steering_geometry(ego.get_physics_control(), ego.get_transform(), ego.bounding_box)
        yaw = math.radians(ego.get_transform().rotation.yaw)
        ego.apply_control(carla.VehicleControl(throttle=.3))
        ego.set_target_velocity(carla.Vector3D(x=START_SPEED*math.cos(yaw), y=START_SPEED*math.sin(yaw), z=0.))
        world.tick(10)
        while not hits.empty():
            hits.get_nowait()
        handoff = ParkingHandoff(ego, lidar.id, scans, hits, rotation_hz, 0., CRUISE, geometry, parked_cars, paint_model,
                                 snow_lidar=snow_lidar, falling_snow=falling_snow)
        print('마트 T자 교차로 신호 구간부터 시작합니다.', flush=True)
        (out / 'parking').mkdir()
        parking = run_case(client, world, out / 'parking', 'auto', args.real_time, lambda **_: None, True,
                           handoff=handoff, monitor=monitor)
        summary['parking'] = {k: v for k, v in parking.items() if k != 'profile'}
        summary['parking']['summary'] = 'parking/auto/summary.json'
        summary['collisions'] = parking['collisions']
        if os.environ.get('MARKET_STOP_AFTER_GATE') == '1':
            summary['outcome'] = ('collision' if parking['collisions'] else
                                  'gate_passed' if (parking.get('gate_events') or {}).get('crossed_s') else 'timeout')
        else:
          summary['outcome'] = ('completed' if parking['verified'] else
                              'collision' if parking['collisions'] else 'timeout')
        summary['total_duration_s'] = parking['duration_s']
        if snow_lidar is not None:
            summary['snow'] = snow_lidar.stats
    finally:
        summary['wall_s'] = round(time.monotonic() - started, 1)
        try:
            cleanup_owned(client, world, owned, original, out / 'cleanup.json')
        finally:
            (out / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2, default=str))
    print(json.dumps({k: summary[k] for k in ('outcome', 'total_duration_s', 'wall_s') if k in summary},
                     ensure_ascii=False), flush=True)
    return 0 if summary['outcome'] == 'completed' else 1


if __name__ == '__main__':
    sys.exit(main())
