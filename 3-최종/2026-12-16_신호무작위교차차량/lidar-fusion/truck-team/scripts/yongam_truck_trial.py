"""교차로 혼합 교통 좌회전 시험(자동 반복용): 트럭 + 오토바이(트럭 뒤 튀어나옴 / 우리 뒤 칼치기 무작위) + 배경 차 6~8대.

- 자율차 A: 물리 주행. 판단 입력은 자기 LiDAR(반사점), 자기 상태, 지도 경로뿐(+ 신호 순서는 규칙으로 앎).
    algorithm=current          : 지금 진입 판단(FlowEntryGuard) + 회전 중 판단(FlowTurnGuard)
    algorithm=occlusion        : 위 진입 판단을 가림 확인(OcclusionEntryGate)으로 감쌈(LiDAR로 볼 수 있는 곳까지 확인)
    algorithm=occlusion-strict : 필요한 거리 전부를 직접 못 보면 출발하지 않음
- 신호 순서(가상, 교차로 900에는 실제 신호등이 없어 화면에 색 점·글자로 표시):
    동서 녹색(동서 차량 통과) → 전 방향 적색 → 남북 녹색(A 비보호 좌회전, 맞은편 차·트럭·오토바이)
- 시험 관리 차량(정한 경로, 시드 고정, 서로 겹치지 않게 일정 검사, 실행 중에는 앞길의 같은 방향 차·A 앞에서 감속·정지):
    T   맞은편 트럭(직진)
    M   오토바이. 시드마다 무작위(A·C 50:50, 설정 mix.moto_type_weights)
          A cutin       : A가 정지선을 넘는 순간 A 뒤에서 나타나, A가 좌회전을 시작하는 지점(②)에서 A 왼쪽 옆
                          0.5~1.0 m 간격으로 파고들어 교차로 직진(기존 시연 칼치기)
          C truck_yield : 트럭이 북쪽 정지선에 서서 A에게 양보. A가 정지선을 넘으면 트럭(과 뒤에 선 차) 뒤에 숨어 있던
                          오토바이가 트럭 옆(중앙선 쪽)으로 빠져나와 직진. A가 빠져나가면 트럭 재출발
          truck_overtake: (예전) 교차로 앞에서 트럭을 추월. 기본 비율 0
    N1..  맞은편 배경 차 3~4대, E*/W*.. 동서 배경 차 3~4대 (30~40 km/h, 직진·좌회전·우회전 무작위). A 뒤 차는 없음
- 채점(판단에는 안 씀): 차체 상자 겹침 = 충돌(누구와, A가 정지선 앞에 서 있다 받혔는지 구분), 차량별 최소 간격,
  오토바이를 처음 LiDAR로 잡은 시각·거리.

준비: CARLA 서버 + bash run_demo.sh prepare-signal (지도·배경 불러오기)
실행: .venv-carla/bin/python -B scripts/yongam_truck_trial.py --config configs/yongam/truck-occlusion-v1.json --output results/truck-한번 --seed 3
"""
import argparse
import bisect
import csv
import hashlib
import json
import math
from pathlib import Path
import queue
import random
import time
import traceback

import carla
from minimal_drive_stop import pose
from turn_route_follower import RouteFollower
from t_junction_passage_test import steering_geometry
from t_junction_fixture import polygon_distance
import yongam_routes
from yongam_routes import build_route, rectangle
from yongam_flow_guard import FlowEntryGuard, FlowTurnGuard, conflict_window
from yongam_lidar_follow import WestLidar, world_points
from yongam_occlusion import OcclusionEntryGate
from yongam_yield_accept import YieldAcceptGuard
from yongam_truck_moto import (sample_params, plan_overtake, Overtake, lateral_random,
                               write_motorcycle_outputs, write_paths_svg)
from yongam_mixed_traffic import (ROUTE_SPECS, in_box, JUNCTION_BOX, sample_mix, Track, resolve, conflicts, follow_speed, path_hits, cutin_route,
                                  time_to_cover, side_profile, turn_start_y)
from carla_trial_cleanup import cleanup_owned
from yongam_telemetry import Telemetry
from yongam_manual_moto import (MotoDriver, Judge, RealTimePacer, make_input, ScriptInput, plan_launch, dist_profile,
                                speed_profile)
import os
import shutil
import tempfile

SCRIPTS = Path(__file__).resolve().parent
ROOT = SCRIPTS.parents[1]
TRUCKS = ['vehicle.carlamotors.european_hgv', 'vehicle.carlamotors.carlacola', 'vehicle.mitsubishi.fusorosa',
          'vehicle.tesla.cybertruck']
MOTOS = ['vehicle.kawasaki.ninja', 'vehicle.yamaha.yzf']
CARS = ['vehicle.audi.a2', 'vehicle.toyota.prius', 'vehicle.mini.cooper_s', 'vehicle.citroen.c3',
        'vehicle.nissan.micra', 'vehicle.mercedes.coupe_2020', 'vehicle.lincoln.mkz_2020', 'vehicle.audi.tt',
        'vehicle.dodge.charger_2020', 'vehicle.nissan.patrol_2021', 'vehicle.seat.leon', 'vehicle.chevrolet.impala']
for _k, _v in ROUTE_SPECS.items():
    yongam_routes.SPECS.setdefault(_k, _v)
HIDE_Z = -100.
CAR_L, CAR_W = 4.8, 2.0


def first_blueprint(world, names):
    lib = world.get_blueprint_library()
    for n in names:
        found = lib.filter(n)
        if found:
            return found[0]
    raise RuntimeError('차량 모델 없음: ' + ', '.join(names))


def body(actor):
    b = actor.bounding_box
    return rectangle(pose(actor.get_transform()), (b.extent.x, b.extent.y), (b.location.x, b.location.y))


def extend_back(m, road, lane, s, extra_m, step=.5):
    """지도 경로 시작점 뒤쪽(진행 반대)으로 extra_m 만큼 이어 붙일 점들. 갈림길에서는 번호 순서로 고정 선택."""
    w = m.get_waypoint_xodr(road, lane, s)
    pts = []
    for _ in range(int(extra_m / step)):
        c = w.previous(step)
        if not c:
            break
        w = sorted(c, key=lambda q: (q.road_id, q.lane_id, q.s))[0]
        pts.append(dict(pose(w.transform), road_id=w.road_id, lane_id=w.lane_id, s=w.s))
    return pts[::-1]


def arc_of(route):
    a = [0.]
    for p, q in zip(route, route[1:]):
        a.append(a[-1] + math.hypot(q['x'] - p['x'], q['y'] - p['y']))
    return a


class Signal:
    """가상 신호 순서 + 화면 표시(교차로 900에는 실제 신호등 없음)."""
    LAMPS = dict(NS=[(-1.65, -11.6), (1.65, 11.6)], EW=[(11.3, -1.65), (11.3, -4.95), (-11.3, 1.65), (-11.3, 4.95)])

    def __init__(self, world, ew_end, ns_start):
        self.world, self.ew_end, self.ns_start = world, ew_end, ns_start
        self.last_draw = -9.

    def phase(self, t):
        return 'EW_GREEN' if t < self.ew_end else 'ALL_RED' if t < self.ns_start else 'NS_GREEN'

    def color(self, t, group):
        ph = self.phase(t)
        if group == 'NS':
            return 'green' if ph == 'NS_GREEN' else 'red'
        return 'green' if ph == 'EW_GREEN' else ('yellow' if ph == 'ALL_RED' and t < self.ew_end + 1. else 'red')

    def draw(self, t):
        if t - self.last_draw < .45:
            return
        self.last_draw = t
        try:
            dbg = self.world.debug
            rgb = dict(green=carla.Color(0, 220, 0), yellow=carla.Color(240, 200, 0), red=carla.Color(230, 0, 0))
            for g, pts in self.LAMPS.items():
                col = rgb[self.color(t, g)]
                for x, y in pts:
                    dbg.draw_point(carla.Location(x=x, y=y, z=.6), size=.35, color=col, life_time=.6)
            label = dict(EW_GREEN='신호: 동서 녹색', ALL_RED='신호: 전 방향 적색', NS_GREEN='신호: 남북 녹색(비보호 좌회전)')[self.phase(t)]
            dbg.draw_string(carla.Location(x=0., y=0., z=7.), label, draw_shadow=True,
                            color=carla.Color(255, 255, 255), life_time=.6)
        except Exception:
            pass


def run(out, config_path, seed=None, algorithm=None, lidar_range=None, assumed_kmh=None, moto_type=None, camera=None,
        control='auto', keys='auto', manual_script=None, manual_view=None, show_monitor=False):
    """control='trigger': 사람은 스페이스로 출발 순간만 정하고, 오토바이는 그때 한 번 세운 계획(정해진 길·속도)으로만 달림.
    control='manual'(=직접 조작): 오토바이를 사람이 방향키로 몬다. 둘 다 판정이 '불성립'이면 아무것도 기록하지 않는다."""
    manual = control in ('manual', 'trigger')     # 사람이 끼는 방식(공통: 실시간, 판정, 불성립 미기록)
    drive = control == 'manual'                   # 방향키로 직접 조작(물리 오토바이)
    trig = control == 'trigger'                   # 스페이스 출발(정해진 길로만 움직이는 오토바이)
    if manual:
        if out.exists():
            raise SystemExit('결과 폴더가 이미 있음: %s' % out)
    cfg = json.loads(config_path.read_text())
    if manual:
        mc = cfg.get('manual', {})
        for k_, v_ in mc.get('override', {}).items():          # 수동 조작용 설정 덮어쓰기(예: 제한 시간)
            cfg[k_] = v_
    seed = cfg.get('seed', 0) if seed is None else seed
    algorithm = algorithm or cfg.get('algorithm', 'current')
    lidar_range = float(lidar_range or cfg.get('lidar_range_m', 45.))
    assumed_kmh = float(assumed_kmh or cfg.get('occlusion', {}).get('assumed_kmh', 60.))
    params = sample_params(seed, cfg.get('random'))
    mix_cfg = dict(cfg.get('mix', {}))
    mix_on = mix_cfg.pop('enabled', True)
    mix = sample_mix(seed, mix_cfg)
    if not mix_on:
        mix.update(oncoming=[], ew=[])
    alias = dict(cutin='cutin', A='cutin', yield_='truck_yield', truck_yield='truck_yield', C='truck_yield',
                 occlusion='truck_yield', overtake='truck_overtake', truck_overtake='truck_overtake')
    if moto_type and moto_type != 'random':
        mix['moto_type'] = alias.get(moto_type.replace('yield', 'yield_') if moto_type == 'yield' else moto_type, moto_type)
    mtype = mix['moto_type']
    if manual and mtype not in ('cutin', 'truck_yield'):
        raise SystemExit('수동 조작은 cutin(A) 또는 yield(C)만 됩니다')
    occl_moto = mtype == 'truck_overtake'          # 예전 버전(교차로 앞 추월)
    yield_moto = mtype == 'truck_yield'            # C
    cutin_moto = mtype == 'cutin'                  # A
    dt = cfg.get('fixed_delta_s', 1 / 30)
    north_y = -(lidar_range + 10.)
    result = dict(status='실패', algorithm=algorithm, seed=seed, params=params, mix=mix, moto_type=mix['moto_type'],
                  lidar_range_m=lidar_range, assumed_kmh=assumed_kmh, errors=[], events=[], config=cfg, control=control,
                  scope='교차로 혼합 교통 + A 비보호 좌회전(가상 신호 순서). 보행자·주차 없음',
                  scoring='충돌=차체 상자 겹침(정답 좌표로 채점만). 판단에는 정답 좌표 미사용')
    source = {n: (SCRIPTS / n if (SCRIPTS / n).is_file() else ROOT / 'scripts' / n).read_bytes() for n in
              ['yongam_truck_trial.py', 'yongam_truck_moto.py', 'yongam_mixed_traffic.py', 'yongam_occlusion.py', 'yongam_yield_accept.py',
               'yongam_flow_guard.py', 'yongam_quick_entry.py', 'yongam_entry_guard.py', 'yongam_lidar_follow.py',
               'lidar_tracking.py', 'yongam_manual_moto.py']}
    result['source_sha256'] = {n: hashlib.sha256(d).hexdigest() for n, d in source.items()}

    ft = dict(cfg['flow_turn'], track_speed_cap_m_s=cfg.get('north_track_max_speed_m_s', 32.),
              entry_sight_range_m=lidar_range, entry_sight_north_y=north_y)
    entry_inner = FlowEntryGuard(ft)
    occl = algorithm.startswith('occlusion')
    # 양보 수락(C 상황이 생기려면 필요): 맞은편 차가 정지선에 서서 기다리면 들어감. accept_yield=false 로 끄면 예전 판단 그대로
    accept_yield = cfg.get('accept_yield', True)
    yield_guard = YieldAcceptGuard(entry_inner, None, hold_s=cfg.get('accept_yield_hold_s', 1.5)) if accept_yield else entry_inner
    entry = OcclusionEntryGate(yield_guard, dict(cfg.get('occlusion', {}), assumed_m_s=assumed_kmh / 3.6,
                                                 max_range_m=lidar_range, turn_m_s=ft.get('turn_m_s', 4.),
                                                 cap_to_range=algorithm != 'occlusion-strict')) \
        if occl else yield_guard
    guard = FlowTurnGuard(ft)
    rear = WestLidar(roi=(-8., 8., north_y, 50.), max_velocity=cfg.get('north_track_max_speed_m_s', 32.), merge_gap=.9)
    rear.max_group_y_m = cfg.get('north_group_max_y_m', 13.)
    rear.merge_max_extent = cfg.get('merge_max_extent_m', 13.)
    if cfg.get('fast_track_gate', True):
        rear.tracker.along_gate_speed = cfg.get('track_gate_speed_m_s', 32.)

    if not manual or show_monitor:
        out.mkdir(parents=True, exist_ok=False)
    monitor = None
    world = client = original = None
    spectator = camera0 = None
    owned, rows, timings = [], [], []
    scans = queue.Queue(maxsize=128)
    drops = []
    window = []                                  # 가림 계산용 최근 0.15초 반사점
    movers = {}                                  # 시험 관리 차량: 이름 → 상태
    A_route = None
    moto = None
    # 수동 오토바이 상태(control='manual' 일 때만 씀)
    man = dict(actor=None, v=0., vmax=0., driver=None, judge=None, inp=None, keys_kind=None, pacer=None, cam=None,
               frame=None, spawn_s=None, keys_log=[], decision=None, note=None, quit=False)
    inp = None
    occl_moto_plan = None
    try:
        client = carla.Client('localhost', 2000); client.set_timeout(10.)
        world = client.get_world(); m = world.get_map()
        expected = (ROOT / cfg.get('map_file', 'maps/yongam-parking-v3/yongam_compact_center_v1.xodr')).read_text()
        if hashlib.sha256(m.to_opendrive().encode()).hexdigest() != hashlib.sha256(expected.encode()).hexdigest():
            raise RuntimeError('지도 확인 실패: 먼저 bash run_demo.sh prepare-signal')
        if client.get_server_version() != '0.9.15':
            raise RuntimeError('CARLA 버전 불일치')
        if any(a.type_id.startswith(('vehicle.', 'walker.', 'sensor.')) for a in world.get_actors()):
            raise RuntimeError('기존 시험 객체 존재(앞 시험 정리 확인)')
        if world.get_settings().synchronous_mode:
            raise RuntimeError('다른 동기식 작업 확인 필요')
        original = world.get_settings()
        s = world.get_settings(); s.synchronous_mode = True; s.fixed_delta_seconds = dt
        s.substepping = True; s.max_substep_delta_time = .01; s.max_substeps = 10
        world.apply_settings(s)
        if manual:
            mcfg = cfg.get('manual', {})
            if manual_script is not None:
                inp = manual_script if hasattr(manual_script, 'read') else ScriptInput(manual_script)   # 검사용 입력
                man['keys_kind'] = 'script'
            else:
                inp, man['keys_kind'], hint = make_input(keys)
                print('수동 오토바이:', hint, flush=True)
            man['inp'] = inp
            man['driver'] = MotoDriver(vmax_m_s=mcfg.get('max_kmh', 80.) / 3.6)
            man['pacer'] = RealTimePacer(dt, enabled=manual_script is None and mcfg.get('real_time', True))
        # 관전 카메라(화면 보기 전용, 판단·센서와 무관)
        #   camera=follow: 우리 차 뒤 위에서 따라감(차량 시점)  fixed: 교차로를 비스듬히 내려다봄  none: 안 건드림
        camera_mode = camera or cfg.get('camera', 'follow')
        sp = cfg.get('spectator', dict(x=12., y=48., z=24., pitch=-26., yaw=-104.))
        if camera_mode in ('follow', 'fixed'):
            spectator = world.get_spectator(); camera0 = spectator.get_transform()
            spectator.set_transform(carla.Transform(carla.Location(x=sp['x'], y=sp['y'], z=sp['z']),
                                                    carla.Rotation(pitch=sp['pitch'], yaw=sp['yaw'])))

        # ---------------- 경로
        A_route = build_route(m, 'A', cfg['A']['start_s'], end_s_override=cfg['A'].get('end_s', 30.))
        o_start = cfg['moto']['start_s']
        ext = extend_back(m, 3, 1, o_start, cfg.get('approach_extension_m', 150.))
        C = ext + build_route(m, 'C', o_start, end_s_override=cfg['moto'].get('end_s', 45.))
        M_base = ext + build_route(m, 'B' if params['right_turn'] else 'C', o_start,
                                   end_s_override=cfg['moto'].get('end_s_right' if params['right_turn'] else 'end_s', 45.))
        C_arc = arc_of(C)
        junction_y = m.get_waypoint_xodr(3, 1, 0.).transform.location.y
        stop_line_y = m.get_waypoint_xodr(1, 1, cfg.get('entry_stop_line_s', 6.45)).transform.location.y
        entry_inner.stop_front_y = stop_line_y + cfg.get('entry_stop_margin_m', .25)
        p0 = A_route[0]
        win0 = conflict_window(A_route, 0, dict(x=p0['x'], y=p0['y'], speed=0.), 3.)
        if win0 is None:
            raise RuntimeError('A 경로가 맞은편 차로를 지나지 않음(A start_s 확인)')
        conflict_y = win0['y_min']
        north_line_y = m.get_waypoint_xodr(3, 1, cfg.get('north_stop_line_s', cfg.get('entry_stop_line_s', 6.45))).transform.location.y
        if accept_yield:
            yield_guard.north_stop_y = north_line_y
            yield_guard.conflict_y = conflict_y
        gate_mode = cfg.get('fast_gate_mode', 'north_only')
        if cfg.get('fast_track_gate', True) and gate_mode == 'north_only':
            # 넓힌 추적 문(32 m/s)은 맞은편 북쪽 진입로(북쪽 정지선 + 2 m 바깥)에서만. 교차로 안·우리 뒤는 기본 1.5 m:
            # 교차로 안 고정물·잡음 점이 빠른 후보로 둔갑해 급정거하던 것 방지(11-27 실제 실행 '후보 5.2 m')
            rear.tracker.along_gate_skip = (north_line_y + 2., 1e9)
        elif cfg.get('fast_track_gate', True) and gate_mode == 'skip_junction':
            # 넓힌 추적 문(32 m/s)은 두 진입로(맞은편·우리 뒤)에서만. 교차로 안(양쪽 정지선 2 m 안쪽)은 기본 1.5 m:
            # 교차로 안 고정물·잡음 점이 빠른 후보로 둔갑해 급정거하던 것 방지(11-27 실제 실행 '후보 5.2 m')
            rear.tracker.along_gate_skip = (north_line_y + 2., stop_line_y - 2.)
        k_j = next(i for i in range(len(ext), len(C)) if C[i]['y'] >= junction_y)
        k_c = next(i for i in range(len(ext), len(C)) if C[i]['y'] >= conflict_y)
        s_j, s_conf = C_arc[k_j], C_arc[k_c]
        bg_start = {int(k): v for k, v in cfg.get('bg_start_s', {'3': 83.5, '2': 85., '4': 85.}).items()}
        bg_routes = {}
        for it in mix['oncoming'] + mix['ew']:
            spec = ROUTE_SPECS[it['route']]
            bg_routes[it['name']] = build_route(m, it['route'], bg_start.get(spec[0], 80.), end_s_override=spec[5])
        result.update(conflict_window=win0, stop_line_y=stop_line_y, junction_y=junction_y, s_junction=s_j, s_conflict=s_conf)

        # ---------------- A 생성(물리) + LiDAR + 충돌 센서
        lib = world.get_blueprint_library()
        bp = lib.find('vehicle.tesla.model3'); bp.set_attribute('role_name', 'truck_trial_A')
        A = world.try_spawn_actor(bp, carla.Transform(carla.Location(x=p0['x'], y=p0['y'], z=p0['z'] + .3),
                                                       carla.Rotation(yaw=p0['yaw'])))
        if A is None:
            raise RuntimeError('A 생성 실패')
        owned.append(('A', A)); A.apply_control(carla.VehicleControl(brake=1.))
        collisions = []
        cs = world.spawn_actor(lib.find('sensor.other.collision'), carla.Transform(), attach_to=A)
        owned.append(('A_collision', cs))
        cs.listen(lambda e: collisions.append(dict(frame=e.frame, other=e.other_actor.type_id)))
        lbp = lib.find('sensor.lidar.ray_cast')
        sensor_cfg = dict(channels='32', range=str(lidar_range), points_per_second=str(cfg.get('lidar_points_per_second', 128000)),
                          rotation_frequency='10', upper_fov='5', lower_fov='-35', sensor_tick='0',
                          noise_stddev=str(cfg.get('lidar_noise_stddev', 0.)), dropoff_general_rate=str(cfg.get('lidar_dropoff_rate', 0.)))
        for k, v in sensor_cfg.items():
            lbp.set_attribute(k, v)
        lidar = world.spawn_actor(lbp, carla.Transform(carla.Location(z=2.2)), attach_to=A)
        owned.append(('A_lidar', lidar)); result['lidar'] = sensor_cfg

        def on_scan(d):
            try:
                scans.put_nowait((d.timestamp, d.transform, bytes(d.raw_data)))
            except queue.Full:
                drops.append(d.frame)
        lidar.listen(on_scan)
        if show_monitor:
            monitor = Telemetry(out)
            title = {'cutin': '뒤에서 추월하는 오토바이', 'truck_yield': '북쪽 트럭 뒤 오토바이',
                     'truck_overtake': '트럭 앞을 추월하는 오토바이'}[mtype]
            monitor.configure(sensor=sensor_cfg, route=A_route, stop_line=stop_line_y,
                              scenario=dict(demo='truck', title=title))
            monitor.write(dict(run_id=out.name, mode='waiting', phase='오토바이 시연 준비', metadata=monitor.metadata))

        # ---------------- 트럭 먼저 생성(크기 측정, 일정 전까지 땅 아래 대기)
        tbp = first_blueprint(world, TRUCKS)
        T = world.try_spawn_actor(tbp, carla.Transform(carla.Location(x=C[0]['x'], y=C[0]['y'], z=C[0]['z'] + .5), carla.Rotation(yaw=C[0]['yaw'])))
        if T is None:
            raise RuntimeError('트럭 생성 실패')
        owned.append(('T', T)); T.set_simulate_physics(False)
        T.set_transform(carla.Transform(carla.Location(x=C[0]['x'], y=C[0]['y'], z=HIDE_Z)))
        L_T, W_T = 2 * T.bounding_box.extent.x, 2 * T.bounding_box.extent.y
        L_M, W_M = cfg['moto'].get('length_m', 2.2), .8
        if manual:
            mcfg = cfg.get('manual', {})
            man['judge'] = Judge(mtype, min_kmh=mcfg.get('min_kmh', 50.), side_m=mcfg.get('side_m', 3.), north_line_y=north_line_y)
            if drive:
                view = manual_view or mcfg.get('view', 'moto')
                if man['keys_kind'] != 'pygame':
                    view = 'moto'                     # pygame 창이 없으면 CARLA 화면이 오토바이를 따라가야 몰 수 있음
            else:
                view = manual_view or cfg.get('trigger', {}).get('view', 'A')   # 스페이스 출발: 기본은 우리 차를 따라가며 봄
            man['view'] = view

            def spawn_manual(now_, x, y, z, yaw_deg):
                """사람이 모는 오토바이(물리 켬, 처음엔 브레이크 잡고 정지)."""
                mbp = first_blueprint(world, MOTOS)
                if mbp.has_attribute('role_name'):
                    mbp.set_attribute('role_name', 'manual_moto')
                act = world.try_spawn_actor(mbp, carla.Transform(carla.Location(x=x, y=y, z=z + .3), carla.Rotation(yaw=yaw_deg)))
                if act is None:
                    return False
                owned.append(('M', act)); act.apply_control(carla.VehicleControl(brake=1.))
                man.update(actor=act, spawn_s=now_)
                if man['view'] == 'A' and man['keys_kind'] == 'pygame':
                    cbp = lib.find('sensor.camera.rgb')
                    for k_, v_ in dict(image_size_x='480', image_size_y='270', fov='90', sensor_tick='0.1').items():
                        cbp.set_attribute(k_, v_)
                    cam = world.spawn_actor(cbp, carla.Transform(carla.Location(x=-5., z=2.2), carla.Rotation(pitch=-8.)), attach_to=act)
                    owned.append(('M_camera', cam)); man['cam'] = cam
                    cam.listen(lambda im: man.update(frame=(im.width, im.height, bytes(im.raw_data))))
                result['events'].append(dict(event='수동 오토바이 생성(%s)' % ('우리 차 뒤' if cutin_moto else '트럭 뒤'), sim_s=now_,
                                             xy=[round(x, 2), round(y, 2)]))
                return True
            if cutin_moto and drive:
                # A: 우리 차와 같은 순간, 우리 차 뒤끝에서 cutin_behind_m 뒤(같은 차로), 정지 상태
                yr0 = math.radians(p0['yaw'])
                back = A.bounding_box.extent.x + mcfg.get('cutin_behind_m', 5.) + L_M / 2
                for extra in (0., 1., 2., 4.):
                    if spawn_manual(0., p0['x'] - (back + extra) * math.cos(yr0), p0['y'] - (back + extra) * math.sin(yr0),
                                    p0['z'], p0['yaw']):
                        break
                else:
                    raise RuntimeError('수동 오토바이 생성 실패(우리 차 뒤)')

        # ---------------- 일정: 동서 차 → 신호 → 트럭·오토바이 → 맞은편 차, 겹침 검사
        ew_tracks = []
        for it in mix['ew']:
            tr = Track(it['name'], bg_routes[it['name']], CAR_L, CAR_W, it['v'])
            tr.set_entry(it['entry']); ew_tracks.append(tr)
        ew_hi = cfg.get('max_ew_clear_s', 16.)
        ew_tracks, ew_dropped, _ = resolve(ew_tracks, {t.name for t in ew_tracks}, {t.name: (0.3, ew_hi) for t in ew_tracks},
                                          dt=cfg.get('schedule_dt_s', .05))
        ew_end = max([t.junction_times()[1] for t in ew_tracks] + [mix['min_ew_green_s']])
        ns_start = ew_end + mix['all_red_s']
        sig = Signal(world, ew_end, ns_start)
        ot_cfg = cfg.get('overtake', {})
        overtake = None
        if occl_moto:
            p_abs = dict(params, truck_eta_s=ns_start + params['truck_eta_s'])
            for _ in range(4):
                plan = plan_overtake(p_abs, s_conf, s_j, L_T, L_M, T_out=ot_cfg.get('T_out_s', .8), T_in=ot_cfg.get('T_in_s', .8),
                                     gap_ahead=ot_cfg.get('gap_ahead_m', 3.), gap_out_extra=ot_cfg.get('gap_out_extra_m', 2.))
                t_mj = (s_j - plan['moto_front0']) / params['moto_m_s']
                if t_mj >= ns_start + 1.:
                    break
                p_abs['truck_eta_s'] += ns_start + 1. - t_mj
            occl_moto_plan = plan
            overtake = Overtake(plan)
            sim = Overtake(plan); tt = 0.; k_line = []
            while tt < 120.:
                mf = plan['moto_front0'] + params['moto_m_s'] * tt; tf = plan['truck_front0'] + params['truck_m_s'] * tt
                k_line.append(sim.update(tt, mf, tf - L_T, tf, L_M)); tt += .05

            def lat_fn(t, sc, _k=k_line):
                kk = _k[min(len(_k) - 1, max(0, int(t / .05)))]
                return lateral_random(params, sc, s_j) * (1 - kk) + ot_cfg.get('lane_offset_m', 3.3) * kk
            T_track = Track('T', C, L_T, W_T, params['truck_m_s'], start_front=plan['truck_front0'], group='TM')
            M_track = Track('M', M_base, L_M, W_M, params['moto_m_s'], start_front=plan['moto_front0'], lateral=lat_fn, group='TM')
            result['overtake_plan'] = plan
            fixed = [T_track, M_track]
        elif yield_moto:
            # C: 트럭이 북쪽 정지선에 와서 서고(양보), 우리가 다 빠져나갈 때까지 기다림
            yd = mix['yield']; vt = params['truck_m_s']
            y_stopN = m.get_waypoint_xodr(3, 1, cfg.get('north_stop_line_s', cfg.get('entry_stop_line_s', 6.45))).transform.location.y - .25
            k_s = next(i for i in range(len(ext), len(C)) if C[i]['y'] >= y_stopN)
            s_stop = C_arc[k_s]
            t_stop = max(1., ns_start + yd['truck_stop_rel_s'])
            d_brk, t_brk = vt * vt / (2 * yd['decel']), vt / yd['decel']
            T_track = Track('T', C, L_T, W_T, vt, start_front=s_stop - d_brk - vt * max(0., t_stop - t_brk))
            truck_yield = dict(state='approach', s_stop=s_stop, y_stop=y_stopN, planned_stop_s=t_stop, stop_s=None, go_s=None, go_reason='')
            fixed = []
        else:
            # A: 트럭은 그냥 지나감. 칼치기 오토바이는 우리 차가 정지선을 넘을 때 만든다(아래 '오토바이 등장')
            eta_abs = ns_start + params['truck_eta_s']
            T_track = Track('T', C, L_T, W_T, params['truck_m_s'], start_front=s_conf - params['truck_m_s'] * eta_abs)
            fixed = [T_track]
        on_tracks = []
        for it in mix['oncoming']:
            tr = Track(it['name'], bg_routes[it['name']], CAR_L, CAR_W, it['v'])
            tr.set_entry(ns_start + it['entry']); on_tracks.append(tr)
        windows = {t.name: (0.3, ns_start - .5) for t in ew_tracks}
        windows.update({t.name: (ns_start + .3, 1e9) for t in on_tracks})
        movable = {t.name for t in ew_tracks + on_tracks}
        tracks, dropped, residual = resolve(ew_tracks + fixed + on_tracks, movable, windows,
                                            t_end=cfg.get('timeout_s', 60.) + 10., dt=cfg.get('schedule_dt_s', .05))
        if manual:
            # (가) 같은 시드로 반복 연습: 시드가 같으면 신호 시간·배경 차가 같아 우리 차 출발 시점이 거의 같음
            print('시드 %d · 남북 녹색(우리 차 출발 가능) %.1f 초 뒤 · 같은 상황 다시: bash run_demo.sh %s %s %s %.0f %d' % (
                seed, ns_start, 'truck-manual' if trig else 'truck-drive', 'cutin' if cutin_moto else 'yield', algorithm, lidar_range, seed),
                flush=True)
            if trig:
                key_hint = '신호 대기 중 누르면 예약' if cutin_moto else '자율차 출발 때 누르거나 미리 예약'
                print('스페이스 = 오토바이 출발(%s) · 목표 %.0f km/h · ESC 또는 q로 끝' %
                      (key_hint, mix['trigger']['kmh']), flush=True)
        result.update(truck_model=T.type_id, truck_length_m=L_T, signal=dict(ew_green_end_s=ew_end, ns_green_s=ns_start),
                      bg_dropped=[list(d) for d in ew_dropped + dropped], schedule_residual=residual,
                      schedule=[dict(name=t.name, v=t.v, appear_s=t.appear_t(), junction=t.junction_times()) for t in tracks])
        mrng = random.Random(mix['model_seed'])
        if yield_moto:
            tracks = tracks + [T_track]            # 트럭은 일정 검사에서 빼고(멈춰 서므로) 실행 중 따라가기로 처리
        for tr in tracks:
            if tr.name == 'T':
                bpx = None
            elif tr.name == 'M':
                bpx = first_blueprint(world, MOTOS)
            else:
                bpx = first_blueprint(world, [mrng.choice(CARS)] + CARS)
            movers[tr.name] = dict(track=tr, actor=T if tr.name == 'T' else None, bp=bpx, s_front=None, v=tr.v,
                                   v_target=tr.v, hidden=False, appeared=False, prev=None, vel=(0., 0.), lat=0.,
                                   a_up=2. if tr.name == 'T' else 4. if tr.name == 'M' else 3., slowed=False)

        geo = None; follower = None
        first = None; released = False; release_s = None; inner_allow_s = None; stop_s = None
        collide_s = None; collide_with = None; collide_info = None; min_gap = {}; min_gap_s = {}
        first_detect = None; moto_reach_s = None; truck_reach_s = None; A_stop_since = None
        last_flow = None; end_reason = None; overlaps = {}; u = carla.VehicleControl(); phase = '신호 대기'
        logged_ot = 0
        if not yield_moto:
            truck_yield = None
        # 오토바이 등장 기록(A·C 공통)
        moto = dict(type=mtype, trigger_s=None, spawned_s=None, skipped=None, plan=None, emerge_s=None, beside_s=None,
                    A_crossed_s=None, A_turn_s=None, A_center_s=None, line_s=None, v_at_turn=None, A_react_s=None)
        courtesy = {}                                   # (다) 맞은편 차가 교차로 안 우리 차에게 양보한 기록
        courtesy_on = cfg.get('courtesy_yield', True)
        courtesy_decel = cfg.get('courtesy_decel_m_s2', 4.)       # 이 감속으로 정지선 앞에 설 수 있을 때만 양보
        if cutin_moto:                                             # A: '다 정지'에 가깝게 조금 더 세게(급제동 6 m/s² 이하)
            courtesy_decel = cfg.get('courtesy_decel_cutin_m_s2', 6.)

        def north_stop_s(trk):
            """북쪽 접근로 정지선의 경로상 위치(앞끝 기준). 남쪽으로 오며 y 가 커지므로 처음 y >= 정지선 y 인 곳."""
            for i, pt in enumerate(trk.route):
                if pt['y'] >= north_line_y - .25:
                    return trk.arc[i] if i > 0 else None
            return None
        A_turn_y, A_turn_x = turn_start_y(A_route)
        A_arc = [0.]
        for qa, qb in zip(A_route, A_route[1:]):
            A_arc.append(A_arc[-1] + math.hypot(qb['x'] - qa['x'], qb['y'] - qa['y']))
        _exA = A.bounding_box.extent.x
        # 우리 차 앞끝이 중앙선(x=0)을 처음 넘는 경로 위치(차 중심 기준 호 길이)
        A_center_line_s = next((A_arc[i] for i, q in enumerate(A_route)
                                if q['x'] + _exA * math.cos(math.radians(q['yaw'])) <= 0.), A_arc[-1])
        turn_m_s = cfg['A'].get('turn_m_s', 7.)

        def A_s_now():
            k = min(range(len(A_route)), key=lambda i: (A_route[i]['x'] - atr.location.x) ** 2 + (A_route[i]['y'] - atr.location.y) ** 2)
            return A_arc[k]

        def pred_turn_s():
            """지금부터 ②(꺾기 시작)까지 예상 시간."""
            return time_to_cover(max(0., atr.location.y - A_turn_y), speed, 2., turn_m_s)

        def pred_center_line_s():
            """지금부터 우리 차 앞끝이 중앙선을 넘을 때까지 예상 시간."""
            return time_to_cover(max(0., A_center_line_s - A_s_now()), speed, 2., turn_m_s)

        def s_on_C(y):
            for i in range(len(C)):
                if C[i]['y'] >= y:
                    return C_arc[i]
            return C_arc[-1]

        def cutin_center_gap_m(t_turn, d_turn):
            """지금 오토바이 중심이 우리 차 중심보다 몇 m 뒤에 있어야 ② 기준 arrive_after_s 초에 나란해지는지
            (우리 차는 d_turn 을 t_turn 초에 가서 ② 에 닿는다고 예상)."""
            return params['moto_m_s'] * (mix['cutin']['arrive_after_s'] + t_turn) - d_turn

        def cutin_track(start_y, back_from, shift_to, gap):
            """칼치기 길(북쪽 진행): 우리 차로 뒤에서 오다가 곧 왼쪽(중앙선 쪽)으로 빠져 우리 차 왼쪽 면에서 gap_m 떨어져 지나고,
            back_from 부터 제 차로로 돌아간다. x_pass 는 곧게 선 우리 차 왼쪽 면 기준(꺾기 시작하면 그 자리로 몸통이 들어옴)."""
            cp = mix['cutin']; bb = A.bounding_box
            x_lane = A_route[0]['x']
            x_pass = x_lane - bb.extent.y - gap - W_M / 2
            shift_from = min(shift_to + cp['shift_len_m'], start_y - L_M - 2.)     # 우리 뒤 가까이 와서야 옆으로 빠짐
            shift_to = min(shift_to, shift_from - 4.)
            back_from = min(back_from, shift_to - 2.)
            # 길 자체는 우리 차로 직선. 옆으로 빠지기·돌아오기는 매 칸 옆 이동(lat_state)으로 처리 →
            # 마주 오는 차가 옆을 지나는 동안에는 덜 빠지거나 기다림(차 사이에 끼어 겹치지 않게)
            route = cutin_route(start_y=start_y, x_lane=x_lane, x_pass=x_lane, shift_from_y=start_y + 2., shift_to_y=start_y + 1.,
                                back_from_y=-1e3, back_to_y=-1e3 - 1.)
            for q in route:
                q['z'] = A_route[0].get('z', 0.)
            return Track('M', route, L_M, W_M, params['moto_m_s'], start_front=L_M), \
                dict(x_pass=x_pass, lat_pass=x_lane - x_pass, gap_used_m=gap, shift_from_y=shift_from, shift_to_y=shift_to,
                     back_from_y=back_from)

        def replan_cutin(now):
            """② 순간: 제 차로 복귀 지점만 '지금 우리 차 앞끝 바로 앞'으로 당긴다(앞부분 길은 그대로라 위치가 안 튐)."""
            mv = movers['M']
            if mv['actor'] is None or mv['hidden']:
                return
            a_front = min(p[1] for p in body(A))
            ml = mv['actor'].get_transform().location
            back_from = min(a_front - 1.5, ml.y - 3.)
            _, geo = cutin_track(moto['plan']['start_y'], back_from, moto['plan']['shift_to_req_y'], moto['plan']['gap_used_m'])
            mv.update(v_target=params['moto_m_s'], a_up=cfg.get('cutin_moto_a_up_m_s2', 6.))
            moto['plan'].update(geo, behind_at_turn_m=(ml.y - L_M / 2) - max(p[1] for p in body(A)), replan_s=now)
            result['events'].append(dict(event='오토바이 칼치기(우리 차 꺾기 시작, 오토바이 우리 뒤 %.0f m)' % moto['plan']['behind_at_turn_m'],
                                         sim_s=now, back_from_y=round(back_from, 2)))

        def spawn_moto(now):
            """A(칼치기)·C(트럭 양보 옆) 오토바이를 우리 차가 정지선을 넘을 때(①) 만든다.
            A 기준 = 우리 차가 실제로 핸들을 꺾기 시작한 순간(②), C 기준 = 우리 차 앞끝이 중앙선을 넘는 순간.
            만든 뒤에도 기준 순간까지는 우리 차 움직임에 맞춰 오토바이 속도를 계속 고친다(아래 '속도 맞추기')."""
            if moto['A_crossed_s'] is None:
                if yield_moto and truck_yield['state'] == 'go':
                    moto['skipped'] = '우리 차가 양보를 받지 않음(트럭 먼저 출발)'
                    result['events'].append(dict(event='오토바이 생략: ' + moto['skipped'], sim_s=now))
                return
            if yield_moto and truck_yield['state'] != 'yielding':
                moto['skipped'] = '트럭이 서기 전에 우리 차가 먼저 들어감' if truck_yield['state'] == 'approach' else '트럭이 이미 출발'
                result['events'].append(dict(event='오토바이 생략: ' + moto['skipped'], sim_s=now))
                return
            moto['trigger_s'] = moto['trigger_s'] or now
            vm = params['moto_m_s']
            t_turn = 0.
            preds = [Track(n, mv['track'].route, mv['track'].L, mv['track'].W, max(mv['v'], 0.), start_front=mv['s_front'],
                           lateral=(lambda t, sc, f=mv['lat_fn']: f(sc)) if mv.get('lat_fn') else None)
                     for n, mv in movers.items() if mv['appeared'] and not mv['hidden'] and mv['s_front'] is not None]
            for n, mv in movers.items():                  # 아직 안 나타난 차도 일정대로 넣어 검사(지금 시각 기준으로 옮김)
                tr = mv['track']
                if mv['appeared'] or mv['hidden'] or n == 'M':
                    continue
                if tr.start_front is None:
                    preds.append(Track(n, tr.route, tr.L, tr.W, tr.v, t_enter=tr.t_enter - now))
                else:
                    preds.append(Track(n, tr.route, tr.L, tr.W, tr.v, start_front=tr.front_at(now)))
            lat_fn = None
            queue_names = set()
            if cutin_moto:
                cp = mix['cutin']
                poly = body(A)
                a_rear, a_front = max(p[1] for p in poly), min(p[1] for p in poly)
                # ① 정지선 통과 때 만든다. 예상 ② 기준 arrive_after_s 초에 우리 옆에 오도록 출발 자리 계산.
                t_turn = 0. if moto['A_turn_s'] is not None else pred_turn_s()
                d_A = 0. if moto['A_turn_s'] is not None else max(0., atr.location.y - A_turn_y)   # ② 까지 우리 차가 갈 거리
                ex = A.bounding_box.extent.x
                D = max(ex + L_M / 2 + cp['min_behind_m'], cutin_center_gap_m(t_turn, d_A))       # 중심끼리 거리(뒤 +)
                if moto['A_turn_s'] is None and atr.location.y + D + L_M / 2 > cfg.get('cutin_max_start_y', 95.):
                    moto['trigger_s'] = None
                    return                  # 길이 모자라면 기다렸다가(우리 차가 더 가서) 만든다
                ys = min(atr.location.y + D + L_M / 2, cfg.get('cutin_max_start_y', 95.))
                # 복귀 지점: ② 때 우리 차 앞끝 바로 앞(아직 ② 전이면 꺾기 시작 자리로 예상, ② 에서 실제 자리로 다시 맞춤)
                shift_req = a_rear + cp['shift_margin_m']      # 지금 우리 뒤끝 + 3~9 m 에서 왼쪽으로 다 빠짐(우리 옆에 오기 전에)
                back_req = (a_front if moto['A_turn_s'] is not None else A_turn_y - ex) - 1.5
                gaps = [cp['gap_m']] + ([cfg.get('cutin_gap_fallback_m', .5)] if cp['gap_m'] > cfg.get('cutin_gap_fallback_m', .5) else [])
                gap_try = gaps[min(len(gaps) - 1, moto.get('gap_try', 0))]       # 마주 오는 차와 겹치면 다음 칸에 옆 간격 0.5 m 로 다시 시도
                mt, geo = cutin_track(ys, back_req, shift_req, gap_try)
                moto['lat_state'] = dict(v=0., blocked_s=0., max=0.)
                lat_fn = lambda sc, _st=moto['lat_state']: _st['v']
                plan = dict(geo, shift_to_req_y=shift_req, start_y=ys, behind_m=ys - L_M - a_rear, t_turn_pred=t_turn,
                            center_gap_m=D, gap_m=cp['gap_m'], arrive_after_s=cp['arrive_after_s'])
            else:
                yd = mix['yield']; tm = movers['T']
                s_line = truck_yield['s_stop']                                # 북쪽 정지선(서 있는 트럭 앞끝) 경로 위치
                s_em = tm['s_front'] + 1.
                tl = T.get_transform().location
                t_rear = tl.y - T.bounding_box.extent.x                      # 트럭 뒤끝(북쪽)
                cars = []                                                     # 트럭 뒤 같은 차로의 맞은편 차(서 있거나 줄 서러 오는 중)
                for n, mv in movers.items():
                    if n in ('T', 'M') or mv['actor'] is None or mv['hidden'] or not mv['appeared']:
                        continue
                    lc = mv['actor'].get_transform()
                    if -3.3 < lc.location.x < 0. and abs((lc.rotation.yaw - 90. + 180) % 360 - 180) < 30 and lc.location.y < tl.y:
                        cars.append((lc.location.y, mv['actor'].bounding_box.extent.x, n))
                cars.sort(reverse=True)                                       # 트럭에 가까운 차부터
                # 기준: 우리 차 앞끝이 중앙선을 넘는 순간(예상 t_c) + line_offset_s(−1.0~0) 에 오토바이 앞끝이 정지선을 지남.
                # 줄 끝 뒤에서 빠지기 시작하는 곳(s_commit)부터는 제 속도로 달리고, 거기까지는 숨어서 속도를 맞춘다.
                t_c = pred_center_line_s()
                t_line = t_c + yd['line_offset_s']
                ahead = []
                for _ in range(3):                                            # 오토바이보다 앞(남쪽)에 있는 차는 모두 줄을 선다고 보고 줄 끝 예측
                    tail = min([t_rear - sum(2 * e + 2.5 for _, e, _ in ahead)] + [cy - e for cy, e, _ in ahead])
                    s_out1 = s_on_C(tail - yd['pullout_back_m']); s_out0 = s_out1 - yd['pullout_len_m']
                    s_commit = s_out0 - 2.
                    t_commit = t_line - (s_line - s_commit) / vm
                    s0f = s_commit - vm * max(0., t_commit); adjusted = ''
                    if t_commit <= 0.:
                        adjusted = '예상보다 늦음(빠지는 곳에서 바로 시작)'
                    if s0f < L_M:
                        s0f = L_M; adjusted = '경로 시작점 제한(속도를 올려 맞춤)'
                    y_spawn = Track('M', C, L_M, W_M, vm, start_front=s0f).pose_s(max(0., s0f - L_M / 2))[1]
                    ahead = [c for c in cars if c[0] > y_spawn]
                queue_names = {n for _, _, n in ahead}
                s_in0 = s_em - L_M / 2 + 1.5; s_in1 = s_in0 + yd['return_len_m']
                offset = W_T / 2 + yd['beside_gap_m'] + W_M / 2
                lat_fn = side_profile(s_out0, s_out1, offset, s_in0, s_in1)
                mt = Track('M', C, L_M, W_M, vm, start_front=s0f, lateral=lambda t, sc, f=lat_fn: f(sc))
                plan = dict(line_offset_s=yd['line_offset_s'], center_line_pred_s=now + t_c, line_pred_s=now + t_line,
                            s_line=s_line, s_commit=s_commit, beside_gap_m=yd['beside_gap_m'], offset_m=offset, queue_tail_y=tail,
                            s_out=[s_out0, s_out1], s_in=[s_in0, s_in1], adjusted=adjusted,
                            start_behind_queue_m=s_out0 - (s0f - L_M / 2))
            bad = conflicts([mt] + preds, t_end=min(25., (mt.length - mt.front_at(0)) / vm + 1.), margin=.1, only={'M'},
                            first_only=False)
            if yield_moto:          # 서 있는 트럭 뒤에 줄 선 차는 트럭을 못 지나므로(실제로는 멈춰 있음) 검사에서 뺌
                bad = [b for b in bad if (b[1] if b[0] == 'M' else b[0]) not in queue_names | {'T'}]
            if bad:
                if cutin_moto:
                    moto['gap_try'] = moto.get('gap_try', 0) + 1
                if now - moto['trigger_s'] > cfg.get('moto_max_wait_s', 2.):
                    other = bad[0][1] if bad[0][0] == 'M' else bad[0][0]
                    moto['skipped'] = '마주 오는 차와 경로가 겹쳐 생략(%s)' % other
                    tb = bad[0][2]; pm = mt.pose(tb); po = next((tr.pose(tb) for tr in preds if tr.name == other), None)
                    result['events'].append(dict(event='오토바이 생략: ' + moto['skipped'], sim_s=now, conflict_after_s=tb,
                                                 moto_xy=[round(v, 2) for v in pm[:2]] if pm else None,
                                                 other_xy=[round(v, 2) for v in po[:2]] if po else None))
                return
            sc0 = mt.front_at(0) - L_M / 2
            x, y, yaw = mt.pose_s(sc0)
            if lat_fn is not None:
                la = lat_fn(sc0); x, y = x + math.sin(yaw) * la, y - math.cos(yaw) * la
            zz = mt.route[min(len(mt.route) - 1, max(0, int(sc0 / .5)))].get('z', 0.)
            act = world.try_spawn_actor(first_blueprint(world, MOTOS), carla.Transform(
                carla.Location(x=x, y=y, z=zz + .4), carla.Rotation(yaw=math.degrees(yaw))))
            if act is None:
                return
            act.set_simulate_physics(False); owned.append(('M', act))
            movers['M'] = dict(track=mt, actor=act, bp=None, s_front=mt.front_at(0), v=vm, v_target=vm, hidden=False,
                               appeared=True, prev=None, vel=(0., 0.), lat=0., lat_fn=lat_fn, a_up=cfg.get('moto_a_up_m_s2', 6.), slowed=False)
            moto.update(spawned_s=now, plan=plan)
            result['events'].append(dict(event='오토바이 등장(%s)' % ('칼치기: 우리 뒤 %.0f m' % plan['behind_m'] if cutin_moto
                                                                    else '트럭 양보: 줄 뒤'), sim_s=now))
        def man_visible():
            """사람 오토바이가 화면·채점에 있나(스페이스 출발 방식은 길 끝에 닿으면 숨김)."""
            return not (trig and man.get('trig', {}).get('hidden'))

        # ---------------- 스페이스 출발 방식(control='trigger'): 사람은 출발 순간만, 오토바이는 그때 세운 계획대로만
        if trig:
            mcfg = cfg.get('manual', {}); tcfg = cfg.get('trigger', {})
            a_min_, a_max_ = tcfg.get('a_min_m_s2', 2.), tcfg.get('a_max_m_s2', 7.)
            a_predA = tcfg.get('A_pred_accel_m_s2', 2.)          # 우리 차 출발 가속 예상(② · 중앙선 시각 예측용)
            tg = man['trig'] = dict(key_s=None, space_prev=False, plan=None, trk=None, s_front=None, v=0., lat_fn=None,
                                    prev=None, v_target=mix['trigger']['kmh'] / 3.6, s_stage=None, s_meet=None,
                                    hidden=False, z=0., geo=None, A_released_at_key=None)

            def trig_pose(sf):
                trk = tg['trk']; sc = max(0., min(trk.length, sf - L_M / 2))
                x_, y_, yw_ = trk.pose_s(sc)
                if tg['lat_fn'] is not None:
                    lt = tg['lat_fn'](sc)
                    x_, y_ = x_ + math.sin(yw_) * lt, y_ - math.cos(yw_) * lt
                return x_, y_, yw_

            def trig_z(sf):
                """그 자리 길 높이(경로 점의 z). 북쪽 도로(도로 3)는 교차로 0 m → 끝 −3 m 로 내려가서, 한 높이로 두면 땅속에 묻힘."""
                trk = tg['trk']; sc = max(0., min(trk.length, sf - L_M / 2))
                i_ = max(0, min(len(trk.route) - 1, bisect.bisect_right(trk.arc, sc) - 1))
                return trk.route[i_].get('z', tg['z'])

            def trig_spawn(now_, trk, s_front, z):
                """정해진 길로만 움직이는 오토바이(물리 끔). 처음엔 정지."""
                tg.update(trk=trk, s_front=s_front, z=z)
                x_, y_, yw_ = trig_pose(s_front); z = trig_z(s_front)
                mbp = first_blueprint(world, MOTOS)
                if mbp.has_attribute('role_name'):
                    mbp.set_attribute('role_name', 'trigger_moto')
                act = world.try_spawn_actor(mbp, carla.Transform(carla.Location(x=x_, y=y_, z=z + .4), carla.Rotation(yaw=math.degrees(yw_))))
                if act is None:
                    return False
                act.set_simulate_physics(False); owned.append(('M', act))
                man.update(actor=act, spawn_s=now_); tg['prev'] = (x_, y_)
                result['events'].append(dict(event='출발 키 오토바이 생성(%s)' % ('우리 차 뒤' if cutin_moto else '트럭 뒤'),
                                             sim_s=now_, xy=[round(x_, 2), round(y_, 2)]))
                return True

            def road_z(x, y, z_guess):
                """지도에서 (x, y) 가장 가까운 차로의 높이. 지도가 못 주면 z_guess."""
                try:
                    wp_ = m.get_waypoint(carla.Location(x=x, y=y, z=z_guess))
                    if wp_ is not None:
                        return wp_.transform.location.z
                except Exception:
                    pass
                return z_guess

            def s_at_y_north(trk, y):
                """북쪽 진행 경로에서 처음 y 이하가 되는 경로 거리."""
                for i, q in enumerate(trk.route):
                    if q['y'] <= y:
                        return trk.arc[i]
                return trk.arc[-1]

            def trig_plan(now_):
                """스페이스가 눌렸고 우리 차가 출발했을 때 딱 한 번: 가속·출발 시각을 정함. 이후 바꾸지 않음."""
                vt, v0 = tg['v_target'], tg['v']
                sc = tg['s_front'] - L_M / 2
                if cutin_moto:
                    T_ = time_to_cover(max(0., atr.location.y - A_turn_y), speed, a_predA, turn_m_s)
                    D_ = tg['s_meet'] - sc
                    what = '우리 차 좌회전 시작(②) 때 왼쪽 %.2f m 옆' % mix['cutin']['gap_m']
                else:
                    off = mix['yield']['line_offset_s']
                    T_ = time_to_cover(max(0., A_center_line_s - A_s_now()), speed, a_predA, turn_m_s) + off
                    D_ = truck_yield['s_stop'] - tg['s_front']
                    what = '우리 차 앞끝이 중앙선 넘기 %.1f 초 전에 북쪽 정지선(트럭 옆 %.2f m)' % (-off, mix['yield']['beside_gap_m'])
                    # 트럭(과 그 뒤 차) 옆으로 빠지는 길: 지금 줄 끝 기준으로 한 번 정함
                    yd = mix['yield']; tl = T.get_transform().location
                    tail = tl.y - T.bounding_box.extent.x
                    _, ym_, _ = trig_pose(tg['s_front']); my_front = ym_ + L_M / 2
                    for n_, mv_ in movers.items():
                        if n_ == 'T' or mv_['actor'] is None or mv_['hidden'] or not mv_['appeared']:
                            continue
                        lc = mv_['actor'].get_transform()
                        if -3.3 < lc.location.x < 0. and abs((lc.rotation.yaw - 90. + 180) % 360 - 180) < 30 \
                                and my_front < lc.location.y < tl.y:
                            tail = min(tail, lc.location.y - mv_['actor'].bounding_box.extent.x)
                    s_out1 = s_on_C(tail - yd['pullout_back_m']); s_out0 = s_out1 - yd['pullout_len_m']
                    s_out0 = max(s_out0, sc + .5); s_out1 = max(s_out1, s_out0 + 3.)
                    s_in0 = truck_yield['s_stop'] - L_M / 2 + 2.5; s_in1 = s_in0 + yd['return_len_m']
                    offset = T.bounding_box.extent.y + yd['beside_gap_m'] + W_M / 2
                    tg['lat_fn'] = side_profile(s_out0, s_out1, offset, s_in0, s_in1)
                    tg['geo'] = dict(queue_tail_y=round(tail, 2), s_out=[round(s_out0, 2), round(s_out1, 2)],
                                     s_in=[round(s_in0, 2), round(s_in1, 2)], offset_m=round(offset, 2))
                p_ = plan_launch(D_, T_, v0, vt, a_min_, a_max_)
                tg['plan'] = dict(p_, t0=now_, s0=tg['s_front'], v0=v0, v=vt, T=T_, D=D_, meet_pred_s=now_ + T_, what=what)
                txt = {'맞춤': '맞춤', '늦음': '늦음(%.1f 초 늦게 도착 예상)' % (p_['late_s'] or 0.),
                       '일찍(기다렸다 출발)': '일찍 → %.1f 초 기다렸다 출발' % p_['t_wait'], '너무 가까움': '너무 가까움'}[p_['case']]
                print('출발 계획: 목표 %.0f km/h · 가속 %.1f m/s² · %.1f 초 뒤 %s · %s' % (vt * 3.6, p_['a'], T_, what, txt), flush=True)
                result['events'].append(dict(event='출발 계획(%s)' % p_['case'], sim_s=now_, target_kmh=round(vt * 3.6, 1),
                                             a=round(p_['a'], 2), t_wait=round(p_['t_wait'], 2), T=round(T_, 2), D=round(D_, 2)))

            def trig_step(now_, kst_):
                """매 칸: 스페이스 확인 → (우리 차 출발 뒤) 한 번 계획 → 계획대로 이동. 계획 뒤에는 우리 차를 보지 않음."""
                sp = bool(kst_.get('space'))
                if sp and not tg['space_prev'] and tg['key_s'] is None:
                    tg['key_s'] = now_; tg['A_released_at_key'] = released
                    print('스페이스 %.1f 초: %s' % (now_, '출발!' if released else '출발 예약(우리 차가 출발하면 맞춰서 감)'), flush=True)
                    result['events'].append(dict(event='스페이스(출발 키)', sim_s=now_, A_released=released))
                tg['space_prev'] = sp
                if man['actor'] is None or tg['hidden']:
                    return
                if tg['key_s'] is not None and tg['plan'] is None and released:
                    trig_plan(now_)
                pl = tg['plan']
                if pl is not None:
                    tr_ = now_ - pl['t0']
                    sf = pl['s0'] + dist_profile(tr_, pl['v0'], pl['v'], pl['a'], pl['t_wait'])
                    v_ = speed_profile(tr_, pl['v0'], pl['v'], pl['a'], pl['t_wait'])
                elif cutin_moto and tg['key_s'] is not None:
                    # 우리 차가 아직 신호 대기: 준비 자리까지 천천히 굴러가 섬(우리 차 뒤 6 m 보다 가까이 안 감)
                    v_ = tg['v']; rem = tg['s_stage'] - (tg['s_front'] - L_M / 2)
                    _, y_, _ = trig_pose(tg['s_front'])
                    gapA = (y_ - L_M / 2) - max(p_[1] for p_ in body(A))
                    if rem <= .05 or gapA < 6.:
                        v_ = max(0., v_ - 4. * dt)
                    elif rem <= v_ * v_ / 6. + .1:
                        v_ = max(0., v_ - 3. * dt)
                    else:
                        v_ = min(tcfg.get('stage_kmh', 20.) / 3.6, v_ + 2. * dt)
                    sf = tg['s_front'] + v_ * dt
                elif yield_moto:
                    # 트럭(또는 그 뒤 차) 뒤끝에서 follow_gap 떨어져 따라가다 같이 섬(트럭에 가려 있음)
                    gapF = tcfg.get('yield_follow_gap_m', 25.)
                    obs_ = []
                    for n_, mv_ in movers.items():
                        if mv_['appeared'] and not mv_['hidden'] and mv_['actor'] is not None:
                            t_ = mv_['actor'].get_transform(); b_ = mv_['actor'].bounding_box
                            obs_.append(dict(name=n_, x=t_.location.x, y=t_.location.y, yaw=math.radians(t_.rotation.yaw),
                                             ex=b_.extent.x, ey=b_.extent.y, vx=mv_['vel'][0], vy=mv_['vel'][1]))
                    hits_ = path_hits(tg['trk'], tg['s_front'], 0., obs_, max(tg['v'] ** 2 / 14. + 8., gapF + 25.))
                    v_ = tg['v']; want = params['truck_m_s'] + 3.
                    for g_, vo_, _n in hits_:
                        want = 0. if g_ < gapF else min(want, math.sqrt(2 * 3. * (g_ - gapF)) + max(0., vo_))
                    v_ = min(want, v_ + 3. * dt) if want >= v_ else max(want, v_ - 6. * dt, 0.)
                    sf = tg['s_front'] + v_ * dt
                else:
                    v_, sf = 0., tg['s_front']                     # A: 스페이스 전에는 그 자리에 서 있음
                end_ = tg['trk'].length + L_M / 2
                sf = max(tg['s_front'], min(end_, sf))
                tg['s_front'], tg['v'] = sf, v_
                if sf >= end_ - .05:
                    tg['hidden'] = True                            # 길 끝: 숨김(채점·장애물에서 빠짐)
                    man['actor'].set_transform(carla.Transform(carla.Location(x=tg['prev'][0], y=tg['prev'][1], z=HIDE_Z)))
                    return
                x_, y_, yw_ = trig_pose(sf)
                vx_, vy_ = (x_ - tg['prev'][0]) / dt, (y_ - tg['prev'][1]) / dt
                if math.hypot(vx_, vy_) > .3:
                    yw_ = math.atan2(vy_, vx_)
                tg['prev'] = (x_, y_); man['vel'] = (vx_, vy_)
                man['actor'].set_transform(carla.Transform(carla.Location(x=x_, y=y_, z=trig_z(sf) + .02), carla.Rotation(yaw=math.degrees(yw_))))

            if cutin_moto:
                # A: 우리 차와 같은 순간, 우리 차 뒤끝에서 cutin_behind_m 뒤(같은 차로), 정지. 길은 지금 한 번 정함:
                #   곧은 우리 차 왼쪽 면에서 gap_m 떨어진 선(우리 차가 정지선 어디에 서 있어도 그 옆을 지나도록,
                #   정지선에 선 우리 차 뒤끝 + 3~9 m 까지는 옆으로 다 빠짐) → 우리 차 ② 자리 앞끝을 지나면 제 차로
                ex_A, ey_A = A.bounding_box.extent.x, A.bounding_box.extent.y
                yr0 = math.radians(p0['yaw'])
                back = ex_A + mcfg.get('cutin_behind_m', 25.) + L_M / 2
                xc, yc = p0['x'] - back * math.cos(yr0), p0['y'] - back * math.sin(yr0)
                cp = mix['cutin']; x_lane = A_route[0]['x']
                x_pass = x_lane - ey_A - cp['gap_m'] - W_M / 2
                A_rear_stop = entry_inner.stop_front_y + 2 * ex_A
                start_y = yc + L_M / 2
                y_s1 = A_rear_stop + cp['shift_margin_m']
                y_s0 = min(y_s1 + cp['shift_len_m'], start_y - L_M - .5); y_s1 = min(y_s1, y_s0 - 4.)
                y_b0 = A_turn_y - ex_A - 1.5
                route_ = cutin_route(start_y=start_y, x_lane=x_lane, x_pass=x_pass, shift_from_y=y_s0, shift_to_y=y_s1,
                                     back_from_y=y_b0, back_to_y=y_b0 - 10.)
                for q in route_:
                    q['z'] = road_z(q['x'], q['y'], p0.get('z', 0.))     # 북쪽 도로는 내려가므로 점마다 길 높이
                trkA = Track('M', route_, L_M, W_M, 0., start_front=L_M)
                tg['geo'] = dict(x_pass=round(x_pass, 3), gap_m=round(cp['gap_m'], 3), shift_from_y=round(y_s0, 2),
                                 shift_to_y=round(y_s1, 2), back_from_y=round(y_b0, 2), A_rear_stop_y=round(A_rear_stop, 2))
                tg['s_meet'] = s_at_y_north(trkA, A_turn_y)       # 오토바이 중심이 ② 때 우리 차 중심과 나란한 곳
                # 준비 자리: 정지선에 선 우리 차가 출발하는 순간 여기서 가속하면 ② 에 맞음(목표 속도마다 다름)
                d_ref = (entry_inner.stop_front_y + ex_A) - A_turn_y
                T_ref = time_to_cover(max(0., d_ref), 0., a_predA, turn_m_s)
                vt_ = tg['v_target']; a_lo_ = min(a_max_, max(a_min_, vt_ / max(T_ref, .1)))
                tg['s_stage'] = tg['s_meet'] - dist_profile(T_ref, 0., vt_, (a_lo_ + a_max_) / 2)
                tg['geo'].update(stage_y=round(trkA.pose_s(max(0., tg['s_stage']))[1], 2), T_ref=round(T_ref, 2))
                if not trig_spawn(0., trkA, L_M, p0.get('z', 0.)):
                    raise RuntimeError('출발 키 오토바이 생성 실패(우리 차 뒤)')

        moto_brake_s = None; forced_by_A = {}
        wall0 = time.monotonic()
        for k in range(int(cfg.get('timeout_s', 60.) / dt) + 1):
            if manual:
                man['pacer'].wait()                   # 사람이 몰 수 있게 실제 시간에 맞춤
            world.tick(10.)
            snap = world.get_snapshot()
            if first is None:
                first = snap.timestamp.elapsed_seconds
            now = snap.timestamp.elapsed_seconds - first
            if manual:
                kst = inp.read(now)
                if inp.quit:
                    man['quit'] = True; end_reason = '중단(ESC)'; break
                if man['keys_kind'] == 'pygame' and k % 2 == 0:
                    inp.show(man['frame'])
                if yield_moto and man['actor'] is None and now >= T_track.appear_t() + mcfg.get('yield_after_truck_s', 1.):
                    # C: 트럭이 나오고 1초 뒤, 트럭이 처음 나온 자리(북쪽 도로 끝)에 정지 상태로
                    s0c = max(T_track.front_at(T_track.appear_t()), L_T) - L_T / 2
                    x0, y0, yw0 = T_track.pose_s(s0c)
                    z0 = C[max(0, min(len(C) - 1, bisect.bisect_right(C_arc, s0c) - 1))].get('z', 0.)   # 그 자리 길 높이
                    if drive:
                        spawn_manual(now, x0, y0, z0, math.degrees(yw0))
                    else:
                        trig_spawn(now, Track('M', C, L_M, W_M, 0., start_front=s0c + L_M / 2), s0c + L_M / 2, z0)
            t0 = time.perf_counter()
            while not scans.empty():
                ts, tr_, raw = scans.get_nowait()
                gz = tr_.location.z - 2.2 if tr_.location.z < 2.1 else 0.
                pts = world_points(tr_, raw, (-160., 160., -180., 110.), ground_z=gz)
                rear.ingest_points(ts, pts)
                window.append((ts, pts)); window = [w for w in window if ts - w[0] <= .15]
                if occl:
                    entry.set_scan(ts, (tr_.location.x, tr_.location.y), [p for _, ps in window for p in ps])
            if drops:
                raise RuntimeError('LiDAR 처리 큐 누락')
            if cfg.get('show_signal_overlay', False):
                sig.draw(now)              # 가상 신호 표시(기본 끔)

            # ---------------- A 상태(시험 차량의 장애물로 쓰기 위해 먼저 읽음)
            atr = A.get_transform(); avel = A.get_velocity(); speed = avel.length()
            ab = A.bounding_box
            if trig:
                if man['actor'] is not None:
                    # 지난 프레임 위치와 속도는 아래 판정에서도 사용.
                    mtr = man['actor'].get_transform()
                    man['v'] = man['trig']['v']
                    man['vmax'] = max(man['vmax'], man['v'])
                trig_step(now, kst)
            if drive and man['actor'] is not None:
                mtr = man['actor'].get_transform(); man['v'] = man['actor'].get_velocity().length()
                man['vmax'] = max(man['vmax'], man['v'])
                c_ = man['driver'].update(kst, man['v'], dt)
                man['actor'].apply_control(carla.VehicleControl(throttle=c_['throttle'], brake=c_['brake'], steer=c_['steer']))
                if k % 3 == 0:
                    man['keys_log'].append((round(now, 2), ''.join(n_[0] for n_ in ('up', 'down', 'left', 'right') if kst[n_]),
                                            round(man['v'] * 3.6, 1)))
            if manual and man['actor'] is not None and man_visible():
                if spectator is not None and man['view'] == 'moto':
                    yr = math.radians(mtr.rotation.yaw)
                    if cutin_moto:
                        mf = cfg.get('manual', {}).get('camera', dict(back_m=6., up_m=2.4, pitch=-8.))
                    else:   # C: 트럭 너머 교차로·우리 차가 보이게 더 높이
                        mf = cfg.get('manual', {}).get('camera_yield', dict(back_m=9., up_m=7.5, pitch=-22.))
                    spectator.set_transform(carla.Transform(
                        carla.Location(x=mtr.location.x - mf['back_m'] * math.cos(yr), y=mtr.location.y - mf['back_m'] * math.sin(yr),
                                       z=mtr.location.z + mf['up_m']),
                        carla.Rotation(pitch=mf['pitch'], yaw=mtr.rotation.yaw)))
            if manual and yield_moto and cfg.get('manual', {}).get('A_marker', True) and k % 3 == 0 and (drive or man['view'] == 'moto'):
                # C: 우리 차 위 3.5 m 에 작은 표시등(트럭에 가려도 보이게 높이). 빨강 = 아직 정지선에서 대기,
                # 노랑 = 출발함(정지선 넘기 전), 초록 = 정지선 넘음(이때부터 오토바이 판정 성립)
                col_ = carla.Color(0, 220, 0) if moto['A_crossed_s'] is not None else \
                    (carla.Color(240, 200, 0) if released else carla.Color(230, 0, 0))
                try:
                    mk_ = cfg.get('manual', {}).get('A_marker_size', dict(z_m=3.5, point=.18, line=.03))
                    world.debug.draw_point(carla.Location(x=atr.location.x, y=atr.location.y, z=atr.location.z + mk_['z_m']),
                                           size=mk_['point'], color=col_, life_time=4 * dt)
                    world.debug.draw_line(carla.Location(x=atr.location.x, y=atr.location.y, z=atr.location.z + 1.6),
                                          carla.Location(x=atr.location.x, y=atr.location.y, z=atr.location.z + mk_['z_m'] - .15),
                                          thickness=mk_['line'], color=col_, life_time=4 * dt)
                except Exception:
                    pass
            if camera_mode == 'follow' and spectator is not None and not (manual and man['view'] == 'moto' and man['actor'] is not None
                                                                          and man_visible()):
                fc = cfg.get('follow_camera', dict(back_m=7.5, up_m=3.2, pitch=-12.))
                if cutin_moto:      # A: 뒤에서 다가오는 오토바이가 보이게 더 뒤·위에서
                    fc = cfg.get('follow_camera_cutin', dict(back_m=12., up_m=5.5, pitch=-17.))
                yr = math.radians(atr.rotation.yaw)
                spectator.set_transform(carla.Transform(
                    carla.Location(x=atr.location.x - fc['back_m'] * math.cos(yr), y=atr.location.y - fc['back_m'] * math.sin(yr),
                                   z=atr.location.z + fc['up_m']),
                    carla.Rotation(pitch=fc['pitch'], yaw=atr.rotation.yaw)))
            A_ob = dict(name='A', is_A=True, x=atr.location.x, y=atr.location.y, yaw=math.radians(atr.rotation.yaw),
                        ex=ab.extent.x, ey=ab.extent.y, vx=avel.x, vy=avel.y)

            # ---------------- 시험 관리 차량 이동(일정 + 앞길 감속)
            A_cleared_on = min(p[0] for p in body(A)) < -3.6          # 우리 차 몸통이 맞은편 차로(x>-3.6)를 다 빠져나감
            A_in_west = max(p[0] for p in body(A)) < JUNCTION_BOX[0]    # 우리 차 몸통이 모두 서쪽 도로로 들어감
            if cutin_moto:
                # A: 우리 차가 정지선을 넘은 뒤(①)부터 서쪽 도로에 다 들어갈 때까지 맞은편 차는 정지선에서 기다림(ⓑ)
                A_in_junction = released and moto['A_crossed_s'] is not None and not A_in_west
                courtesy_release = A_in_west
            else:
                A_in_junction = released and moto['A_crossed_s'] is not None and not A_cleared_on \
                    and any(in_box(px, py) for px, py in body(A))       # 앞끝이 교차로 칸 안에 들어와 있을 때만
                courtesy_release = A_cleared_on
            Mv = movers.get('M')
            if cutin_moto and A_cleared_on and Mv is not None and Mv['actor'] is not None and not Mv['hidden'] \
                    and moto['A_turn_s'] is not None and not moto.get('early_back_s'):
                ml = Mv['actor'].get_transform().location
                if ml.y - L_M / 2 - .5 < moto['plan']['back_from_y'] - 1e-6:
                    moto['early_back_s'] = -1.                # 이미 복귀 구간
                else:
                    # 우리 차가 맞은편 차로를 다 빠져나감 → 오토바이도 곧바로 제 차로로(풀려난 맞은편 차와 엇갈리지 않게)
                    nb = ml.y - L_M / 2 - .5
                    moto['plan'].update(back_from_y=nb); moto['early_back_s'] = now
                    result['events'].append(dict(event='오토바이 제 차로 복귀(우리 차가 빠져나감)', sim_s=now))
            obstacles = [A_ob]
            for n, mv in movers.items():
                if mv['appeared'] and not mv['hidden'] and mv['actor'] is not None:
                    trn = mv['actor'].get_transform(); bb = mv['actor'].bounding_box
                    obstacles.append(dict(name=n, x=trn.location.x, y=trn.location.y, yaw=math.radians(trn.rotation.yaw),
                                          ex=bb.extent.x, ey=bb.extent.y, vx=mv['vel'][0], vy=mv['vel'][1]))
            if manual and man['actor'] is not None and man_visible():   # 배경 차·트럭이 사람 오토바이를 앞차로 보고 감속
                mbb = man['actor'].bounding_box
                if trig:
                    mvx, mvy = man.get('vel', (0., 0.))
                else:
                    mvv = man['actor'].get_velocity(); mvx, mvy = mvv.x, mvv.y
                obstacles.append(dict(name='M', x=mtr.location.x, y=mtr.location.y, yaw=math.radians(mtr.rotation.yaw),
                                      ex=mbb.extent.x, ey=mbb.extent.y, vx=mvx, vy=mvy))
            for n, mv in movers.items():
                trk = mv['track']
                if mv['hidden']:
                    continue
                if not mv['appeared']:
                    if now + 1e-9 < trk.appear_t():
                        continue
                    mv['s_front'] = trk.front_at(now); mv['appeared'] = True
                elif mv['s_front'] is not None and mv['actor'] is not None:
                    look = mv['v'] ** 2 / (2 * 7.) + 8.
                    follow_phase = n == 'M' and cutin_moto and moto['A_turn_s'] is None
                    hits = path_hits(trk, mv['s_front'], mv.get('lat_fn') or mv['lat'],
                                     [o for o in obstacles if o['name'] != n and not (follow_phase and o['name'] == 'A'
                                                                                      and moto['lat_state']['v'] > .8 * moto['plan']['lat_pass'])],
                                     look, opposite=(n == 'M' and yield_moto))   # C 오토바이는 마주 오는 차에 양보(A 는 옆으로 붙어 피함)
                    pace_C = n == 'M' and yield_moto and moto['plan'] and mv['s_front'] < moto['plan']['s_commit']
                    if follow_phase:
                        # A ①~②: 예상 ② 를 매 칸 다시 계산해, ② 기준 arrive_after_s 초에 나란해지도록 속도를 고침
                        D_now = mv['actor'].get_transform().location.y - atr.location.y
                        D_des = cutin_center_gap_m(pred_turn_s(), max(0., atr.location.y - A_turn_y))
                        mv['v_target'] = min(1.3 * params['moto_m_s'], max(0., params['moto_m_s'] + (D_now - D_des) / 1.0))
                        if A_stop_since is not None and A_stop_since >= moto['A_crossed_s'] and now - A_stop_since > .8:
                            mv['v_target'] = params['moto_m_s']   # 우리 차가 서서 기다리면 오토바이는 그냥 지나감(서로 기다리기 방지)
                            moto['plan'].setdefault('pace_abort_s', now)
                    elif pace_C:
                        # C: 줄 뒤에 숨어 있는 동안 '중앙선 순간 + line_offset_s' 에 정지선을 지나도록 속도를 고침
                        vm_ = params['moto_m_s']; pl = moto['plan']
                        t_commit = pred_center_line_s() + mix['yield']['line_offset_s'] - (pl['s_line'] - pl['s_commit']) / vm_
                        mv['v_target'] = min(1.3 * vm_, max(0., (pl['s_commit'] - mv['s_front']) / max(.3, t_commit)))
                    elif n == 'M' and yield_moto and moto['plan'] and not moto['plan'].get('committed_s'):
                        mv['v_target'] = params['moto_m_s']; moto['plan']['committed_s'] = now
                        moto['plan']['v_at_commit_m_s'] = round(mv['v'], 2)
                    nv = follow_speed(mv['v'], mv['v_target'], [(g, vo) for g, vo, _ in hits], dt, a_up=mv['a_up'],
                                      buffer=2. if n == 'M' else 2.5)
                    if n == 'T' and truck_yield is not None and truck_yield['state'] in ('approach', 'yielding'):
                        yd = mix['yield']   # C: 정지선에 맞춰 서기(양보)
                        nv = min(nv, follow_speed(mv['v'], mv['v_target'], [(truck_yield['s_stop'] - mv['s_front'], 0.)], dt,
                                                  a_up=mv['a_up'], a_brake=yd['decel'], a_max=yd['decel'] + 1.5, buffer=0.))
                    if hits and min(hits)[2] == 'A' and nv < mv['v'] - 2.5 * dt and n not in forced_by_A and not follow_phase:
                        forced_by_A[n] = now          # A 때문에 상대가 2.5 m/s² 넘게 감속 = 양보 위반(충돌은 피했어도 기록)
                        result['events'].append(dict(event='A 때문에 상대 급감속(양보 위반)', name=n, sim_s=now,
                                                     gap_m=round(min(hits)[0], 2)))
                    if courtesy_on and (n.startswith('N') or (n == 'T' and cutin_moto)):
                        # (다) 우리 차가 교차로에 들어와 있으면 맞은편 차가 정지선에 서서 기다림
                        # (A: 정지선 통과 ~ 서쪽 도로 진입, C: 교차로 칸 안 ~ 맞은편 차로 빠져나감)
                        cs = mv.setdefault('courtesy', dict(state=None, s_stop=north_stop_s(trk)))
                        if cs['state'] is None and A_in_junction and cs['s_stop'] is not None:
                            d_line = cs['s_stop'] - mv['s_front']
                            if d_line >= mv['v'] ** 2 / (2 * courtesy_decel) and d_line > -.3:
                                cs['state'] = 'yield'; courtesy[n] = dict(start_s=now, v=round(mv['v'], 2), d_m=round(d_line, 2))
                                result['events'].append(dict(event='맞은편 차 양보(우리 차가 교차로 안)', name=n, sim_s=now,
                                                             d_m=round(d_line, 2), v_m_s=round(mv['v'], 2)))
                            elif d_line <= -.3 or d_line < mv['v'] ** 2 / (2 * courtesy_decel):
                                cs['state'] = 'pass'              # 이미 정지선을 넘었거나 편하게 못 섬 → 그냥 감(앞길 감속은 그대로)
                        if cs['state'] == 'yield':
                            if courtesy_release:
                                cs['state'] = 'done'; courtesy[n]['end_s'] = now
                                result['events'].append(dict(event='맞은편 차 양보 끝(우리 차가 %s)' % ('서쪽 도로로 들어감' if cutin_moto
                                                                                         else '빠져나감'), name=n, sim_s=now))
                            else:
                                nv = min(nv, follow_speed(mv['v'], mv['v_target'], [(cs['s_stop'] - mv['s_front'], 0.)], dt,
                                                          a_up=mv['a_up'], a_brake=courtesy_decel - 1., a_max=courtesy_decel + 1.,
                                                          buffer=0.))
                    if nv < .7 * mv['v_target'] and not mv['slowed']:
                        mv['slowed'] = True
                        result['events'].append(dict(event='시험 차량 감속(앞길에 %s)' % (hits[0][2] if hits else '?'), name=n, sim_s=now))
                        if n == 'M' and moto_brake_s is None:
                            moto_brake_s = now
                    elif nv > .95 * mv['v_target']:
                        mv['slowed'] = False
                    mv['v'] = nv
                    mv['s_front'] += nv * dt
                if mv['s_front'] >= trk.length:
                    if mv['actor'] is not None:
                        lp = mv['actor'].get_transform().location
                        mv['actor'].set_transform(carla.Transform(carla.Location(x=lp.x, y=lp.y, z=HIDE_Z)))
                    mv['hidden'] = True
                    continue
                sc = mv['s_front'] - trk.L / 2
                x, y, yaw = trk.pose_s(sc)
                lat = 0.
                if n == 'M' and cutin_moto and moto.get('lat_state') is not None:
                    # 칼치기 옆 이동: 빠지는 구간(shift_from_y 부터)에서 x_pass 까지 왼쪽으로, back_from_y 부터 제 차로로.
                    # 마주 오는 차(남쪽으로 가는 차)가 옆을 지나면 그 차와 0.2 m 이상 떨어지는 만큼만 빠짐(나머지는 기다림).
                    pl = moto['plan']; st = moto['lat_state']
                    fy = y - L_M / 2
                    want = pl['lat_pass'] if (fy <= pl['shift_from_y'] and fy > pl['back_from_y']) else 0.
                    cap_on = 1e9
                    for o in obstacles:
                        if o['name'] in ('A', 'M') or abs(o['y'] - y) > o['ex'] + L_M / 2 + 6.:
                            continue
                        if abs((math.degrees(o['yaw']) - 90. + 180) % 360 - 180) > 35:
                            continue                                  # 남쪽으로 가는 차만
                        cap_on = min(cap_on, max(0., x - (o['x'] + o['ey'] + .2 + W_M / 2)))
                    if (want > 0. or st['v'] > 0.) and speed < 1.:
                        # 우리 차가 꺾다가 서서 앞을 막고 있으면 그 앞끝을 0.3 m 떨어져 돌아 지나감(최대 x_pass 보다 2 m 더 왼쪽).
                        # 우리 차가 서지 않고 계속 꺾어 들어오면 돌지 않음 → 부딪히면 우리 판단 실패
                        ys_ = [p_[0] for p_ in body(A) if fy - 8. <= p_[1] <= y + 1.]
                        if ys_:
                            want = max(want, min(pl['lat_pass'] + 2., A_route[0]['x'] - (min(ys_) - .3 - W_M / 2)))
                    if cap_on < want:
                        want = cap_on; st['blocked_s'] += dt               # 마주 오는 차가 먼저(차 사이에 끼지 않음)
                    rate = min(2.5, .3 * max(mv['v'], 2.)) * dt        # 옆으로 최대 초당 2.5 m(진행 방향 약 17° 이내)
                    st['v'] += max(-rate, min(rate, want - st['v']))
                    st['max'] = max(st['max'], st['v'])
                if n == 'M' and mv.get('lat_fn') is not None:
                    lat = mv['lat_fn'](sc)
                    x, y = x + math.sin(yaw) * lat, y - math.cos(yaw) * lat
                elif n == 'M' and occl_moto:
                    tm = movers['T']
                    kk = overtake.update(now, mv['s_front'], tm['s_front'] - tm['track'].L, tm['s_front'], L_M) \
                        if tm['s_front'] is not None else 0.
                    lat = lateral_random(params, sc, s_j) * (1 - kk) + ot_cfg.get('lane_offset_m', 3.3) * kk
                    x, y = x + math.sin(yaw) * lat, y - math.cos(yaw) * lat
                mv['lat'] = lat
                if mv['prev'] is not None:
                    vx, vy = (x - mv['prev'][0]) / dt, (y - mv['prev'][1]) / dt
                    mv['vel'] = (vx, vy)
                    if n == 'M' and math.hypot(vx, vy) > .3:
                        yaw = math.atan2(vy, vx)
                mv['prev'] = (x, y)
                z = trk.route[min(len(trk.route) - 1, max(0, int(sc / .5)))].get('z', 0.)
                tf = carla.Transform(carla.Location(x=x, y=y, z=z + .02), carla.Rotation(yaw=math.degrees(yaw)))
                if mv['actor'] is None:
                    act = world.try_spawn_actor(mv['bp'], carla.Transform(carla.Location(x=x, y=y, z=z + .4), tf.rotation))
                    if act is None:
                        mv['appeared'] = False; mv['prev'] = None    # 다음 칸에 다시 시도
                        continue
                    act.set_simulate_physics(False)
                    owned.append((n, act)); mv['actor'] = act
                    result['events'].append(dict(event='등장(시험 관리)', name=n, sim_s=now))
                mv['actor'].set_transform(tf)
            if overtake is not None:
                for e in overtake.events[logged_ot:]:
                    result['events'].append(dict(event='오토바이 ' + e[1], sim_s=e[0], s=e[2]))
                logged_ot = len(overtake.events)
            Mm, Tm = movers.get('M'), movers['T']
            if Mm is not None and Mm['appeared'] and not Mm['hidden'] and moto_reach_s is None and Mm['s_front'] is not None:
                if (occl_moto and not params['right_turn'] or yield_moto) and Mm['s_front'] >= s_conf:
                    moto_reach_s = now
                if cutin_moto and Mm['actor'] is not None and Mm['actor'].get_transform().location.y <= win0['y_max']:
                    moto_reach_s = now
            if yield_moto and Mm is not None and moto['line_s'] is None and Mm['s_front'] is not None and moto['plan'] \
                    and Mm['s_front'] >= moto['plan']['s_line']:
                moto['line_s'] = now            # 오토바이 앞끝이 북쪽 정지선을 지남
                result['events'].append(dict(event='오토바이가 북쪽 정지선을 지남', sim_s=now, v_m_s=round(Mm['v'], 2)))
            if yield_moto and Mm is not None and moto['emerge_s'] is None and Mm['s_front'] is not None \
                    and Mm['s_front'] >= Tm['s_front']:
                moto['emerge_s'] = now          # 오토바이 앞이 서 있는 트럭 앞을 지남 = 튀어나옴
                result['events'].append(dict(event='오토바이가 트럭 옆으로 튀어나옴', sim_s=now))
            if cutin_moto and Mm is not None and moto['beside_s'] is None and Mm['actor'] is not None \
                    and Mm['actor'].get_transform().location.y <= atr.location.y:
                moto['beside_s'] = now          # 오토바이가 우리 차 옆(중심 기준)에 옴
                result['events'].append(dict(event='오토바이가 우리 차 왼쪽 옆에 옴', sim_s=now,
                                             A_turning=abs((atr.rotation.yaw - A_route[0]['yaw'] + 180) % 360 - 180) > 8.))
            if truck_yield is not None:
                tmv = movers['T']
                if truck_yield['state'] == 'approach' and tmv['appeared'] and tmv['v'] < .1 \
                        and truck_yield['s_stop'] - tmv['s_front'] < 1.5:
                    truck_yield.update(state='yielding', stop_s=now)
                    result['events'].append(dict(event='트럭이 정지선에 서서 양보', sim_s=now))
                elif truck_yield['state'] == 'yielding':
                    A_cleared = released and min(p[0] for p in body(A)) < -3.6
                    timeout = moto['A_crossed_s'] is None and now - max(truck_yield['stop_s'], ns_start) > mix['yield']['max_s']
                    if A_cleared or timeout:
                        truck_yield.update(state='go', go_s=now, go_reason='우리 차가 지나감' if A_cleared else '우리 차가 안 들어와 양보 접음')
                        result['events'].append(dict(event='트럭 출발(%s)' % truck_yield['go_reason'], sim_s=now))
            if truck_reach_s is None and Tm['s_front'] is not None and Tm['s_front'] >= s_conf:
                truck_reach_s = now

            # ---------------- 자율차 A: 신호 + 센서 판단 + 경로 추종
            if follower is None:
                geo = steering_geometry(A.get_physics_control(), atr, A.bounding_box)
                follower = RouteFollower(A_route, geo['wheelbase_m'], geo['rear_x_m'], geo['max_angle_deg'], lookahead=2.)
                result['steering_geometry'] = geo
            steer, info = follower.update(atr.location.x, atr.location.y, math.radians(atr.rotation.yaw), now)
            ego = dict(x=atr.location.x, y=atr.location.y, speed=speed)
            to_line = (atr.location.y - 2.4) - entry_inner.stop_front_y     # 정지선까지 남은 거리(북쪽 진행)
            if sig.phase(now) != 'NS_GREEN' and not released:
                dec = dict(allowed=False, target_m_s=min(cfg['A'].get('turn_m_s', 7.), math.sqrt(2 * 1.8 * max(0., to_line))),
                           reason='신호 대기(%s)' % sig.phase(now))
            else:
                entry_inner.route = A_route; entry_inner.route_index = follower.index
                dec = entry.update(now, ego, rear.tracks, cfg['A'].get('turn_m_s', 7.))
                if inner_allow_s is None and entry_inner.allowed:
                    inner_allow_s = now
            if stop_s is None and speed < .1 and not dec['allowed'] and to_line < 2. and sig.phase(now) == 'NS_GREEN':
                stop_s = now
            desired = dec['target_m_s'] if not dec['allowed'] else cfg['A'].get('turn_m_s', 7.)
            phase = ('신호 대기' if sig.phase(now) != 'NS_GREEN' else '진입 대기') if not dec['allowed'] else '좌회전'
            if dec['allowed'] and not released:
                released, release_s = True, now
                result['events'].append(dict(event='진입 출발', sim_s=now, reason=dec['reason'], occlusion=dec.get('occlusion')))
            turn_decision = None
            if released and atr.location.x > -8:
                g = guard.update(now, ego, rear.tracks, A_route, follower.index, desired)
                turn_decision = g
                if g['stop']:
                    desired, phase = 0., '회전 위험 정지'
                elif g.get('target_m_s', desired) < desired - 1e-6:
                    desired, phase = g['target_m_s'], '회전 위험 감속'
                if phase != last_flow:
                    em = guard.last_emergency
                    result['events'].append(dict(event=phase, sim_s=now, reason=g['reason'],
                                                 emergency=dict(id=em['id'], d_m=round(em['d_m'], 2), v_est_m_s=round(em['v_est_m_s'], 2),
                                                                box=[[round(c, 2) for c in pt] for pt in em['box']]) if em else None))
                    last_flow = phase
            if info['remaining_m'] < 3.:
                desired = 0.
            u = carla.VehicleControl(steer=steer, manual_gear_shift=True, gear=1)
            if desired <= 0:
                u.brake = 1.
            elif speed > desired + .15:
                u.brake = min(.35, max(.08, .22 * (speed - desired)))
            else:
                u.throttle = max(.06, min(.45, .45 * (desired - speed)))
            A.apply_control(u)
            timings.append(time.perf_counter() - t0)
            if monitor is not None:
                turning_risk = phase in ('회전 위험 정지', '회전 위험 감속')
                entry_risk = phase == '진입 대기'
                ids = []
                reason = dec['reason']
                if turning_risk:
                    reason = turn_decision['reason']
                    emergency = guard.last_emergency
                    track_id = emergency['id'] if emergency else turn_decision.get('threat_id')
                    if track_id is not None:
                        ids = [track_id]
                elif entry_risk:
                    ids = list(dec.get('approaching_ids') or [])
                risk_active = turning_risk or entry_risk
                monitor.publish(
                    dict(**pose(atr), frame=snap.frame, sim_s=now, speed_m_s=speed,
                         target_speed_m_s=desired, throttle=u.throttle, brake=u.brake, steer=u.steer,
                         state=phase, sensor_reason=reason,
                         lidar_age_s=max(0., snap.timestamp.elapsed_seconds - window[-1][0]) if window else None),
                    lambda: [point for _, points in window for point in points if point[2] > .3],
                    rear.tracks, A_route, follower.index,
                    decision=dict(active=risk_active, ids=ids, kind='traffic',
                                  label='교차로 위험 판단',
                                  mode=('stop' if desired <= 0 else 'slow') if risk_active else None),
                    evaluation=dict(stop_line_gap_m=to_line if not released else None))
            A_stop_since = (A_stop_since if A_stop_since is not None else now) if speed < .3 else None
            if moto['A_crossed_s'] is None and released and to_line < 0.:
                moto['A_crossed_s'] = now
            if moto['A_turn_s'] is None and moto['A_crossed_s'] is not None and (
                    abs((atr.rotation.yaw - A_route[0]['yaw'] + 180) % 360 - 180) > cfg.get('turn_start_deg', 5.)
                    or atr.location.y <= A_turn_y):
                moto['A_turn_s'] = now                    # ② 우리 차가 실제로 핸들을 꺾기 시작
                result['events'].append(dict(event='우리 차 좌회전 시작(②)', sim_s=now))
                if cutin_moto and moto['spawned_s'] is not None:
                    moto['v_at_turn'] = movers['M']['v']
                    replan_cutin(now)
            if moto['A_center_s'] is None and moto['A_crossed_s'] is not None and min(p[0] for p in body(A)) <= 0.:
                moto['A_center_s'] = now                  # 우리 차 앞끝이 중앙선을 넘음
                result['events'].append(dict(event='우리 차 중앙선 진입', sim_s=now))
            if moto['spawned_s'] is not None and moto['A_react_s'] is None and phase.startswith('회전 위험'):
                moto['A_react_s'] = now
            if (cutin_moto or yield_moto) and moto['spawned_s'] is None and moto['skipped'] is None and not manual:
                spawn_moto(now)

            # ---------------- 채점(정답 좌표, 판단에는 안 씀)
            pa = body(A)
            others = {n: mv['actor'] for n, mv in movers.items() if mv['actor'] is not None and mv['appeared'] and not mv['hidden']}
            if manual and man['actor'] is not None and man_visible():
                others['M'] = man['actor']
            speed_of = lambda n_: man['v'] if (manual and n_ == 'M') else movers[n_]['v']
            polys = {n: body(a) for n, a in others.items()}
            for n, pg in polys.items():
                gd = polygon_distance(pa, pg)
                if gd < min_gap.get(n, 1e9):
                    min_gap[n], min_gap_s[n] = gd, now
                if collide_s is None and gd <= 0.:
                    collide_s, collide_with = now, n
                    before_line = to_line > -.5
                    stopped_s = now - A_stop_since if A_stop_since is not None else 0.
                    collide_info = dict(other=n, A_speed_m_s=speed, A_stopped_s=stopped_s, A_before_stop_line=before_line,
                                        other_speed_m_s=speed_of(n), A_xy=[atr.location.x, atr.location.y],
                                        blame='피할 수 없음(A 정지선 앞 정지 중 받힘)' if (before_line and stopped_s >= 1.) else 'A 판단')
                    result['events'].append(dict(event='충돌(차체 겹침)', sim_s=now, **collide_info))
            names = sorted(polys) if not manual else []      # 수동: 우리 차 충돌만 기록(다른 물체끼리는 안 봄)
            for i, a in enumerate(names):                  # 시험 관리 차량끼리 겹침(시나리오 오류 확인용, 0이어야 정상)
                for b in names[i + 1:]:
                    if (a, b) not in overlaps and polygon_distance(polys[a], polys[b]) <= 0.:
                        overlaps[(a, b)] = now
            if first_detect is None and 'M' in others:
                mc = others['M'].get_transform().location
                for t in rear.tracks:
                    if not t['observed']:
                        continue
                    cx, cy = (t['lo'][0] + t['hi'][0]) / 2, (t['lo'][1] + t['hi'][1]) / 2
                    if math.hypot(cx - mc.x, cy - mc.y) < 2.5:
                        first_detect = dict(sim_s=now, track_id=t['id'], hits=t['hits'],
                                            overtake_phase=overtake.phase if overtake else '칼치기',
                                            distance_A_m=math.hypot(mc.x - atr.location.x, mc.y - atr.location.y),
                                            M_to_conflict_m=(mc.y - win0['y_max']) if cutin_moto else
                                            ((s_conf - Mm['s_front']) if Mm is not None and Mm['s_front'] is not None else ''),
                                            M_xy=[mc.x, mc.y])
                        break
            sg = sig.phase(now)
            for name, actor in [('A', A)] + sorted(others.items()):
                trn = actor.get_transform()
                rows.append(dict(frame=snap.frame, sim_s=now, vehicle=name, **pose(trn),
                                 speed_m_s=speed if name == 'A' else speed_of(name),
                                 throttle=u.throttle if name == 'A' else '', brake=u.brake if name == 'A' else '',
                                 steer=u.steer if name == 'A' else '',
                                 state=phase if name == 'A' else (overtake.phase if (name == 'M' and overtake) else ''),
                                 signal=sg))

            if manual and man['actor'] is not None and man_visible() and man['decision'] is None:
                jd = man['judge']
                mb = man['actor'].bounding_box
                if cutin_moto:
                    dec_ = jd.update_cutin(now, dict(x=atr.location.x, y=atr.location.y, yaw=atr.rotation.yaw, ey=ab.extent.y),
                                           dict(x=mtr.location.x, y=mtr.location.y, ey=mb.extent.y), man['v'],
                                           window_open=moto['A_crossed_s'] is not None and not A_in_west,
                                           collided_with_A=collide_with == 'M')
                else:
                    tl_ = T.get_transform().location
                    dec_ = jd.update_yield(now, dict(x=mtr.location.x, y=mtr.location.y, yaw=mtr.rotation.yaw, ex=mb.extent.x), man['v'],
                                           window_open=moto['A_crossed_s'] is not None and not A_cleared_on,
                                           truck_yielding=truck_yield is not None and truck_yield['state'] == 'yielding',
                                           truck_x=tl_.x)
                if dec_ is not None:
                    dec_ = dict(dec_, A_speed_kmh=round(speed * 3.6, 1), A_stopped=speed < .3,
                                rel_s=round(now - (moto['A_turn_s'] if cutin_moto else moto['A_center_s']), 2)
                                if (moto['A_turn_s'] if cutin_moto else moto['A_center_s']) is not None else '')
                    man['decision'] = dec_
                    result['events'].append(dict(event='수동 판정: %s %.1f km/h(%s)' % (dec_['result'], dec_['kmh'], dec_['how']), sim_s=now))
                    print('판정: %s · %.1f km/h · %s' % (dec_['result'], dec_['kmh'], dec_['how']), flush=True)
            if collide_s is not None and now - collide_s > 1.:
                end_reason = '충돌'; break
            A_done = released and (atr.location.x < -14. or info['remaining_m'] < 3.)
            if manual and A_done:
                end_reason = '통과'; break
            if moto['skipped'] is not None:
                M_done = True
            elif Mm is None:
                M_done = False
            elif cutin_moto:
                M_done = Mm['hidden'] or (Mm['actor'] is not None and Mm['actor'].get_transform().location.y < conflict_y - 20.)
            else:
                M_done = Mm['hidden'] or (Mm['appeared'] and Mm['s_front'] is not None and Mm['s_front'] > s_conf + 25.)
            if A_done and M_done:
                end_reason = '통과'; break
        else:
            end_reason = '진입 안 함(시간 초과)' if not released else '시간 초과'

        result['status'] = end_reason
        # 대기 시간: 남북 녹색 이후 정지선 앞에서 기다린 시간(녹색 전에 선 경우 녹색부터 셈)
        wait_s = (release_s - max(stop_s if stop_s is not None else ns_start, ns_start)) if release_s is not None else None
        ev = {e[1]: e[0] for e in (overtake.events if overtake else [])}
        gM = min_gap.get('M')
        result['sweep_row'] = dict(
            seed=seed, algorithm=algorithm, lidar_range_m=lidar_range, assumed_kmh=assumed_kmh, moto_type=mix['moto_type'],
            moto_kmh=round(params['moto_kmh'], 2), headway_s=round(params['headway_s'], 3),
            lead_eff_s=round(occl_moto_plan['lead_eff_s'], 3) if occl_moto_plan else '',
            moto_skipped=moto['skipped'] is not None, moto_skip_reason=moto['skipped'] or '',
            cutin_gap_m=round((moto['plan'] or {}).get('gap_used_m', mix['cutin']['gap_m']), 3) if cutin_moto else '',
            cutin_gap_sampled_m=round(mix['cutin']['gap_m'], 3) if cutin_moto else '',
            cutin_arrive_after_s=round(mix['cutin']['arrive_after_s'], 2) if cutin_moto else '',
            cutin_behind_m=round(moto['plan']['behind_m'], 1) if (cutin_moto and moto['plan']) else '',
            yield_line_offset_s=round(mix['yield']['line_offset_s'], 2) if yield_moto else '',
            yield_line_actual_s=round(moto['line_s'] - moto['A_center_s'], 2) if (moto['line_s'] and moto['A_center_s']) else '',
            A_center_s=moto['A_center_s'] if moto['A_center_s'] is not None else '',
            cutin_lat_max_m=round((moto.get('lat_state') or {}).get('max', 0.), 2) if cutin_moto else '',
            cutin_lat_blocked_s=round((moto.get('lat_state') or {}).get('blocked_s', 0.), 2) if cutin_moto else '',
            moto_v_at_turn_kmh=round(moto['v_at_turn'] * 3.6, 1) if moto['v_at_turn'] is not None else '',
            moto_v_at_commit_kmh=round(moto['plan']['v_at_commit_m_s'] * 3.6, 1) if (moto['plan'] and moto['plan'].get('v_at_commit_m_s') is not None) else '',
            cutin_beside_actual_s=round(moto['beside_s'] - moto['A_turn_s'], 2) if (moto['beside_s'] and moto['A_turn_s']) else '',
            A_turn_s=moto['A_turn_s'] if moto['A_turn_s'] is not None else '',
            courtesy_yields=len(courtesy),
            yield_beside_gap_m=round(mix['yield']['beside_gap_m'], 3) if yield_moto else '',
            truck_stop_s=truck_yield['stop_s'] if truck_yield else '', truck_go_s=truck_yield['go_s'] if truck_yield else '',
            truck_go_reason=truck_yield['go_reason'] if truck_yield else '',
            A_crossed_s=moto['A_crossed_s'] if moto['A_crossed_s'] is not None else '',
            moto_trigger_s=moto['trigger_s'] if moto['trigger_s'] is not None else '',
            moto_emerge_s=moto['emerge_s'] if moto['emerge_s'] is not None else '',
            moto_beside_s=moto['beside_s'] if moto['beside_s'] is not None else '',
            detected_before_emerge=(first_detect is not None and moto['emerge_s'] is not None and first_detect['sim_s'] < moto['emerge_s']),
            A_react_s=moto['A_react_s'] if moto['A_react_s'] is not None else '',
            A_react_delay_s=round(moto['A_react_s'] - (moto['emerge_s'] or moto['spawned_s']), 2)
            if (moto['A_react_s'] is not None and (moto['emerge_s'] or moto['spawned_s']) is not None) else '',
            right_turn=params['right_turn'] if occl_moto else False, truck_kmh=round(params['truck_kmh'], 2),
            status=end_reason, collision=collide_s is not None, collision_with=collide_with or '',
            collision_blame=(collide_info or {}).get('blame', ''),
            min_gap_AM_m=round(gM, 3) if gM is not None else '',
            min_gap_AT_m=round(min_gap['T'], 3) if 'T' in min_gap else '',
            min_gap_any_m=round(min(min_gap.values()), 3) if min_gap else '',
            ns_green_s=round(ns_start, 2), release_s=release_s, inner_allow_s=inner_allow_s, stop_s=stop_s,
            wait_s=round(wait_s, 2) if wait_s is not None else None,
            truck_reach_s=truck_reach_s, moto_reach_s=moto_reach_s,
            moto_pullout_s=ev.get('추월 시작', ''), moto_ahead_s=ev.get('트럭 앞으로 나옴', ''), moto_return_s=ev.get('원래 차로 복귀', ''),
            moto_spawn_s=moto['spawned_s'] if moto['spawned_s'] is not None else '',
            moto_braked_s=moto_brake_s if moto_brake_s is not None else '',
            yield_violation=bool(forced_by_A), forced_brake_by_A=','.join(sorted(forced_by_A)),
            released_before_moto=(release_s is not None and moto_reach_s is not None and release_s < moto_reach_s),
            first_detect_s=first_detect['sim_s'] if first_detect else '',
            first_detect_dist_m=round(first_detect['distance_A_m'], 2) if first_detect else '',
            first_detect_to_conflict_m=round(first_detect['M_to_conflict_m'], 2) if (first_detect and first_detect['M_to_conflict_m'] != '') else '',
            first_detect_phase=first_detect['overtake_phase'] if first_detect else '',
            n_oncoming_bg=len([t for t in tracks if t.name.startswith('N')]),
            n_ew_bg=len([t for t in tracks if t.name[0] in 'EW']), bg_dropped=len(result['bg_dropped']),
            n_vehicles_total=len(tracks),
            scenario_overlaps=len(overlaps), scenario_error=bool(overlaps),
            decision_ms_mean=round(1000 * sum(timings) / max(1, len(timings)), 2),
            decision_ms_max=round(1000 * max(timings or [0.]), 2),
            occlusion_hidden_last_m=(entry.last or {}).get('hidden_m', '') if occl else '',
            occlusion_need_last_m=round((entry.last or {}).get('need_m', 0.), 1) if occl and entry.last else '',
            occlusion_unchecked_last_m=round((entry.last or {}).get('unchecked_beyond_m', 0.), 1) if occl and entry.last else '',
            accept_yield=accept_yield, yield_accepted=bool(accept_yield and yield_guard.accepted),
            wall_s=round(time.monotonic() - wall0, 1))
        if manual:
            d_ = man['decision'] or {}
            ref_ = moto['A_turn_s'] if cutin_moto else moto['A_center_s']
            if d_ and d_.get('rel_s') == '' and ref_ is not None:
                d_['rel_s'] = round(d_['sim_s'] - ref_, 2)       # 기준 순간(A: ②, C: 중앙선)보다 먼저면 음수
            man_out = dict(result=man['judge'].outcome(), decision=man['decision'], misses=man['judge'].misses[:10],
                           keys=man['keys_kind'], view=man['view'], max_kmh=round(man['vmax'] * 3.6, 1),
                           spawn_s=man['spawn_s'], real_time_ratio=man['pacer'].ratio(),
                           late_max_s=round(man['pacer'].late_max, 3), quit=man['quit'],
                           rule='A: 우리 차 왼쪽 옆(%.0f m 안)에 온 순간, C: 북쪽 정지선 통과 순간의 속도 >= %.0f km/h → 유효' % (
                               man['judge'].side_m, man['judge'].min_kmh))
            if trig:
                tg_ = man['trig']; pl_ = tg_['plan'] or {}
                man_out['trigger'] = dict(key_s=tg_['key_s'], A_released_at_key=tg_['A_released_at_key'],
                                          target_kmh=round(tg_['v_target'] * 3.6, 1), plan=pl_ or None, geo=tg_['geo'])
            result['manual'] = man_out
            sr_ = result['sweep_row']
            for k_ in ('collision_blame', 'scenario_overlaps', 'scenario_error', 'moto_kmh', 'moto_skipped', 'moto_skip_reason'):
                sr_.pop(k_, None)
            if trig:
                tg_ = man['trig']; pl_ = tg_['plan'] or {}
                want_rel = 0. if cutin_moto else mix['yield']['line_offset_s']      # 계획한 만남(A: ② 순간, C: 중앙선 기준)
                sr_.update(trigger_key_s=round(tg_['key_s'], 2) if tg_['key_s'] is not None else '',
                           trigger_key_before_A_go=(tg_['A_released_at_key'] is False),
                           trigger_plan_s=round(pl_['t0'], 2) if pl_ else '', trigger_case=pl_.get('case', ''),
                           trigger_target_kmh=round(tg_['v_target'] * 3.6, 1), trigger_accel=round(pl_['a'], 2) if pl_ else '',
                           trigger_wait_s=round(pl_['t_wait'], 2) if pl_ else '',
                           trigger_pred_late_s=round(pl_['late_s'], 2) if (pl_ and pl_.get('late_s') is not None) else '',
                           trigger_want_rel_s=round(want_rel, 2),
                           trigger_meet_err_s=round(d_['rel_s'] - want_rel, 2) if (d_ and d_.get('rel_s') not in (None, '')) else '')
            sr_.update(control=control, manual_result=man_out['result'], decision_how=d_.get('how', ''),
                       decision_s=round(d_['sim_s'], 2) if d_ else '', moto_kmh_at_decision=d_.get('kmh', ''),
                       decision_rel_s=d_.get('rel_s', ''), decision_left_m=d_.get('left_m', ''), decision_gap_m=d_.get('gap_m', ''),
                       decision_truck_side_m=d_.get('truck_side_m', ''), A_kmh_at_decision=d_.get('A_speed_kmh', ''),
                       A_stopped_at_decision=d_.get('A_stopped', ''), moto_max_kmh=man_out['max_kmh'],
                       real_time_ratio=man_out['real_time_ratio'])
            if collide_info:
                collide_info.pop('blame', None)
        result['first_detect'] = first_detect
        result['collision'] = collide_info
        result['moto'] = moto
        result['truck_yield'] = truck_yield
        result['min_gap_by_vehicle'] = {n: dict(m=round(v, 3), sim_s=min_gap_s[n]) for n, v in min_gap.items()}
        result['scenario_overlaps'] = [dict(pair=list(p), sim_s=t) for p, t in overlaps.items()] if not manual else []
        result['collision_sensor'] = collisions[:20]
        if occl:
            result['occlusion_history'] = entry.history[-200:]
    except Exception as e:
        result['errors'].append(dict(error=repr(e), trace=traceback.format_exc()))
        result['status'] = '오류'
    finally:
        if inp is not None:
            try:
                inp.close()                       # 터미널 설정·pygame 창 원래대로
            except Exception:
                pass
        # 모니터 시연은 불성립과 오류를 포함해 전체 회차를 기록.
        recorded = show_monitor or not manual or (result.get('manual', {}).get('result') in ('유효', '속도 미달')) \
            or bool(os.environ.get('TRUCK_MANUAL_KEEP_ALL'))         # 검사용: 불성립도 남김(기본 꺼짐)
        delayed_output = manual and not show_monitor
        stage_dir = Path(tempfile.mkdtemp(prefix='truck-manual-')) if delayed_output else out
        try:
            if spectator is not None and camera0 is not None:
                spectator.set_transform(camera0)
        except Exception as e:
            result['errors'].append(dict(stage='카메라 복원', error=repr(e)))
        try:
            if world is not None and client is not None:
                result['cleanup'] = cleanup_owned(client, world, owned, original, stage_dir / 'cleanup-stages.json')
        except Exception as e:
            result['errors'].append(dict(stage='정리', error=repr(e)))
        if manual and not recorded:
            if (stage_dir / 'cleanup-stages.json').exists():
                (stage_dir / 'cleanup-stages.json').unlink()        # 이번 실행이 방금 만든 임시 파일만 지움
            stage_dir.rmdir()
            why = '; '.join(m_['why'] for m_ in (man['judge'].misses if man['judge'] else [])[:3]) or \
                ('스페이스를 누르지 않음' if (trig and man.get('trig', {}).get('key_s') is None and not result['errors']) else
                 '오토바이가 판정 순간까지 오지 않음' if not result['errors'] else '오류: ' + result['errors'][0].get('error', ''))
            print('판정: 불성립 → 기록 안 함 (%s) · 우리 차 %s' % (why, result['status']), flush=True)
            if moto is not None and moto['A_crossed_s'] is not None:
                print('  우리 차: 정지선 통과 %.1f 초%s · 시드 %d' % (
                    moto['A_crossed_s'], (' · 좌회전 시작 %.1f 초' % moto['A_turn_s']) if moto['A_turn_s'] is not None else '', seed), flush=True)
            for e_ in result['errors'][:1]:
                print(e_.get('trace', e_.get('error', '')), flush=True)
            return 3
        if delayed_output:
            out.mkdir(parents=True, exist_ok=False)
            if (stage_dir / 'cleanup-stages.json').exists():
                shutil.move(str(stage_dir / 'cleanup-stages.json'), str(out / 'cleanup-stages.json'))
            stage_dir.rmdir()
        if rows and A_route:
            try:
                write_outputs(out, result, rows, movers, A_route, params, occl_moto)
            except Exception as e:
                result['errors'].append(dict(stage='기록', error=repr(e), trace=traceback.format_exc()))
        if monitor is not None:
            minimum_gap = result.get('sweep_row', {}).get('min_gap_any_m')
            evaluation = dict(
                status=result['status'], collisions=int(bool(result.get('collision'))),
                errors=len(result['errors']),
                min_body_gap_m=minimum_gap if isinstance(minimum_gap, (float, int)) else None,
            )
            result['monitor'] = monitor.close(result['status'], evaluation=evaluation)
        result['timings_ms'] = [round(1000 * t, 2) for t in timings[::10]]
        for n, d in source.items():
            (out / ('executed_' + n)).write_bytes(d)
        (out / 'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2, default=str))
        if manual:
            mo = result.get('manual') or dict(result='오류', decision=None)
            print('판정: %s · 오토바이 %s km/h · 우리 차 %s → 기록 %s' % (
                mo['result'], (mo['decision'] or {}).get('kmh', '?'), result['status'], out), flush=True)
            if moto is not None and moto['A_crossed_s'] is not None:
                print('  우리 차: 정지선 통과 %.1f 초%s · 판정 %.1f 초 · 시드 %d' % (
                    moto['A_crossed_s'], (' · 좌회전 시작 %.1f 초' % moto['A_turn_s']) if moto['A_turn_s'] is not None else '',
                    (mo['decision'] or {}).get('sim_s', float('nan')), seed), flush=True)
        else:
            print(result['status'], out, flush=True)
    return 0 if result['status'] in ('통과', '충돌', '진입 안 함(시간 초과)', '중단(ESC)') else 1


def write_outputs(out, result, rows, movers, A_route, params, occl_moto):
    """vehicles.csv, 오토바이 계획·실제 경로, 위에서 본 그림(paths.svg)."""
    if rows:
        keys = list(rows[0])
        with (out / 'vehicles.csv').open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    if 'M' in movers and A_route is not None:
        Mr = movers['M']['track']
        s_jj = result.get('s_junction', 0.)
        planned = []
        lf = movers['M'].get('lat_fn')
        for p, a in zip(Mr.route, Mr.arc):
            lat = lateral_random(params, a, s_jj) if occl_moto else (lf(a) if lf else 0.)
            yw = math.radians(p['yaw'])
            planned.append(dict(p, x=p['x'] + math.sin(yw) * lat, y=p['y'] - math.cos(yw) * lat))
        write_motorcycle_outputs(out, planned, dict(params, moto_type=result.get('moto_type'), overtake_plan=result.get('overtake_plan'),
                                                    moto=result.get('moto'),
                                                    note='계획 경로는 차로 안 무작위 옆 위치만 반영. 실제 움직임(추월·감속)은 M-trajectory.csv'), rows)
    if A_route is None or not rows:
        return
    track = lambda n: [(r['x'], r['y']) for r in rows if r['vehicle'] == n and r['z'] > HIDE_Z / 2]
    layers = [dict(points=[(p['x'], p['y']) for p in A_route], color='#9aa4b5', dash='4 4', width=1.5, label='A 계획')]
    bg = sorted({r['vehicle'] for r in rows} - {'A', 'T', 'M'})
    for i, n in enumerate(bg):
        layers.append(dict(points=track(n), color='#c9c7c1', width=2, label='다른 차' if i == 0 else ''))
    layers += [dict(points=track('A'), color='#2f6fd6', width=3, label='A 실제'),
               dict(points=track('T'), color='#55606b', width=6, label='트럭'),
               dict(points=track('M'), color='#c46a00', width=2.5, label='오토바이(%s)' % {'cutin': '칼치기', 'truck_yield': '트럭 양보 옆', 'truck_overtake': '트럭 앞 추월'}.get(result.get('moto_type'), ''))]
    marks = []
    if result.get('first_detect'):
        fx, fy = result['first_detect']['M_xy']; marks.append(dict(x=fx, y=fy, color='#14955a', label='처음 감지'))
    row = result.get('sweep_row', {})
    if row.get('release_s') is not None:
        ra = next((r for r in rows if r['vehicle'] == 'A' and r['sim_s'] >= row['release_s']), None)
        if ra:
            marks.append(dict(x=ra['x'], y=ra['y'], color='#2f6fd6', label='A 출발'))
    if row.get('moto_ahead_s') not in (None, ''):
        rm = next((r for r in rows if r['vehicle'] == 'M' and r['sim_s'] >= row['moto_ahead_s']), None)
        if rm:
            marks.append(dict(x=rm['x'], y=rm['y'], color='#c46a00', label='트럭 앞으로 나옴'))
    if result.get('collision'):
        cx, cy = result['collision']['A_xy']; marks.append(dict(x=cx, y=cy, color='#d03b3b', label='충돌'))
    mk = (result.get('manual') or {})
    title = '%s · %s · 오토바이 %s %s · LiDAR %.0f m · 차량 %s대' % (
        result['status'], result['algorithm'], {'cutin': '칼치기', 'truck_yield': '트럭 양보 옆', 'truck_overtake': '트럭 앞 추월'}.get(result.get('moto_type'), ''),
        ('수동 %s %s km/h' % (mk.get('result'), (mk.get('decision') or {}).get('kmh', '?'))) if mk else '%.0f km/h' % params['moto_kmh'],
        result['lidar_range_m'], row.get('n_vehicles_total', '?'))
    jy = result.get('junction_y', -10.6)
    write_paths_svg(out / 'paths.svg', [l for l in layers if len(l['points']) > 1], marks, title=title,
                    view=(-55., 55., jy - result['config'].get('svg_north_m', 110.), A_route[0]['y'] + 30.))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--seed', type=int)
    ap.add_argument('--algorithm', choices=['current', 'occlusion', 'occlusion-strict'])
    ap.add_argument('--lidar-range', type=float)
    ap.add_argument('--assumed-kmh', type=float)
    ap.add_argument('--moto-type', choices=['random', 'cutin', 'yield', 'overtake', 'occlusion'], default='random',
                    help='오토바이 유형 고정: cutin=A 칼치기, yield(=occlusion)=C 트럭 양보 옆, overtake=예전 교차로 앞 추월')
    ap.add_argument('--camera', choices=['follow', 'fixed', 'none'],
                    help='관전 화면: follow=우리 차 따라감(기본), fixed=교차로 내려다봄, none=그대로')
    ap.add_argument('--control', choices=['auto', 'trigger', 'manual'], default='auto',
                    help='trigger = 스페이스로 오토바이 출발 순간만 정함(나머지는 정해진 길·속도), '
                         'manual = 오토바이를 사람이 방향키로 몬다(↑ 가속, ↓ 감속, ←→ 방향, ESC 끝)')
    ap.add_argument('--keys', choices=['auto', 'pygame', 'terminal'], default='auto',
                    help='수동 입력: pygame 창(권장) 또는 터미널 방향키. auto = pygame 있으면 pygame')
    ap.add_argument('--view', choices=['moto', 'A'],
                    help='moto = CARLA 화면이 오토바이를 따라감(직접 조작 기본), A = CARLA 화면은 우리 차(스페이스 출발 기본)')
    ap.add_argument('--monitor', action='store_true', help='LiDAR 발표 모니터 사용 및 전체 회차 기록')
    a = ap.parse_args()
    raise SystemExit(run(a.output, a.config, a.seed, a.algorithm, a.lidar_range, a.assumed_kmh, a.moto_type, a.camera,
                         control=a.control, keys=a.keys, manual_view=a.view, show_monitor=a.monitor))
