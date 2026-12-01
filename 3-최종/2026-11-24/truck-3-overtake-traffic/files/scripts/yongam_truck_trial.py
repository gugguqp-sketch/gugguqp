"""맞은편 트럭을 앞지르는 오토바이 + 교차로 다른 차량: 좌회전 한 번만 도는 가벼운 시험(자동 반복용).

- 자율차 A: 물리 주행. 판단 입력은 자기 LiDAR(반사점), 자기 상태, 지도 경로뿐.
    algorithm=current          : 지금 진입 판단(FlowEntryGuard) + 회전 중 판단(FlowTurnGuard)
    algorithm=occlusion        : 위 진입 판단을 가림 확인(OcclusionEntryGate)으로 감쌈(LiDAR로 볼 수 있는 곳까지 확인)
    algorithm=occlusion-strict : 필요한 거리 전부를 직접 못 보면 출발하지 않음
- 시험 관리용 상대(정한 경로·속도로 정확히 움직임, 시드 고정 → 재현 가능, 서로 겹치지 않게 미리 검사):
    T  맞은편 트럭(직진)
    M  오토바이: 트럭 뒤에 숨어 오다가 중앙선 쪽으로 나와 트럭을 앞지르고, 교차로 들어가기 전에 제 차로로 돌아와
       60~100 km/h 그대로 교차로를 지남(15%는 우회전). headway_s = 돌아온 뒤 교차 구간 도착까지 시간
    L1.. 맞은편 앞차(트럭보다 먼저), R1.. 맞은편 뒤차(오토바이보다 뒤) — 직진·우회전·좌회전 무작위
    F1.. 우리 차 뒤에 줄 선 차(정지선까지만 따라옴), X.. 옆 도로(동·서) 신호 대기 차(정지)
- 채점(판단에는 안 씀): 차체 상자 겹침 = 충돌, 차량별 최소 간격, 오토바이를 처음 LiDAR로 잡은 시각·거리.
- 신호등 제어는 하지 않는다(남북 녹색, 동서 대기 상황으로 배치. A는 비보호 좌회전).

준비: CARLA 서버 + bash run_demo.sh prepare-signal (지도·배경 불러오기)
실행: .venv-carla/bin/python -B scripts/yongam_truck_trial.py --config configs/yongam/truck-occlusion-v1.json --output results/truck-한번 --seed 3
"""
import argparse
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
from yongam_truck_moto import (sample_params, PathMover, plan_overtake, Overtake, lateral_random, sample_traffic,
                               plan_traffic, settle_traffic, write_motorcycle_outputs, write_paths_svg)
from carla_trial_cleanup import cleanup_owned

ROOT = Path(__file__).resolve().parents[1]
TRUCKS = ['vehicle.carlamotors.european_hgv', 'vehicle.carlamotors.carlacola', 'vehicle.mitsubishi.fusorosa',
          'vehicle.tesla.cybertruck']
MOTOS = ['vehicle.kawasaki.ninja', 'vehicle.yamaha.yzf']
CARS = ['vehicle.audi.a2', 'vehicle.toyota.prius', 'vehicle.mini.cooper_s', 'vehicle.citroen.c3',
        'vehicle.nissan.micra', 'vehicle.mercedes.coupe_2020', 'vehicle.lincoln.mkz_2020', 'vehicle.audi.tt',
        'vehicle.dodge.charger_2020', 'vehicle.nissan.patrol_2021', 'vehicle.seat.leon', 'vehicle.chevrolet.impala']
# 맞은편(북쪽 도로 3, 차로 1)에서 출발하는 경로 종류. 좌회전 연결로 106: r3+1 → r2-1(동쪽)
yongam_routes.SPECS.setdefault('C_left', (3, 1, 106, 2, -1, 40.))
KIND_SPEC = dict(straight='C', right='B', left='C_left')
HIDE_Z = -100.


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


def run(out, config_path, seed=None, algorithm=None, lidar_range=None, assumed_kmh=None):
    out.mkdir(parents=True, exist_ok=False)
    cfg = json.loads(config_path.read_text())
    seed = cfg.get('seed', 0) if seed is None else seed
    algorithm = algorithm or cfg.get('algorithm', 'current')
    lidar_range = float(lidar_range or cfg.get('lidar_range_m', 45.))
    assumed_kmh = float(assumed_kmh or cfg.get('occlusion', {}).get('assumed_kmh', 60.))
    params = sample_params(seed, cfg.get('random'))
    tcfg = cfg.get('traffic', {})
    traffic = sample_traffic(seed, {k: v for k, v in tcfg.items() if k != 'enabled'}) if tcfg.get('enabled', True) \
        else dict(lead=[], trail=[], behind_A=[], cross=[], model_seed=0)
    dt = cfg.get('fixed_delta_s', 1 / 30)
    north_y = -(lidar_range + 10.)
    result = dict(status='실패', algorithm=algorithm, seed=seed, params=params, traffic_sample=traffic,
                  lidar_range_m=lidar_range, assumed_kmh=assumed_kmh, errors=[], events=[], config=cfg,
                  scope='맞은편 트럭을 앞지르는 오토바이 + 교차로 다른 차량 + A 비보호 좌회전. 보행자·주차 없음',
                  scoring='충돌=차체 상자 겹침(정답 좌표로 채점만). 판단에는 정답 좌표 미사용')
    source = {n: (ROOT / 'scripts' / n).read_bytes() for n in
              ['yongam_truck_trial.py', 'yongam_truck_moto.py', 'yongam_occlusion.py', 'yongam_flow_guard.py',
               'yongam_quick_entry.py', 'yongam_entry_guard.py', 'yongam_lidar_follow.py', 'lidar_tracking.py']}
    result['source_sha256'] = {n: hashlib.sha256(d).hexdigest() for n, d in source.items()}

    ft = dict(cfg['flow_turn'], track_speed_cap_m_s=cfg.get('north_track_max_speed_m_s', 32.),
              entry_sight_range_m=lidar_range, entry_sight_north_y=north_y)
    entry_inner = FlowEntryGuard(ft)
    occl = algorithm.startswith('occlusion')
    entry = OcclusionEntryGate(entry_inner, dict(cfg.get('occlusion', {}), assumed_m_s=assumed_kmh / 3.6,
                                                 max_range_m=lidar_range, turn_m_s=ft.get('turn_m_s', 4.),
                                                 cap_to_range=algorithm != 'occlusion-strict')) \
        if occl else entry_inner
    guard = FlowTurnGuard(ft)
    rear = WestLidar(roi=(-8., 8., north_y, 50.), max_velocity=cfg.get('north_track_max_speed_m_s', 32.), merge_gap=.9)
    rear.max_group_y_m = cfg.get('north_group_max_y_m', 13.)
    rear.merge_max_extent = cfg.get('merge_max_extent_m', 13.)
    if cfg.get('fast_track_gate', True):
        rear.tracker.along_gate_speed = cfg.get('track_gate_speed_m_s', 32.)

    world = client = original = None
    spectator = camera0 = None
    owned = []
    rows = []
    scans = queue.Queue(maxsize=128)
    drops = []
    window = []                                  # 가림 계산용 최근 0.15초 반사점
    timings = []
    movers = {}                                  # 맞은편에서 오는 시험 관리 차량(T, M, L*, R*)
    followers = []                               # 우리 차 뒤 차(F*)
    statics = {}                                 # 옆 도로 대기 차(X*)
    A_route = None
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
        # 관전 카메라(화면 보기 전용, 판단·센서와 무관): 우리 차 뒤 위쪽에서 교차로와 맞은편 차로가 보이게
        sp = cfg.get('spectator', dict(x=12., y=48., z=24., pitch=-26., yaw=-104.))
        if sp:
            spectator = world.get_spectator(); camera0 = spectator.get_transform()
            spectator.set_transform(carla.Transform(carla.Location(x=sp['x'], y=sp['y'], z=sp['z']),
                                                    carla.Rotation(pitch=sp['pitch'], yaw=sp['yaw'])))

        # ---------------- 경로: A 좌회전 / 맞은편 차량은 도로 3 시작점 뒤로 extension_m 더 길게(추월할 거리 확보)
        A_route = build_route(m, 'A', cfg['A']['start_s'], end_s_override=cfg['A'].get('end_s', 30.))
        o_start = cfg['moto']['start_s']
        ext = extend_back(m, 3, 1, o_start, cfg.get('approach_extension_m', 150.))
        ends_s = dict(straight=cfg['moto'].get('end_s', 45.), right=cfg['moto'].get('end_s_right', 50.),
                      left=cfg['moto'].get('end_s_left', 40.))
        bases = {k: ext + build_route(m, KIND_SPEC[k], o_start, end_s_override=ends_s[k]) for k in KIND_SPEC}
        C = bases['straight']; C_arc = arc_of(C)
        junction_y = m.get_waypoint_xodr(3, 1, 0.).transform.location.y
        stop_line_y = m.get_waypoint_xodr(1, 1, cfg.get('entry_stop_line_s', 6.45)).transform.location.y
        entry_inner.stop_front_y = stop_line_y + cfg.get('entry_stop_margin_m', .25)
        p0 = A_route[0]
        win0 = conflict_window(A_route, 0, dict(x=p0['x'], y=p0['y'], speed=0.), 3.)
        if win0 is None:
            raise RuntimeError('A 경로가 맞은편 차로를 지나지 않음(A start_s 확인)')
        conflict_y = win0['y_min']
        k_j = next(i for i in range(len(ext), len(C)) if C[i]['y'] >= junction_y)
        k_c = next(i for i in range(len(ext), len(C)) if C[i]['y'] >= conflict_y)
        s_j, s_conf = C_arc[k_j], C_arc[k_c]
        ends = {k: arc_of(r)[-1] for k, r in bases.items()}
        result.update(conflict_window=win0, stop_line_y=stop_line_y, junction_y=junction_y,
                      s_junction=s_j, s_conflict=s_conf, extension_m=C_arc[len(ext)] if ext else 0.)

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

        # ---------------- 트럭 먼저 생성(길이 측정) → 추월·배경 차 일정 계획
        tbp = first_blueprint(world, TRUCKS)
        tp = PathMover(C).pose()
        T = world.try_spawn_actor(tbp, carla.Transform(carla.Location(x=tp['x'], y=tp['y'], z=tp['z'] + .5), carla.Rotation(yaw=tp['yaw'])))
        if T is None:
            raise RuntimeError('트럭 생성 실패')
        owned.append(('T', T)); T.set_simulate_physics(False)
        L_T = 2 * T.bounding_box.extent.x
        L_M = cfg['moto'].get('length_m', 2.2)
        ot_cfg = cfg.get('overtake', {})
        plan = plan_overtake(params, s_conf, s_j, L_T, L_M, T_out=ot_cfg.get('T_out_s', .8), T_in=ot_cfg.get('T_in_s', .8),
                             gap_ahead=ot_cfg.get('gap_ahead_m', 3.), gap_out_extra=ot_cfg.get('gap_out_extra_m', 2.))
        if not plan['ok']:
            result['events'].append(dict(event='추월 거리 부족(시작 시각 조정)', plan=plan))
        overtake = Overtake(plan)
        items = plan_traffic(traffic, plan, params, s_conf, L_T, moto_len=L_M)
        items, dropped, residual = settle_traffic(items, plan, params, s_j, ends, L_T, L_M)
        result.update(truck_model=T.type_id, truck_length_m=L_T, overtake_plan=plan, background_dropped=dropped,
                      schedule_residual=residual)
        sched = [dict(name='T', kind='straight', v=params['truck_m_s'], front0=plan['truck_front0'], length=L_T, spawn_t=0.),
                 dict(name='M', kind='right' if params['right_turn'] else 'straight', v=params['moto_m_s'],
                      front0=plan['moto_front0'], length=L_M,
                      spawn_t=max(0., (L_M - plan['moto_front0']) / params['moto_m_s']))] + items
        result['schedule'] = sched
        mrng = random.Random(traffic['model_seed'])
        for it in sched:
            route = bases[it['kind']]
            movers[it['name']] = dict(it, route=route, mover=PathMover(route), actor=T if it['name'] == 'T' else None,
                                      hidden=False, s0=it['front0'] + it['v'] * it['spawn_t'] - it['length'] / 2,
                                      bp=None if it['name'] in ('T', 'M') else first_blueprint(world, [mrng.choice(CARS)] + CARS))
        movers['M']['bp'] = first_blueprint(world, MOTOS)
        Tm = movers['T']
        Tm['mover'].s = Tm['s0']; tp = Tm['mover'].pose()
        T.set_transform(carla.Transform(carla.Location(x=tp['x'], y=tp['y'], z=tp['z'] + .02), carla.Rotation(yaw=tp['yaw'])))

        # ---------------- 우리 차 뒤 차(F*), 옆 도로 대기 차(X*)
        A_len = 2 * A.bounding_box.extent.x
        back_s = cfg['A']['start_s'] + A_len / 2
        for i, f in enumerate(traffic['behind_A']):
            fbp = first_blueprint(world, [mrng.choice(CARS)] + CARS)
            s_f = back_s + f['gap_m'] + 2.4
            froute = build_route(m, 'A', s_f, end_s_override=cfg['A'].get('end_s', 30.))
            fm = PathMover(froute); fp = fm.pose()
            act = world.try_spawn_actor(fbp, carla.Transform(carla.Location(x=fp['x'], y=fp['y'], z=fp['z'] + .3), carla.Rotation(yaw=fp['yaw'])))
            if act is None:
                result['events'].append(dict(event='뒤차 생성 실패', name='F%d' % (i + 1))); continue
            act.set_simulate_physics(False)
            L_f = 2 * act.bounding_box.extent.x
            owned.append(('F%d' % (i + 1), act))
            followers.append(dict(name='F%d' % (i + 1), actor=act, mover=fm, v=0., length=L_f, y0=fp['y'], gap=f['gap_m']))
            back_s = s_f + L_f / 2
        for c in traffic['cross']:
            name = 'X%d%d%d' % (c['road'], c['lane'], c['index'] + 1)
            s_x = cfg.get('cross_first_s', 9.5) + c['index'] * 7.5 + c['jitter_m']
            wpt = m.get_waypoint_xodr(c['road'], c['lane'], s_x)
            if wpt is None:
                continue
            tr = wpt.transform
            act = world.try_spawn_actor(first_blueprint(world, [mrng.choice(CARS)] + CARS),
                                        carla.Transform(carla.Location(x=tr.location.x, y=tr.location.y, z=tr.location.z + .3), tr.rotation))
            if act is None:
                result['events'].append(dict(event='옆 도로 대기 차 생성 실패', name=name)); continue
            act.set_simulate_physics(False)
            owned.append((name, act)); statics[name] = act

        geo = None; follower = None
        first = None; released = False; release_s = None; inner_allow_s = None; stop_s = None
        collide_s = None; collide_with = None; min_gap = {}; min_gap_s = {}
        first_detect = None; moto_reach_s = None; truck_reach_s = None
        A_state_at_moto_reach = None; last_flow = None; end_reason = None
        overlaps = {}; u = carla.VehicleControl(); phase = '진입 대기'; logged_ot = 0
        Mm = movers['M']
        wall0 = time.monotonic()
        for k in range(int(cfg.get('timeout_s', 45.) / dt) + 1):
            world.tick(10.)
            snap = world.get_snapshot()
            if first is None:
                first = snap.timestamp.elapsed_seconds
            now = snap.timestamp.elapsed_seconds - first
            t0 = time.perf_counter()
            while not scans.empty():
                ts, tr, raw = scans.get_nowait()
                gz = tr.location.z - 2.2 if tr.location.z < 2.1 else 0.
                pts = world_points(tr, raw, (-160., 160., -180., 110.), ground_z=gz)
                rear.ingest_points(ts, pts)
                window.append((ts, pts)); window = [w for w in window if ts - w[0] <= .15]
                if occl:
                    entry.set_scan(ts, (tr.location.x, tr.location.y), [p for _, ps in window for p in ps])
            if drops:
                raise RuntimeError('LiDAR 처리 큐 누락')

            # ---------------- 시험 관리: 맞은편 차량 이동(정해진 일정 = 시각의 함수)
            for name, mv in movers.items():
                if mv['hidden'] or now + 1e-9 < mv['spawn_t']:
                    continue
                s_c = mv['s0'] + mv['v'] * (now - mv['spawn_t'])
                if s_c + mv['length'] / 2 >= mv['mover'].length - 1e-6:
                    if mv['actor'] is not None:
                        lp = mv['actor'].get_transform().location
                        mv['actor'].set_transform(carla.Transform(carla.Location(x=lp.x, y=lp.y, z=HIDE_Z)))
                    mv['hidden'] = True
                    result['events'].append(dict(event='경로 끝 도착(숨김)', name=name, sim_s=now))
                    continue
                mv['mover'].s = s_c
                q = mv['mover'].pose()
                if name == 'M':
                    tm = movers['T']
                    t_front = tm['s0'] + tm['v'] * now + tm['length'] / 2
                    kk = overtake.update(now, s_c + mv['length'] / 2, t_front - tm['length'], t_front, mv['length'])
                    lat = lateral_random(params, s_c, s_j) * (1 - kk) + ot_cfg.get('lane_offset_m', 3.3) * kk
                    yw = math.radians(q['yaw'])
                    q = dict(q, x=q['x'] + math.sin(yw) * lat, y=q['y'] - math.cos(yw) * lat)   # +: 중앙선 쪽
                    prev = mv.get('prev_xy')
                    if prev is not None and math.hypot(q['x'] - prev[0], q['y'] - prev[1]) > 1e-3:
                        q['yaw'] = math.degrees(math.atan2(q['y'] - prev[1], q['x'] - prev[0]))
                    mv['prev_xy'] = (q['x'], q['y'])
                tf = carla.Transform(carla.Location(x=q['x'], y=q['y'], z=q['z'] + .02), carla.Rotation(yaw=q['yaw']))
                if mv['actor'] is None:
                    act = world.try_spawn_actor(mv['bp'], carla.Transform(carla.Location(x=q['x'], y=q['y'], z=q['z'] + .4), tf.rotation))
                    if act is None:
                        continue                  # 다음 칸에 다시 시도(일정 시각 기준이라 위치는 그대로 맞음)
                    act.set_simulate_physics(False)
                    owned.append((name, act)); mv['actor'] = act
                    result['events'].append(dict(event='등장(시험 관리)', name=name, sim_s=now, s=s_c))
                mv['actor'].set_transform(tf)
            for e in overtake.events[logged_ot:]:
                result['events'].append(dict(event='오토바이 ' + e[1], sim_s=e[0], s=e[2]))
            logged_ot = len(overtake.events)
            s_M_front = Mm['s0'] + Mm['v'] * (now - Mm['spawn_t']) + Mm['length'] / 2
            if moto_reach_s is None and Mm['actor'] is not None and not Mm['hidden'] and s_M_front >= s_conf \
                    and Mm['kind'] == 'straight':
                moto_reach_s = now
            if truck_reach_s is None and Tm['s0'] + Tm['v'] * now + Tm['length'] / 2 >= s_conf:
                truck_reach_s = now

            # ---------------- 자율차 A: 센서 판단 + 경로 추종
            atr = A.get_transform(); speed = A.get_velocity().length()
            if follower is None:
                geo = steering_geometry(A.get_physics_control(), atr, A.bounding_box)
                follower = RouteFollower(A_route, geo['wheelbase_m'], geo['rear_x_m'], geo['max_angle_deg'], lookahead=2.)
                result['steering_geometry'] = geo
            steer, info = follower.update(atr.location.x, atr.location.y, math.radians(atr.rotation.yaw), now)
            ego = dict(x=atr.location.x, y=atr.location.y, speed=speed)
            entry_inner.route = A_route; entry_inner.route_index = follower.index
            dec = entry.update(now, ego, rear.tracks, cfg['A'].get('turn_m_s', 7.))
            if inner_allow_s is None and entry_inner.allowed:
                inner_allow_s = now
            to_line = (atr.location.y - 2.4) - entry_inner.stop_front_y     # 정지선까지 남은 거리(북쪽 진행)
            if stop_s is None and speed < .1 and not dec['allowed'] and to_line < 2.:
                stop_s = now
            desired = dec['target_m_s'] if not dec['allowed'] else cfg['A'].get('turn_m_s', 7.)
            phase = '진입 대기' if not dec['allowed'] else '좌회전'
            if dec['allowed'] and not released:
                released, release_s = True, now
                result['events'].append(dict(event='진입 출발', sim_s=now, reason=dec['reason'], occlusion=dec.get('occlusion')))
            if released and atr.location.x > -8:
                g = guard.update(now, ego, rear.tracks, A_route, follower.index, desired)
                if g['stop']:
                    desired, phase = 0., '회전 위험 정지'
                elif g.get('target_m_s', desired) < desired - 1e-6:
                    desired, phase = g['target_m_s'], '회전 위험 감속'
                if phase != last_flow:
                    result['events'].append(dict(event=phase, sim_s=now, reason=g['reason'])); last_flow = phase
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

            # ---------------- 우리 차 뒤 차: 앞차(A 또는 앞 뒤차) 뒤를 따라 정지선까지만(위치 지정, 북쪽 진행)
            pa = body(A)
            lead_rear_y = max(p[1] for p in pa)
            for f in followers:
                lim_y = max(entry_inner.stop_front_y + f['length'] / 2, lead_rear_y + f['gap'] + f['length'] / 2)
                s_max = max(f['mover'].s, f['y0'] - lim_y)
                want = min(cfg.get('behind_A_max_m_s', 6.), math.sqrt(2 * 2. * max(0., s_max - f['mover'].s)))
                f['v'] = min(want, f['v'] + 2.5 * dt) if want > f['v'] else max(want, f['v'] - 6. * dt)
                f['mover'].s = min(s_max, f['mover'].s + f['v'] * dt)
                q = f['mover'].pose()
                f['actor'].set_transform(carla.Transform(carla.Location(x=q['x'], y=q['y'], z=q['z'] + .02), carla.Rotation(yaw=q['yaw'])))
                lead_rear_y = q['y'] + f['length'] / 2

            # ---------------- 채점(정답 좌표, 판단에는 안 씀)
            others = {n: mv['actor'] for n, mv in movers.items() if mv['actor'] is not None and not mv['hidden']}
            others.update({f['name']: f['actor'] for f in followers}); others.update(statics)
            polys = {n: body(a) for n, a in others.items()}
            for n, pg in polys.items():
                gd = polygon_distance(pa, pg)
                if gd < min_gap.get(n, 1e9):
                    min_gap[n], min_gap_s[n] = gd, now
                if collide_s is None and gd <= 0.:
                    collide_s, collide_with = now, n
                    result['events'].append(dict(event='충돌(차체 겹침)', name=n, sim_s=now))
            names = sorted(polys)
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
                        first_detect = dict(sim_s=now, track_id=t['id'], hits=t['hits'], overtake_phase=overtake.phase,
                                            distance_A_m=math.hypot(mc.x - atr.location.x, mc.y - atr.location.y),
                                            M_to_conflict_m=s_conf - s_M_front, M_xy=[mc.x, mc.y])
                        break
            if moto_reach_s == now and A_state_at_moto_reach is None:
                A_state_at_moto_reach = dict(released=released, A_xy=[atr.location.x, atr.location.y], A_speed_m_s=speed)
            fv = {f['name']: f['v'] for f in followers}
            for name, actor in [('A', A)] + sorted(others.items()):
                trn = actor.get_transform()
                spd = speed if name == 'A' else movers[name]['v'] if name in movers else fv.get(name, 0.)
                rows.append(dict(frame=snap.frame, sim_s=now, vehicle=name, **pose(trn), speed_m_s=spd,
                                 throttle=u.throttle if name == 'A' else '', brake=u.brake if name == 'A' else '',
                                 steer=u.steer if name == 'A' else '',
                                 state=phase if name == 'A' else (overtake.phase if name == 'M' else '')))

            if collide_s is not None and now - collide_s > 1.:
                end_reason = '충돌'; break
            A_done = released and (atr.location.x < -14. or info['remaining_m'] < 3.)
            M_done = Mm['hidden'] or (Mm['actor'] is not None and s_M_front > s_conf + 25.)
            if A_done and M_done:
                end_reason = '통과'; break
        else:
            end_reason = '진입 안 함(시간 초과)' if not released else '시간 초과'

        result['status'] = end_reason
        # 대기 시간: 정지선 앞에서 완전히 선 시각부터 출발까지(서지 않고 들어갔으면 0)
        wait_s = (release_s - stop_s) if (release_s is not None and stop_s is not None) else (0. if release_s is not None else None)
        ev = {e[1]: e[0] for e in overtake.events}
        gM = min_gap.get('M')
        result['sweep_row'] = dict(
            seed=seed, algorithm=algorithm, lidar_range_m=lidar_range, assumed_kmh=assumed_kmh,
            moto_kmh=round(params['moto_kmh'], 2), headway_s=round(params['headway_s'], 3),
            lead_eff_s=round(plan['lead_eff_s'], 3), truck_eta_eff_s=round(plan['truck_eta_eff_s'], 2), lateral_m=round(params['lateral_m'], 3), right_turn=params['right_turn'],
            truck_kmh=round(params['truck_kmh'], 2), status=end_reason, collision=collide_s is not None,
            collision_with=collide_with or '', min_gap_AM_m=round(gM, 3) if gM is not None else '',
            min_gap_AT_m=round(min_gap['T'], 3) if 'T' in min_gap else '',
            min_gap_any_m=round(min(min_gap.values()), 3) if min_gap else '',
            release_s=release_s, inner_allow_s=inner_allow_s, stop_s=stop_s, wait_s=wait_s,
            truck_reach_s=truck_reach_s, moto_reach_s=moto_reach_s,
            moto_pullout_s=ev.get('추월 시작', ''), moto_ahead_s=ev.get('트럭 앞으로 나옴', ''), moto_return_s=ev.get('원래 차로 복귀', ''),
            released_before_moto=(release_s is not None and moto_reach_s is not None and release_s < moto_reach_s),
            first_detect_s=first_detect['sim_s'] if first_detect else '',
            first_detect_dist_m=round(first_detect['distance_A_m'], 2) if first_detect else '',
            first_detect_to_conflict_m=round(first_detect['M_to_conflict_m'], 2) if first_detect else '',
            first_detect_phase=first_detect['overtake_phase'] if first_detect else '',
            n_oncoming_bg=len(items), n_behind_A=len(followers), n_cross=len(statics), bg_dropped=len(dropped),
            scenario_overlaps=len(overlaps),
            decision_ms_mean=round(1000 * sum(timings) / max(1, len(timings)), 2),
            decision_ms_max=round(1000 * max(timings or [0.]), 2),
            occlusion_hidden_last_m=(entry.last or {}).get('hidden_m', '') if occl else '',
            occlusion_need_last_m=round((entry.last or {}).get('need_m', 0.), 1) if occl and entry.last else '',
            occlusion_unchecked_last_m=round((entry.last or {}).get('unchecked_beyond_m', 0.), 1) if occl and entry.last else '',
            wall_s=round(time.monotonic() - wall0, 1))
        result['first_detect'] = first_detect
        result['A_at_moto_reach'] = A_state_at_moto_reach
        result['min_gap_by_vehicle'] = {n: dict(m=round(v, 3), sim_s=min_gap_s[n]) for n, v in min_gap.items()}
        result['scenario_overlaps'] = [dict(pair=list(p), sim_s=t) for p, t in overlaps.items()]
        result['collision_sensor'] = collisions[:20]
        if occl:
            result['occlusion_history'] = entry.history[-200:]
    except Exception as e:
        result['errors'].append(dict(error=repr(e), trace=traceback.format_exc()))
        result['status'] = '오류'
    finally:
        try:
            if spectator is not None and camera0 is not None:
                spectator.set_transform(camera0)
        except Exception as e:
            result['errors'].append(dict(stage='카메라 복원', error=repr(e)))
        try:
            if world is not None and client is not None:
                result['cleanup'] = cleanup_owned(client, world, owned, original, out / 'cleanup-stages.json')
        except Exception as e:
            result['errors'].append(dict(stage='정리', error=repr(e)))
        try:
            if rows:
                with (out / 'vehicles.csv').open('w', newline='') as f:
                    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
            if 'M' in movers and A_route is not None:
                Mr = movers['M']
                s_jj = result.get('s_junction', 0.)
                planned = []
                for p, a in zip(Mr['route'], arc_of(Mr['route'])):
                    lat = lateral_random(params, a, s_jj); yw = math.radians(p['yaw'])
                    planned.append(dict(p, x=p['x'] + math.sin(yw) * lat, y=p['y'] - math.cos(yw) * lat))
                write_motorcycle_outputs(out, planned, dict(params, overtake_plan=result.get('overtake_plan'),
                                                            note='계획 경로는 차로 안 무작위 옆 위치만 반영. 추월(옆 차로) 움직임은 M-trajectory.csv'), rows)
                track = lambda n: [(r['x'], r['y']) for r in rows if r['vehicle'] == n and r['z'] > HIDE_Z / 2]
                layers = [dict(points=[(p['x'], p['y']) for p in A_route], color='#9aa4b5', dash='4 4', width=1.5, label='A 계획')]
                bg = sorted({r['vehicle'] for r in rows} - {'A', 'T', 'M'})
                for i, n in enumerate(bg):
                    layers.append(dict(points=track(n), color='#c9c7c1', width=2, label='다른 차' if i == 0 else ''))
                layers += [dict(points=track('A'), color='#2f6fd6', width=3, label='A 실제'),
                           dict(points=track('T'), color='#55606b', width=6, label='트럭'),
                           dict(points=track('M'), color='#c46a00', width=2.5, label='오토바이')]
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
                title = '%s · %s · 오토바이 %.0f km/h · 복귀 후 %.2f초 · LiDAR %.0f m' % (
                    result['status'], algorithm, params['moto_kmh'], result.get('overtake_plan', {}).get('lead_eff_s', 0.), lidar_range)
                write_paths_svg(out / 'paths.svg', [l for l in layers if len(l['points']) > 1], marks, title=title,
                                view=(-45., 15., result.get('junction_y', -10.6) - cfg.get('svg_north_m', 70.), A_route[0]['y'] + 12.))
            result['timings_ms'] = [round(1000 * t, 2) for t in timings[::10]]
        except Exception as e:
            result['errors'].append(dict(stage='기록', error=repr(e), trace=traceback.format_exc()))
        for n, d in source.items():
            (out / ('executed_' + n)).write_bytes(d)
        (out / 'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2, default=str))
        print(result['status'], out, flush=True)
    return 0 if result['status'] in ('통과', '충돌', '진입 안 함(시간 초과)') else 1


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--seed', type=int)
    ap.add_argument('--algorithm', choices=['current', 'occlusion', 'occlusion-strict'])
    ap.add_argument('--lidar-range', type=float)
    ap.add_argument('--assumed-kmh', type=float)
    a = ap.parse_args()
    raise SystemExit(run(a.output, a.config, a.seed, a.algorithm, a.lidar_range, a.assumed_kmh))
