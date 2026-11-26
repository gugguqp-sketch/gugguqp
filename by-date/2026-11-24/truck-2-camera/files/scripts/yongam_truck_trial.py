"""맞은편 트럭 뒤에서 드러나는 오토바이: 교차로 좌회전 한 번만 도는 가벼운 시험(자동 반복용).

- 자율차 A: 물리 주행. 판단 입력은 자기 LiDAR(반사점), 자기 상태, 지도 경로뿐.
    algorithm=current   : 지금 진입 판단(FlowEntryGuard) + 회전 중 판단(FlowTurnGuard)
    algorithm=occlusion : 위 진입 판단을 가림 확인(OcclusionEntryGate)으로 감쌈
- 트럭·오토바이: 시험 관리용 상대. 정한 경로와 속도로 정확히 움직인다(위치 지정, 시드 고정 → 재현 가능).
  오토바이는 트럭 뒤끝이 교차 구간에 닿은 뒤 headway_s 초에 오토바이 앞이 닿도록 맞은편 도로 북쪽 끝에서 등장.
- 채점(판단에는 안 씀): 차체 상자 겹침 = 충돌, A–오토바이 최소 간격, 오토바이를 처음 LiDAR로 잡은 시각·거리.
- 신호등은 이 시험에서 쓰지 않는다(비보호 좌회전 상황으로 본다).

준비: CARLA 서버 + bash run_demo.sh prepare-signal (지도·배경 불러오기)
실행: .venv-carla/bin/python -B scripts/yongam_truck_trial.py --config configs/yongam/truck-occlusion-v1.json --output results/truck-한번 --seed 3
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import queue
import time
import traceback

import carla
from minimal_drive_stop import pose
from turn_route_follower import RouteFollower
from t_junction_passage_test import steering_geometry
from t_junction_fixture import polygon_distance
from yongam_routes import build_route, rectangle
from yongam_flow_guard import FlowEntryGuard, FlowTurnGuard, conflict_window
from yongam_lidar_follow import WestLidar, world_points
from yongam_occlusion import OcclusionEntryGate
from yongam_truck_moto import (sample_params, offset_route, lane_shift_ok, PathMover, moto_spawn_due,
                               write_motorcycle_outputs, write_paths_svg)
from carla_trial_cleanup import cleanup_owned

ROOT = Path(__file__).resolve().parents[1]
TRUCKS = ['vehicle.carlamotors.european_hgv', 'vehicle.carlamotors.carlacola', 'vehicle.mitsubishi.fusorosa',
          'vehicle.tesla.cybertruck']
MOTOS = ['vehicle.kawasaki.ninja', 'vehicle.yamaha.yzf']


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


def run(out, config_path, seed=None, algorithm=None, lidar_range=None, assumed_kmh=None):
    out.mkdir(parents=True, exist_ok=False)
    cfg = json.loads(config_path.read_text())
    seed = cfg.get('seed', 0) if seed is None else seed
    algorithm = algorithm or cfg.get('algorithm', 'current')
    lidar_range = float(lidar_range or cfg.get('lidar_range_m', 45.))
    assumed_kmh = float(assumed_kmh or cfg.get('occlusion', {}).get('assumed_kmh', 60.))
    params = sample_params(seed, cfg.get('random'))
    dt = cfg.get('fixed_delta_s', 1 / 30)
    north_y = -(lidar_range + 10.)
    result = dict(status='실패', algorithm=algorithm, seed=seed, params=params, lidar_range_m=lidar_range,
                  assumed_kmh=assumed_kmh, errors=[], events=[], config=cfg,
                  scope='맞은편 트럭 뒤 오토바이 + A 비보호 좌회전. 신호·보행자·주차 없음',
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

        # 경로: A 좌회전, 트럭 직진, 오토바이 직진(또는 우회전). 모두 지도 차로를 따름.
        A_route = build_route(m, 'A', cfg['A']['start_s'], end_s_override=cfg['A'].get('end_s', 30.))
        T_route = build_route(m, 'C', cfg['truck']['start_s'], end_s_override=cfg['truck'].get('end_s', 45.))
        M_base = build_route(m, 'B' if params['right_turn'] else 'C', cfg['moto']['start_s'],
                             end_s_override=cfg['moto'].get('end_s_right' if params['right_turn'] else 'end_s', 45.))
        junction_y = m.get_waypoint_xodr(3, 1, 0.).transform.location.y
        M_route = offset_route(M_base, params, junction_y)
        lane_x = M_base[0]['x']
        if not lane_shift_ok(M_route, lane_x):
            raise RuntimeError('오토바이 경로가 차로를 벗어남(무작위 범위 확인)')
        stop_line_y = m.get_waypoint_xodr(1, 1, cfg.get('entry_stop_line_s', 6.45)).transform.location.y
        entry_inner.stop_front_y = stop_line_y + cfg.get('entry_stop_margin_m', .25)
        p0 = A_route[0]
        win0 = conflict_window(A_route, 0, dict(x=p0['x'], y=p0['y'], speed=0.), 3.)
        if win0 is None:
            raise RuntimeError('A 경로가 맞은편 차로를 지나지 않음(A start_s 확인)')
        conflict_y = win0['y_min']
        result.update(conflict_window=win0, stop_line_y=stop_line_y, junction_y=junction_y,
                      routes=dict(A=A_route, truck=T_route, M=M_route))

        # A 생성(물리) + LiDAR + 충돌 센서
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

        # 트럭: 위치 지정으로 움직임
        tbp = first_blueprint(world, TRUCKS)
        if tbp.has_attribute('role_name'):
            tbp.set_attribute('role_name', 'truck_trial_T')
        T_mover = PathMover(T_route)
        tp = T_mover.pose()
        T = world.try_spawn_actor(tbp, carla.Transform(carla.Location(x=tp['x'], y=tp['y'], z=tp['z'] + .5), carla.Rotation(yaw=tp['yaw'])))
        if T is None:
            raise RuntimeError('트럭 생성 실패')
        owned.append(('T', T)); T.set_simulate_physics(False)
        # 트럭 시작 위치: 앞끝이 교차 구간(conflict_y)에 truck_eta_s 초 뒤 닿도록(A가 양보해야 하는 상황을 만듦)
        T_half = T.bounding_box.extent.x
        k_conf = next(i for i, q in enumerate(T_route) if q['y'] >= conflict_y)
        T_mover.s = max(0., T_mover.arc[k_conf] - T_half - cfg['truck'].get('eta_s', 5.) * params['truck_m_s'])
        tp = T_mover.pose()
        T.set_transform(carla.Transform(carla.Location(x=tp['x'], y=tp['y'], z=tp['z'] + .02), carla.Rotation(yaw=tp['yaw'])))
        result['truck_model'] = T.type_id
        result['truck_length_m'] = 2 * T_half
        M = None; M_mover = PathMover(M_route); mbp = first_blueprint(world, MOTOS)

        geo = None; follower = None
        first = None; released = False; release_s = None; inner_allow_s = None; stop_s = None
        collide_s = None; min_gap_AM = 1e9; min_gap_AT = 1e9; min_gap_s = None
        first_detect = None; spawn_s = None; tail_pass_s = None; moto_reach_s = None
        A_state_at_moto_reach = None; last_flow = None; end_reason = None; truck_hit_s = None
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

            # 시험 관리: 트럭·오토바이 이동
            tp = T_mover.advance(params['truck_m_s'] * dt)
            T.set_transform(carla.Transform(carla.Location(x=tp['x'], y=tp['y'], z=tp['z'] + .02), carla.Rotation(yaw=tp['yaw'])))
            tail_y = tp['y'] - T.bounding_box.extent.x           # 남쪽(+y)으로 가므로 뒤끝은 북쪽
            if tail_pass_s is None and tail_y >= conflict_y:
                tail_pass_s = now
            if M is None:
                mp0 = M_mover.pose()
                if moto_spawn_due(now, tail_y, params['truck_m_s'], conflict_y, mp0['y'] + 1., params['moto_m_s'], params['headway_s']):
                    M = world.try_spawn_actor(mbp, carla.Transform(carla.Location(x=mp0['x'], y=mp0['y'], z=mp0['z'] + .3), carla.Rotation(yaw=mp0['yaw'])))
                    if M is not None:
                        owned.append(('M', M)); M.set_simulate_physics(False); spawn_s = now
                        result['events'].append(dict(event='오토바이 등장(시험 관리)', sim_s=now, y=mp0['y']))
            else:
                mp = M_mover.advance(params['moto_m_s'] * dt)
                M.set_transform(carla.Transform(carla.Location(x=mp['x'], y=mp['y'], z=mp['z'] + .02), carla.Rotation(yaw=mp['yaw'])))
                if moto_reach_s is None and mp['y'] + 1. >= conflict_y:
                    moto_reach_s = now

            # 자율차 A: 센서 판단 + 경로 추종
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
                mode = phase
                if mode != last_flow:
                    result['events'].append(dict(event=mode, sim_s=now, reason=g['reason'])); last_flow = mode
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

            # 채점(정답 좌표, 판단에는 안 씀)
            pa = body(A)
            gT = polygon_distance(pa, body(T)); min_gap_AT = min(min_gap_AT, gT)
            if truck_hit_s is None and gT <= 0.:
                truck_hit_s = now; result['events'].append(dict(event='트럭과 충돌(차체 겹침)', sim_s=now))
                if collide_s is None:
                    collide_s = now
            if M is not None:
                gM = polygon_distance(pa, body(M))
                if gM < min_gap_AM:
                    min_gap_AM, min_gap_s = gM, now
                if collide_s is None and gM <= 0.:
                    collide_s = now; result['events'].append(dict(event='충돌(차체 겹침)', sim_s=now))
                if first_detect is None:
                    mc = M.get_transform().location
                    for t in rear.tracks:
                        if not t['observed']:
                            continue
                        cx, cy = (t['lo'][0] + t['hi'][0]) / 2, (t['lo'][1] + t['hi'][1]) / 2
                        if math.hypot(cx - mc.x, cy - mc.y) < 2.5:
                            first_detect = dict(sim_s=now, track_id=t['id'], hits=t['hits'],
                                                distance_A_m=math.hypot(mc.x - atr.location.x, mc.y - atr.location.y),
                                                M_to_conflict_m=conflict_y - (mc.y + 1.), M_xy=[mc.x, mc.y])
                            break
                if moto_reach_s == now and A_state_at_moto_reach is None:
                    A_state_at_moto_reach = dict(released=released, A_xy=[atr.location.x, atr.location.y], A_speed_m_s=speed)
            for name, actor in (('A', A), ('T', T), ('M', M)):
                if actor is None:
                    continue
                trn = actor.get_transform()
                rows.append(dict(frame=snap.frame, sim_s=now, vehicle=name, **pose(trn),
                                 speed_m_s=actor.get_velocity().length() if name == 'A' else
                                 (params['truck_m_s'] if name == 'T' else params['moto_m_s']),
                                 throttle=u.throttle if name == 'A' else '', brake=u.brake if name == 'A' else '',
                                 steer=u.steer if name == 'A' else '', state=phase if name == 'A' else ''))

            if collide_s is not None and now - collide_s > 1.:
                end_reason = '충돌'; break
            A_done = released and (atr.location.x < -14. or info['remaining_m'] < 3.)
            M_done = M is not None and (M_mover.done or M.get_transform().location.y > atr.location.y + 15.)
            if A_done and (M_done or (M is None and now > 20.)):
                end_reason = '통과'; break
        else:
            end_reason = '진입 안 함(시간 초과)' if not released else '시간 초과'

        result['status'] = end_reason
        # 대기 시간: 정지선 앞에서 완전히 선 시각부터 출발까지(서지 않고 들어갔으면 0)
        wait_s = (release_s - stop_s) if (release_s is not None and stop_s is not None) else (0. if release_s is not None else None)
        result['sweep_row'] = dict(
            seed=seed, algorithm=algorithm, lidar_range_m=lidar_range, assumed_kmh=assumed_kmh,
            moto_kmh=round(params['moto_kmh'], 2), headway_s=round(params['headway_s'], 3),
            lateral_m=round(params['lateral_m'], 3), right_turn=params['right_turn'],
            truck_kmh=round(params['truck_kmh'], 2), status=end_reason, collision=collide_s is not None,
            collision_with=('트럭' if truck_hit_s is not None else '오토바이') if collide_s is not None else '',
            moto_actual_headway_s=round(moto_reach_s - tail_pass_s, 3) if (moto_reach_s is not None and tail_pass_s is not None) else '',
            min_gap_AM_m=round(min_gap_AM, 3) if min_gap_AM < 1e8 else '', min_gap_AT_m=round(min_gap_AT, 3),
            release_s=release_s, inner_allow_s=inner_allow_s, stop_s=stop_s, wait_s=wait_s,
            tail_pass_s=tail_pass_s, moto_spawn_s=spawn_s, moto_reach_s=moto_reach_s,
            released_before_moto=(release_s is not None and moto_reach_s is not None and release_s < moto_reach_s),
            first_detect_s=first_detect['sim_s'] if first_detect else '',
            first_detect_dist_m=round(first_detect['distance_A_m'], 2) if first_detect else '',
            first_detect_to_conflict_m=round(first_detect['M_to_conflict_m'], 2) if first_detect else '',
            decision_ms_mean=round(1000 * sum(timings) / max(1, len(timings)), 2),
            decision_ms_max=round(1000 * max(timings or [0.]), 2),
            occlusion_hidden_last_m=(entry.last or {}).get('hidden_m', '') if occl else '',
            occlusion_need_last_m=round((entry.last or {}).get('need_m', 0.), 1) if occl and entry.last else '',
            occlusion_unchecked_last_m=round((entry.last or {}).get('unchecked_beyond_m', 0.), 1) if occl and entry.last else '',
            wall_s=round(time.monotonic() - wall0, 1))
        result['first_detect'] = first_detect
        result['A_at_moto_reach'] = A_state_at_moto_reach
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
            import csv
            if rows:
                with (out / 'vehicles.csv').open('w', newline='') as f:
                    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
            if 'routes' in result:
                write_motorcycle_outputs(out, result['routes']['M'], params, rows)
                track = lambda n: [(r['x'], r['y']) for r in rows if r['vehicle'] == n]
                layers = [dict(points=[(p['x'], p['y']) for p in result['routes']['A']], color='#9aa4b5', dash='4 4', width=1.5, label='A 계획'),
                          dict(points=track('A'), color='#2f6fd6', width=3, label='A 실제'),
                          dict(points=track('T'), color='#55606b', width=6, label='트럭'),
                          dict(points=[(p['x'], p['y']) for p in result['routes']['M']], color='#e9a04a', dash='4 4', width=1.5, label='오토바이 계획'),
                          dict(points=track('M'), color='#c46a00', width=2.5, label='오토바이 실제')]
                marks = []
                if result.get('first_detect'):
                    fx, fy = result['first_detect']['M_xy']; marks.append(dict(x=fx, y=fy, color='#14955a', label='처음 감지'))
                row = result.get('sweep_row', {})
                if row.get('release_s') is not None:
                    ra = next((r for r in rows if r['vehicle'] == 'A' and r['sim_s'] >= row['release_s']), None)
                    if ra:
                        marks.append(dict(x=ra['x'], y=ra['y'], color='#2f6fd6', label='출발'))
                title = '%s · %s · 오토바이 %.0f km/h · 간격 %.2f초 · LiDAR %.0f m' % (
                    result['status'], algorithm, params['moto_kmh'], params['headway_s'], lidar_range)
                write_paths_svg(out / 'paths.svg', layers, marks, title=title,
                                view=(-45., 15., result['junction_y'] - cfg.get('svg_north_m', 60.), result['routes']['A'][0]['y'] + 6.))
            result['timings_ms'] = [round(1000 * t, 2) for t in timings[::10]]
        except Exception as e:
            result['errors'].append(dict(stage='기록', error=repr(e)))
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
