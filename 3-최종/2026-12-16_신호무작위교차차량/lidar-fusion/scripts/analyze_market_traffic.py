"""마트 신호~주차 구간 반복 검증 결과 분석(주행이 끝난 뒤 정답과 비교, 판단 코드와 무관).

실행: .venv-carla/bin/python -B scripts/analyze_market_traffic.py ../검증
입력: 검증/batch.json, 검증/회차별/*/(summary.json, parking_summary.json, market_ticks.csv.gz, market_vehicles.csv.gz)
출력: 검증/분석/ (회차별_요약.csv, 교차차량_통과판정.csv, 분석결과.json, 요약.md)
"""
import csv
import gzip
import io
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path

EGO_LANE_Y = -1.65
ZONE = (-131.0, -121.5, EGO_LANE_Y-7., EGO_LANE_Y+7.)      # 우리 차 앞 교차 도로에서 직진선 ±7 m(교차 차량 보류 판단 범위와 같은 폭)
CORRIDOR = (-131.0, -121.5, EGO_LANE_Y-1.6, EGO_LANE_Y+1.6)  # 우리 차가 지나갈 띠(차폭 1.85 m + 여유)
SOON_S = 3.0          # 이 시간 안에 우리 띠에 들어올 차가 있으면 '출발하면 안 되는' 상황으로 본다
MOVING = 1.5
SENSOR_M = 40.        # 기본 LiDAR 거리 45 m에서 여유를 뺀 평가 거리


def read_csv(path):
    if path.with_suffix(path.suffix + '.gz').exists():
        path = path.with_suffix(path.suffix + '.gz')
    if path.suffix == '.gz':
        with gzip.open(path, 'rt', encoding='utf-8') as f:
            return list(csv.DictReader(f))
    with path.open(encoding='utf-8') as f:
        return list(csv.DictReader(f))


def num(v, default=None):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def corners(cx, cy, yaw_deg, hl, hw):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return [(cx + dx*c - dy*s, cy + dx*s + dy*c) for dx, dy in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]


def _seg_point(p, a, b):
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx-ax, by-ay
    t = 0. if dx == dy == 0 else max(0., min(1., ((px-ax)*dx+(py-ay)*dy)/(dx*dx+dy*dy)))
    return math.hypot(px-ax-t*dx, py-ay-t*dy)


def _overlap(p, q):
    for poly in (p, q):
        for i in range(4):
            a, b = poly[i], poly[(i+1) % 4]
            nx, ny = b[1]-a[1], a[0]-b[0]
            pp = [nx*x+ny*y for x, y in p]
            qq = [nx*x+ny*y for x, y in q]
            if max(pp) < min(qq) or max(qq) < min(pp):
                return False
    return True


def poly_gap(p, q):
    if _overlap(p, q):
        return 0.
    best = math.inf
    for a_poly, b_poly in ((p, q), (q, p)):
        for v in a_poly:
            for i in range(4):
                best = min(best, _seg_point(v, b_poly[i], b_poly[(i+1) % 4]))
    return best


def box_hits_rect(poly, rect):
    x0, x1, y0, y1 = rect
    r = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return _overlap(poly, r)


def analyze_run(folder, label):
    top = json.loads((folder/'summary.json').read_text())
    park = json.loads((folder/'parking_summary.json').read_text()) if (folder/'parking_summary.json').exists() \
        else json.loads((folder/'parking'/'auto'/'summary.json').read_text())
    base = folder if (folder/'market_ticks.csv.gz').exists() or (folder/'market_ticks.csv').exists() \
        else folder/'parking'/'auto'
    ms = park.get('market_signal', {})
    ev = ms.get('events', {})
    cycle = {e['stage']: e['sim_s'] for e in ms.get('cycle_for_evaluation', [])}
    t_green = cycle.get('EGO_GREEN')
    row = dict(label=label, outcome=top.get('outcome'), intersection=top.get('intersection_outcome'),
               collisions=len(top.get('collisions', [])), parking_verified=park.get('verified'),
               total_s=top.get('total_duration_s'),
               moto_min_gap_m=top.get('motorcycle_min_gap_after_enter_m'), ego_stop_s=top.get('yield_stop_s'),
               ego_resume_s=top.get('north_passage_recovery_s'))
    mt = park.get('market_traffic')
    row.update(seed=mt['seed'] if mt else None, runner_planned=mt['runner_planned'] if mt else None,
               cross_green_s=mt['cross_green_s'] if mt else None,
               cars=len([c for c in mt['cars'] if c['spawned_s'] is not None]) if mt else None)
    row.update(t_yellow=cycle.get('CROSS_YELLOW'), t_green=t_green, cam_red_s=ev.get('red'), stopped_s=ev.get('stopped'),
               stop_gap_m=ms.get('stop_gap_m'), cam_green_s=ev.get('green'), confirmed_s=ev.get('confirmed_green'),
               release_s=ev.get('release'), crossed_s=ev.get('crossed'), green_held_s=ev.get('green_held'),
               veto_frames=ms.get('veto_frames'), cross_observations=ms.get('cross_observations'),
               signal_verified=ms.get('verified'))
    if t_green is not None:
        for key in ('cam_green_s', 'confirmed_s', 'release_s', 'crossed_s'):
            if row[key] is not None:
                row[key.replace('_s', '') + '_after_green_s'] = round(row[key]-t_green, 3)
        if row['stopped_s'] is not None:
            row['red_wait_s'] = round(t_green-row['stopped_s'], 3)
    flow_eval = park.get('traffic_flow_evaluation') or {}
    row.update({f'flow_{k}': v for k, v in flow_eval.items()})

    ticks = read_csv(base/'market_ticks.csv') if mt else []
    vehicles = read_csv(base/'market_vehicles.csv') if mt else []
    by_time = defaultdict(list)
    for v in vehicles:
        by_time[v['time_s']].append(v)
    ego_box = (mt or {}).get('ego_box') or dict(half_len=2.39, half_wid=1.08, offset_x=0.)
    lead_box = (mt or {}).get('lead_box') or dict(half_len=2.1, half_wid=.95)
    truth_plate = (mt or {}).get('signal_backplate_truth')
    cars = {c['id']: c for c in (mt or {}).get('cars', [])}

    # 카메라 색 판독(정답: 우리 신호 91001 상태)
    cam = dict(correct=0, lag=0, wrong=0, false_green=0, unknown=0, unknown_after_panel=0, frames=0)
    panel_err, panel_seen, panel_frames, first_panel_gap, first_red_gap = [], 0, 0, None, None
    changes = []
    prev_light = None
    window = []
    for t in ticks:
        gap, passed = num(t['signal_gap_m']), t['passed'] == '1'
        if gap is None or gap > 30 or passed:
            continue
        window.append(t)
        now = num(t['time_s'])
        light = t['ego_light']
        if light != prev_light:
            changes.append(now)
            prev_light = light
        color = t['cam_color']
        cam['frames'] += 1
        panel_frames += 1
        phase = ('stopped' if num(t['ego_speed']) < .1 else 'after_release' if gap <= 7.6
                 else 'approach_near' if gap <= 15 else 'approach_far')
        cam[f'{phase}_frames'] = cam.get(f'{phase}_frames', 0) + 1
        if color in ('', 'unknown'):
            cam[f'{phase}_unknown'] = cam.get(f'{phase}_unknown', 0) + 1
        if int(t['panel_points'] or 0) > 0:
            panel_seen += 1
            if first_panel_gap is None:
                first_panel_gap = gap
            if truth_plate:
                panel_err.append(math.dist((num(t['panel_x']), num(t['panel_y']), num(t['panel_z'])),
                                           (truth_plate['x'], truth_plate['y'], truth_plate['z'])))
        if color in ('', 'unknown'):
            cam['unknown'] += 1
            if first_panel_gap is not None:
                cam['unknown_after_panel'] = cam.get('unknown_after_panel', 0) + 1
            continue
        if color == 'red' and first_red_gap is None:
            first_red_gap = gap
        truth = 'green' if light == 'green' else 'red'
        if color == truth:
            cam['correct'] += 1
        elif any(0 <= now-c <= .35 for c in changes):
            cam['lag'] += 1          # 신호가 바뀐 직후 0.35초 안의 이전 색(영상 지연)
        else:
            cam['wrong'] += 1
            if color == 'green':
                cam['false_green'] += 1
    row.update({f'cam_{k}': v for k, v in cam.items()})
    row.update(panel_frames=panel_frames, panel_seen=panel_seen, first_panel_gap_m=first_panel_gap,
               first_red_gap_m=first_red_gap,
               panel_err_median_m=round(statistics.median(panel_err), 3) if panel_err else None,
               panel_err_max_m=round(max(panel_err), 3) if panel_err else None)

    # 출발 허용 뒤 다시 멈춘 횟수와 이유
    restops, reasons, prev = 0, [], None
    for t in window:
        p = t['permitted'] == '1'
        if prev and not p:
            restops += 1
            reasons.append('교차 차량 보류' if t['cross_hold'] == '1' else '카메라 판독 끊김' if t['cam_color'] != 'green'
                           else '녹색 재확인')
        prev = p
    row.update(restops_after_release=restops, restop_reasons='; '.join(reasons))

    # 교차 차량: 정답 구간, LiDAR 보류, 출발 허용 시 안전
    passages = {}
    frame_stats = dict(tp=0, fn=0, fp=0, tn=0)
    unsafe_ticks, unsafe_cases = 0, []
    min_ego_gap, min_lead_gap = math.inf, math.inf
    green_lidar_first = None
    lidar_green_before = 0
    for t in ticks:
        now = num(t['time_s'])
        cars_now = by_time.get(t['time_s'], [])
        ego_poly = corners(num(t['ego_x']) + ego_box.get('offset_x', 0.)*math.cos(math.radians(num(t['ego_yaw']))),
                           num(t['ego_y']) + ego_box.get('offset_x', 0.)*math.sin(math.radians(num(t['ego_yaw']))),
                           num(t['ego_yaw']), ego_box['half_len'], ego_box['half_wid'])
        lead_poly = None
        if t.get('lead_x') not in (None, '') and t.get('lead_yaw') not in (None, ''):
            lead_poly = corners(num(t['lead_x']), num(t['lead_y']), num(t['lead_yaw']), lead_box['half_len'],
                                lead_box['half_wid'])
        in_zone, soon, approaching = [], [], []
        for v in cars_now:
            poly = corners(num(v['x']), num(v['y']), num(v['yaw_deg']), num(v['half_len']), num(v['half_wid']))
            min_ego_gap = min(min_ego_gap, poly_gap(ego_poly, poly))
            if lead_poly is not None:
                min_lead_gap = min(min_lead_gap, poly_gap(lead_poly, poly))
            speed = num(v['speed_m_s'])
            if speed > MOVING and box_hits_rect(poly, ZONE):
                in_zone.append(v)
                dist = math.hypot(num(v['x'])-num(t['ego_x']), num(v['y'])-num(t['ego_y']))
                p = passages.setdefault(v['id'], dict(id=v['id'], move=v['move'], runner=v['runner'] == '1',
                                                      first_in_zone_s=now, detected_s=None, lead_s=None))
                if p.get('first_in_zone_s') is None:     # 구역에 들어오기 전에 먼저 감지된 차
                    p['first_in_zone_s'] = now
                p['min_dist_m'] = min(p.get('min_dist_m', math.inf), dist)
                p['last_in_zone_s'] = now
                p['max_concurrent'] = max(p.get('max_concurrent', 1), 0)
                car = cars.get(v['id'])
                line = mt['moves'][car.get('final_move', v['move'])]['ego_line_s'] if car is not None else None
                if line is not None and num(v['s']) - num(v['half_len']) < line + 1.6:
                    approaching.append(v)      # 감시 구역 안에서 아직 우리 경로를 다 지나지 않은 교차 차량
            # 우리 띠에 지금 있거나 SOON_S 안에 들어올 차(움직이는 차만)
            if speed > MOVING:
                if box_hits_rect(poly, CORRIDOR):
                    soon.append((v['id'], 0.))
                else:
                    car = cars.get(v['id'])
                    ego_line_s = None
                    if car is not None:
                        move = car.get('final_move', v['move'])
                        ego_line_s = mt['moves'][move]['ego_line_s']
                    s = num(v['s'])
                    if ego_line_s is not None and s < ego_line_s:
                        tta = (ego_line_s - s - num(v['half_len']) - 1.6)/speed
                        if tta < SOON_S:
                            soon.append((v['id'], round(max(0., tta), 2)))
        for v in in_zone:
            passages[v['id']]['max_concurrent'] = max(passages[v['id']].get('max_concurrent', 0), len(in_zone))
        decision = num(t['signal_gap_m'], 99) <= 30 and t['passed'] != '1'
        hold = t['cross_hold'] == '1'
        if decision:
            # 정답 '보류해야 함' = 감시 구역(직진선 ±7 m) 안에서 아직 우리 경로를 다 지나지 않은 교차 차량이 있음
            # '불필요한 보류' = 감시 구역 안에 움직이는 차가 하나도 없는데 보류
            if approaching:
                key = 'tp' if hold else 'fn'
            elif in_zone:
                key = 'hold_after_pass' if hold else 'tn'
            else:
                key = 'fp' if hold else 'tn'
            frame_stats[key] = frame_stats.get(key, 0) + 1
            if t['permitted'] == '1' and soon:
                unsafe_ticks += 1
                unsafe_cases.append(dict(time_s=now, cars=soon, ego_gap_to_stop_line_m=num(t['signal_gap_m'])))
        if t['flow_estimate'] == 'red' and t['flow_y'] not in ('', None):
            fx, fy = num(t['flow_x']), num(t['flow_y'])
            best = None
            for v in cars_now:
                d = abs(num(v['y'])-fy) + .5*abs(num(v['x'])-fx)
                if best is None or d < best[0]:
                    best = (d, v)
            if best is not None and best[0] < 4.5:
                p = passages.setdefault(best[1]['id'], dict(id=best[1]['id'], move=best[1]['move'],
                                                            runner=best[1]['runner'] == '1', first_in_zone_s=None,
                                                            detected_s=None, lead_s=None))
                if p['detected_s'] is None:
                    p['detected_s'] = now
        if t['flow_estimate'] == 'green' and decision:
            if t_green is not None and now < t_green:
                lidar_green_before += 1
            elif green_lidar_first is None:
                green_lidar_first = now
    row.update(frames_tp=frame_stats['tp'], frames_fn=frame_stats['fn'], frames_fp=frame_stats['fp'],
               frames_tn=frame_stats['tn'], frames_hold_after_pass=frame_stats.get('hold_after_pass', 0),
               unsafe_permit_ticks=unsafe_ticks,
               unsafe_permit_first=unsafe_cases[0] if unsafe_cases else None,
               min_ego_gap_m=None if min_ego_gap == math.inf else round(min_ego_gap, 3),
               min_lead_gap_m=None if min_lead_gap == math.inf else round(min_lead_gap, 3),
               lidar_green_after_green_s=round(green_lidar_first-t_green, 3) if green_lidar_first and t_green else None,
               lidar_green_before_green_frames=lidar_green_before)

    # 통과 차량별 판정(우리 차가 신호 판단 중일 때 구역을 지난 차만)
    decision_times = [num(t['time_s']) for t in ticks if num(t['signal_gap_m'], 99) <= 30 and t['passed'] != '1']
    d0, d1 = (min(decision_times), max(decision_times)) if decision_times else (None, None)
    rows = []
    for p in passages.values():
        if p.get('first_in_zone_s') is None:
            continue
        car = cars.get(p['id'], {})
        # 우리 차가 신호 판단 중이고(정지선 30 m 안) 그 차가 LiDAR 거리(40 m) 안에서 감시 구역을 지난 경우만 평가
        in_window = (d0 is not None and p['first_in_zone_s'] <= d1 and p['last_in_zone_s'] >= d0
                     and p.get('min_dist_m', math.inf) <= SENSOR_M)
        line_s = car.get('events', {}).get('ego_line_s')
        detected = p['detected_s'] is not None and p['detected_s'] <= p['last_in_zone_s'] + .6
        # 그 차가 우리 경로(직진선)를 지나는 순간 우리 차 앞범퍼에서 그 차까지의 거리(x 방향)와 출발 허용 여부
        ego_front_gap = permitted_then = None
        if line_s is not None:
            near = min(ticks, key=lambda t: abs(num(t['time_s'])-line_s)) if ticks else None
            lane_x = -128.25 if car.get('final_move', p['move']).startswith('SB') else -124.95
            if near is not None:
                ego_front_gap = round(num(near['ego_x']) - ego_box['half_len'] - (lane_x + car.get('half_wid', 1.)), 2)
                permitted_then = any(t['permitted'] == '1' for t in ticks if num(t['time_s']) <= line_s and
                                     t_green is not None and num(t['time_s']) >= t_green)
        length = round(2*car.get('half_len', 0.), 2)
        move = car.get('final_move', p['move'])
        crosses = (mt['moves'][move]['ego_line_s'] is not None) if mt else None
        timely = bool(detected and (line_s is None or p['detected_s'] <= line_s))
        rows.append(dict(label=label, id=p['id'], move=move, group=car.get('group'),
                         model=car.get('model_used'), length_m=length, speed_m_s=car.get('v_des'),
                         runner=p['runner'], crosses_ego_path=crosses, in_decision_window=in_window,
                         timely=timely,
                         stage_at_entry=_stage_at(cycle, p['first_in_zone_s']),
                         zone_in_s=p['first_in_zone_s'], zone_out_s=p['last_in_zone_s'], ego_line_s=line_s,
                         max_concurrent=p.get('max_concurrent', 1), detected=detected,
                         after_green=(line_s is not None and t_green is not None and line_s >= t_green),
                         line_after_green_s=round(line_s-t_green, 3) if line_s is not None and t_green is not None else None,
                         ego_front_gap_at_line_m=ego_front_gap, permitted_before_pass=permitted_then,
                         detected_s=p['detected_s'],
                         detect_after_zone_in_s=round(p['detected_s']-p['first_in_zone_s'], 3) if detected else None,
                         detect_before_ego_line_s=round(line_s-p['detected_s'], 3) if detected and line_s else None))
    if mt and mt.get('runner'):
        r = mt['runner']
        row.update(runner_placed=r.get('placed'), runner_move=r.get('move'))
        rc = next((c for c in mt['cars'] if c.get('runner')), None)
        if rc and r.get('placed'):
            line = rc['events'].get('ego_line_s')
            row.update(runner_group=rc['group'], runner_length_m=round(2*rc['half_len'], 2),
                       runner_line_after_green_s=round(line-t_green, 3) if line and t_green else None,
                       runner_detected=any(x['detected'] for x in rows if x['id'] == rc['id']),
                       runner_timely=any(x['timely'] for x in rows if x['id'] == rc['id']),
                       release_before_runner_line=(row['release_s'] is not None and line is not None
                                                   and row['release_s'] < line))
    # 앞차(배경, 우리 앞 좌회전 차)가 교차 차량 사이로 위험하게 좌회전했는지: 출발 순간 교차로 안 움직이는 차,
    # 회전 중 움직이는 교차 차량과의 최소 차체 간격(교차 방향 / 옆 차로·같은 방향 구분)
    lead_dep = None
    if ticks and ticks[0].get('lead_x'):
        x0 = num(ticks[0]['lead_x'])
        lead_dep = next((num(t['time_s']) for t in ticks if t.get('lead_x') and abs(num(t['lead_x'])-x0) > .02), None)
    at_dep, gap_cross, gap_any = [], math.inf, math.inf
    if lead_dep is not None:
        dep_key = min(by_time, key=lambda k: abs(num(k)-lead_dep)) if by_time else None
        for v in by_time.get(dep_key, []):
            if num(v['speed_m_s']) > 1 and -131 < num(v['x']) < -114 and -16 < num(v['y']) < 8:
                at_dep.append(v['id'])
        for t in ticks:
            if num(t['time_s']) < lead_dep or t.get('lead_yaw') in (None, '') or not (num(t['lead_x']) < -110 and num(t['lead_y']) < 16):
                continue
            lp = corners(num(t['lead_x']), num(t['lead_y']), num(t['lead_yaw']), lead_box['half_len'], lead_box['half_wid'])
            for v in by_time.get(t['time_s'], []):
                if num(v['speed_m_s']) < 1:
                    continue
                g = poly_gap(lp, corners(num(v['x']), num(v['y']), num(v['yaw_deg']), num(v['half_len']), num(v['half_wid'])))
                rel = abs((num(v['yaw_deg'])-num(t['lead_yaw'])+180) % 360-180)
                gap_any = min(gap_any, g)
                if 30 < rel < 150:
                    gap_cross = min(gap_cross, g)
    row.update(lead_departure_after_green_s=round(lead_dep-t_green, 3) if lead_dep is not None and t_green else None,
               lead_wait_s=(mt or {}).get('events', {}).get('lead_wait_s'),
               lead_moving_cross_cars_at_departure=len(at_dep),
               lead_min_gap_moving_m=None if gap_any == math.inf else round(gap_any, 2),
               lead_min_gap_crossing_m=None if gap_cross == math.inf else round(gap_cross, 2))
    row['tick_median_ms'] = (park.get('tick_spacing') or {}).get('median_ms')
    row['tick_over75'] = (park.get('tick_spacing') or {}).get('over_75_ms')

    # 차단봉·주차
    g = park.get('gate_events', {})
    row.update(gate_closed_seen_s=g.get('closed_observed_s'), gate_stop_s=g.get('vehicle_stopped_s'),
               gate_lift_s=g.get('lift_s'), gate_raised_s=g.get('fully_raised_s'), gate_clear_s=g.get('lidar_clear_s'),
               gate_crossed_s=g.get('crossed_s'))
    if g.get('lidar_clear_s') and g.get('fully_raised_s'):
        row['gate_confirm_after_raised_s'] = round(g['lidar_clear_s']-g['fully_raised_s'], 3)
    if g.get('lidar_clear_s') and g.get('vehicle_stopped_s'):
        row['gate_wait_s'] = round(g['lidar_clear_s']-g['vehicle_stopped_s'], 3)
    pk = (park.get('parking') or {})
    err = pk.get('error') or {}
    edge = err.get('edge_m') or {}
    row.update(park_phase=pk.get('phase'), park_slot=err.get('slot'), park_center_cm=_cm(err.get('center_m')),
               park_depth_cm=_cm(err.get('depth_m')), park_yaw_deg=_r(err.get('yaw_deg'), 2),
               park_aisle_cm=_cm(edge.get('aisle')), park_back_cm=_cm(edge.get('back')),
               park_near_side_cm=_cm(edge.get('low_s')), park_far_side_cm=_cm(edge.get('high_s')),
               park_pillars=pk.get('observed_pillars'), park_gap_m=_r(pk.get('gap_m'), 3),
               park_radius_m=pk.get('radius_m'), park_selected_s=(pk.get('events') or {}).get('selected_s'),
               park_reverse_s=(pk.get('events') or {}).get('reverse_s'),
               park_parked_s=(pk.get('events') or {}).get('parked_s'), park_verified=pk.get('verified'))
    return row, rows


def _stage_at(cycle, t):
    stage = 'CROSS_GREEN'
    for name in ('CROSS_YELLOW', 'ALL_RED', 'EGO_GREEN'):
        if cycle.get(name) is not None and t >= cycle[name]:
            stage = name
    return stage


def _cm(v):
    return None if v is None else round(100*v, 2)


def _r(v, n):
    return None if v is None else round(v, n)


def describe(values):
    values = [v for v in values if v is not None]
    if not values:
        return None
    return dict(n=len(values), min=round(min(values), 3), median=round(statistics.median(values), 3),
                mean=round(statistics.fmean(values), 3), max=round(max(values), 3))


def main():
    root = Path(sys.argv[1]).resolve()
    out = root/'분석'
    out.mkdir(exist_ok=True)
    folders = []
    if (root/'batch.json').exists():
        batch = json.loads((root/'batch.json').read_text())
        seen = {}
        for trial in batch['trials']:
            if trial.get('outcome') is not None:
                seen[str(trial['label'])] = trial
        for label, trial in seen.items():
            name = (f"{int(label):02d}_시드{trial['seed']}" if label.isdigit() else label)
            folders.append((label, root/'회차별'/name, trial))
    else:   # 개발용: 결과 폴더 하나
        folders.append(('dev', root, {}))
    runs, passages = [], []
    for label, folder, trial in folders:
        if not folder.exists():
            continue
        row, rows = analyze_run(folder, label)
        row['wall_s'] = trial.get('wall_s')
        runs.append(row)
        passages.extend(rows)
    excluded = json.loads((root/'제외.json').read_text()) if (root/'제외.json').exists() else {}
    for r in runs:
        r['excluded'] = excluded.get(str(r['label']))
    passages = [p for p in passages if str(p['label']) not in excluded]
    random_runs = [r for r in runs if r['seed'] is not None and not r['excluded']]
    agg = dict(runs=len(runs), random_runs=len(random_runs), excluded=excluded)
    agg['completed'] = sum(r['outcome'] == 'completed' for r in random_runs)
    agg['collisions'] = sum(r['collisions'] for r in random_runs)
    agg['parking_verified'] = sum(bool(r['park_verified']) for r in random_runs)
    for key in ('cars', 'red_wait_s', 'cam_green_after_green_s', 'confirmed_after_green_s', 'release_after_green_s',
                'crossed_after_green_s', 'first_red_gap_m', 'first_panel_gap_m', 'panel_err_median_m',
                'panel_err_max_m', 'min_ego_gap_m', 'min_lead_gap_m', 'lidar_green_after_green_s', 'stop_gap_m',
                'gate_confirm_after_raised_s', 'gate_wait_s', 'park_center_cm', 'park_depth_cm', 'park_yaw_deg',
                'park_aisle_cm', 'park_back_cm', 'park_near_side_cm', 'park_far_side_cm', 'park_pillars',
                'park_gap_m', 'park_radius_m', 'total_s', 'moto_min_gap_m', 'tick_median_ms', 'cross_green_s',
                'lead_departure_after_green_s', 'lead_min_gap_moving_m', 'lead_min_gap_crossing_m'):
        agg[key] = describe([r.get(key) for r in random_runs])
    for key in ('cam_correct', 'cam_lag', 'cam_wrong', 'cam_false_green', 'cam_unknown', 'cam_unknown_after_panel',
                'cam_frames', 'cam_stopped_frames', 'cam_stopped_unknown', 'cam_after_release_frames',
                'cam_after_release_unknown', 'cam_approach_near_frames', 'cam_approach_near_unknown',
                'cam_approach_far_frames', 'cam_approach_far_unknown',
                'panel_frames', 'panel_seen', 'frames_tp', 'frames_fn', 'frames_fp', 'frames_tn', 'frames_hold_after_pass',
                'unsafe_permit_ticks', 'restops_after_release', 'flow_samples', 'flow_unknown', 'flow_correct',
                'flow_false_green', 'lidar_green_before_green_frames'):
        agg[key + '_total'] = sum((r.get(key) or 0) for r in random_runs)
    agg['runs_with_unsafe_permit'] = sum(1 for r in random_runs if r.get('unsafe_permit_ticks'))
    agg['runs_with_restop'] = sum(1 for r in random_runs if r.get('restops_after_release'))
    allwin = [p for p in passages if p['in_decision_window']]
    agg['passages_non_crossing'] = dict(n=sum(not p['crosses_ego_path'] for p in allwin),
                                        detected=sum(p['detected'] for p in allwin if not p['crosses_ego_path']))
    win = [p for p in allwin if p['crosses_ego_path']]     # 우리 경로를 가로지르는 차만
    agg['passages_decision_window'] = len(win)
    agg['passages_detected'] = sum(p['detected'] for p in win)
    agg['passages_timely'] = sum(p['timely'] for p in win)

    def rate(group):
        return dict(n=len(group), detected=sum(p['detected'] for p in group), timely=sum(p['timely'] for p in group))
    agg['detect_by_group'] = {g: rate([p for p in win if p['group'] == g]) for g in sorted({p['group'] for p in win})}
    agg['detect_by_move'] = {g: rate([p for p in win if p['move'] == g]) for g in sorted({p['move'] for p in win})}
    agg['detect_by_length'] = dict(under_6_2m=rate([p for p in win if p['length_m'] < 6.2]),
                                   over_6_2m=rate([p for p in win if p['length_m'] >= 6.2]))
    agg['detect_by_concurrency'] = dict(alone=rate([p for p in win if p['max_concurrent'] <= 1]),
                                        with_other=rate([p for p in win if p['max_concurrent'] > 1]))
    agg['detect_before_ego_line_s'] = describe([p['detect_before_ego_line_s'] for p in win])
    agg['detect_after_zone_in_s'] = describe([p['detect_after_zone_in_s'] for p in win])
    runner_runs = [r for r in random_runs if r.get('runner_planned')]
    agg['detect_by_stage'] = {g: rate([p for p in win if p['stage_at_entry'] == g])
                              for g in ('CROSS_GREEN', 'CROSS_YELLOW', 'ALL_RED', 'EGO_GREEN')}
    after = [p for p in win if p.get('after_green')]
    agg['after_green'] = dict(rate(after), alone=rate([p for p in after if p['max_concurrent'] <= 1]),
                              permitted_before_pass=sum(bool(p.get('permitted_before_pass')) for p in after),
                              line_after_green_s=describe([p['line_after_green_s'] for p in after]),
                              ego_front_gap_at_line_m=describe([p['ego_front_gap_at_line_m'] for p in after]))
    agg['runner'] = dict(planned=len(runner_runs), placed=sum(bool(r.get('runner_placed')) for r in runner_runs),
                         detected=sum(bool(r.get('runner_detected')) for r in runner_runs),
                         timely=sum(bool(r.get('runner_timely')) for r in runner_runs),
                         released_before_runner_passed=sum(bool(r.get('release_before_runner_line')) for r in runner_runs),
                         line_after_green_s=describe([r.get('runner_line_after_green_s') for r in runner_runs]))
    baseline = [r for r in runs if r['seed'] is None]
    agg['baseline'] = baseline[0] if baseline else None
    (out/'분석결과.json').write_text(json.dumps(dict(aggregate=agg, runs=runs), ensure_ascii=False, indent=2))
    for name, data in (('회차별_요약.csv', runs), ('교차차량_통과판정.csv', passages)):
        if data:
            keys = []
            for d in data:
                keys.extend(k for k in d if k not in keys)
            with (out/name).open('w', encoding='utf-8-sig', newline='') as f:
                w = csv.DictWriter(f, fieldnames=keys)
                w.writeheader()
                for d in data:
                    w.writerow({k: (json.dumps(v, ensure_ascii=False) if isinstance(v, (dict, list)) else v)
                                for k, v in d.items()})
    (out/'요약.md').write_text(markdown(runs, passages, agg), encoding='utf-8')
    print(json.dumps(agg, ensure_ascii=False, indent=1))


def _f(v, digits=2, unit=''):
    return '-' if v is None else f'{v:.{digits}f}{unit}'


def markdown(runs, passages, agg):
    lines = ['| 회차 | 결과 | 교차 차량 | 적색 대기(초) | 녹색 판독 / 3회 확인 / 출발 허용(초) | 허용 뒤 재정지 | '
             '우리 경로 지난 차 제때 감지 | 신호 위반 차량 | 교차 차량과 최소 간격(m) | 차단봉 확인(초) | 주차 좌우 / 각도 / 통로 여유 |',
             '|---|---|---|---|---|---|---|---|---|---|---|']
    for r in runs:
        label = r['label']
        win = [p for p in passages if str(p['label']) == str(label) and p['in_decision_window'] and p['crosses_ego_path']]
        runner = '-'
        if r.get('runner_planned'):
            if not r.get('runner_placed'):
                runner = '차로 막혀 안 나옴'
            else:
                runner = (f"녹색 {r['runner_line_after_green_s']:+.2f}초에 통과, "
                          + ('제때 감지' if r.get('runner_timely') else '늦게 감지' if r.get('runner_detected') else '감지 못함'))
        lines.append(
            f"| {label}{' (제외)' if r.get('excluded') else ''} | {r['outcome']} |{r.get('cars') if r.get('cars') is not None else '고정 1대'} | {_f(r.get('red_wait_s'))} | "
            f"{_f(r.get('cam_green_after_green_s'))} / {_f(r.get('confirmed_after_green_s'))} / {_f(r.get('release_after_green_s'))} | "
            f"{r.get('restops_after_release', 0)}{(' (' + r['restop_reasons'] + ')') if r.get('restop_reasons') else ''} | "
            f"{sum(p['timely'] for p in win)} / {len(win)} | {runner} | {_f(r.get('min_ego_gap_m'))} | "
            f"{_f(r.get('gate_confirm_after_raised_s'))} | {_f(r.get('park_center_cm'), 1, ' cm')} / {_f(r.get('park_yaw_deg'), 2, '°')} / "
            f"{_f(r.get('park_aisle_cm'), 2, ' cm')} |")
    a = agg
    lines += [''] + [f"- {k}회차 제외: {v}" for k, v in a.get('excluded', {}).items()]
    lines += ['', f"- 무작위 {a['random_runs']}회(제외 뒤) 중 완료 {a['completed']}회, 충돌 {a['collisions']}건, 주차 채점 통과 {a['parking_verified']}회",
              f"- 카메라: 판독 {a['cam_frames_total']}틱 중 정답 {a['cam_correct_total']}, 신호 바뀐 직후 이전 색 {a['cam_lag_total']}, "
              f"틀림 {a['cam_wrong_total']}(적색을 녹색으로 {a['cam_false_green_total']}), 판독 없음 {a['cam_unknown_total']}",
              f"- 교차 차량 감지(우리 경로를 지난 차, 판단 중·40 m 안): {a['passages_timely']} / {a['passages_decision_window']} 제때, "
              f"혼자 지날 때 {a['detect_by_concurrency']['alone']}, 다른 차와 함께 {a['detect_by_concurrency']['with_other']}",
              f"- 우리 녹색 뒤에 우리 경로를 지난 교차 차량: {a['after_green']['n']}대, 제때 감지 {a['after_green']['timely']}대"
              f"(혼자 {a['after_green']['alone']}), 그 차가 지나기 전에 출발 허용 {a['after_green']['permitted_before_pass']}대, "
              f"그 순간 우리 앞범퍼~그 차 거리 {a['after_green']['ego_front_gap_at_line_m']}",
              f"- 앞차(좌회전 배경 차량): 녹색 뒤 출발 {a['lead_departure_after_green_s']}초, 회전 중 움직이는 교차 차량과 최소 간격 "
              f"{a['lead_min_gap_moving_m']} m, 그중 교차 방향 차와 {a['lead_min_gap_crossing_m']} m, 출발 순간 교차로 안에 움직이는 교차 차량이 "
              f"있었던 회차 {sum(1 for r in runs if r.get('seed') is not None and r.get('lead_moving_cross_cars_at_departure'))}회",
              f"- 출발 허용 순간 3초 안에 우리 경로를 지날 교차 차량이 있었던 회차: {a['runs_with_unsafe_permit']}회, "
              f"허용 뒤 다시 선 회차: {a['runs_with_restop']}회"]
    return '\n'.join(lines) + '\n'


if __name__ == '__main__':
    main()
