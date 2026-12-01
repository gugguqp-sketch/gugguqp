#!/usr/bin/env python3
"""Town01 단일 차량 경로 후보 생성·기하 검사. 차량 생성/주행 없음."""
import argparse
import json
import math
from pathlib import Path

import carla
from two_vehicle_sequential_test import connect, write_json_new
from minimal_drive_stop import pose, scalar_attributes

PROJECT = Path(__file__).resolve().parents[1]
VEHICLE_RECORD = PROJECT/'results/resume-20260927-HI8qtD/gear1-final-brake-check/trial-01/summary.json'


def shape(s):
    if s <= 25:
        return 2.0, 0.0, 0.0
    if s >= 75:
        return 2.0, 0.0, 0.0
    if 45 <= s <= 55:
        return -2.0, 0.0, 0.0
    t = (s-25)/20 if s < 45 else (s-55)/20
    sign, base = (-1, 2) if s < 45 else (1, -2)
    return (base+sign*4*(10*t**3-15*t**4+6*t**5),
            sign*4*(30*t*t-60*t**3+30*t**4)/20,
            sign*4*(60*t-180*t*t+120*t**3)/400)


def clip(poly, boundary, greater):
    result = []
    for a, b in zip(poly, poly[1:]+poly[:1]):
        inside_a = a[0] >= boundary if greater else a[0] <= boundary
        inside_b = b[0] >= boundary if greater else b[0] <= boundary
        if inside_a:
            result.append(a)
        if inside_a != inside_b:
            t = (boundary-a[0])/(b[0]-a[0])
            result.append((boundary, a[1]+t*(b[1]-a[1])))
    return result


def body_polygon(s, n, yaw, box):
    e, o = box['extent'], box['location']
    cs, sn = math.cos(yaw), math.sin(yaw)
    return [(s+(x+o['x'])*cs-(y+o['y'])*sn,
             n+(x+o['x'])*sn+(y+o['y'])*cs)
            for x, y in ((-e['x'], -e['y']), (e['x'], -e['y']),
                         (e['x'], e['y']), (-e['x'], e['y']))]


def geometry(box):
    road_clearance, core_clearance, max_curvature = math.inf, math.inf, 0.0
    for i in range(801):
        s = 10+i*0.1
        n, d, dd = shape(s)
        poly = body_polygon(s, n, math.atan(d), box)
        road_clearance = min(road_clearance, min(min(v[1]+4, 4-v[1]) for v in poly))
        intersected = clip(clip(poly, 45, True), 55, False)
        if intersected:
            core_clearance = min(core_clearance, min(min(v[1]+3.6, -0.4-v[1]) for v in intersected))
        max_curvature = max(max_curvature, abs(dd)/(1+d*d)**1.5)
    return dict(min_road_clearance_m=road_clearance, min_core_clearance_m=core_clearance,
                max_curvature_per_m=max_curvature, sampling_step_m=0.1,
                side_margin_target_m=0.3, passed=min(road_clearance, core_clearance) >= 0.3)


def self_check():
    for s, n in ((10, 2), (25, 2), (45, -2), (55, -2), (75, 2), (90, 2)):
        assert shape(s) == (n, 0, 0)
    # 꼭짓점이 구간 밖에 있어도 사각형의 교차 부분을 검사한다.
    poly = [(40, -4), (60, -4), (60, 0), (40, 0)]
    clipped = clip(clip(poly, 45, True), 55, False)
    assert len(clipped) == 4 and min(v[0] for v in clipped) == 45 and max(v[0] for v in clipped) == 55
    assert clip(poly, 70, True) == []
    box = json.loads(VEHICLE_RECORD.read_text())['bounding_box']
    assert geometry(box)['passed']
    oversized = dict(box, extent=dict(box['extent'], y=2.0))
    assert not geometry(oversized)['passed']
    print('서버 없는 경로 접속점·구간 교차·외곽 여유 검사 통과')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--self-check', action='store_true')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--preview', action='store_true')
    args = parser.parse_args()
    if args.self_check:
        self_check()
        return
    if args.output is None:
        parser.error('--output 필요')
    out = args.output
    out.mkdir(exist_ok=False)
    client, world, pid = connect()
    m = world.get_map()
    before_ids = sorted(a.id for a in world.get_actors())
    before_settings = scalar_attributes(world.get_settings())
    ref = m.get_waypoint_xodr(4, -1, 25).transform
    yaw = math.radians(ref.rotation.yaw)
    ux, uy = math.cos(yaw), math.sin(yaw)

    def location(s, n, z_offset=0.15):
        return carla.Location(x=ref.location.x+(s-25)*ux-(n-2)*uy,
                              y=ref.location.y+(s-25)*uy+(n-2)*ux,
                              z=ref.location.z+z_offset)

    points, max_error = [], 0.0
    for i in range(161):
        s = 10+i*0.5
        for lane, n in ((-1, 2), (1, -2)):
            wp = m.get_waypoint_xodr(4, lane, s)
            if wp is None or wp.is_junction or wp.lane_type != carla.LaneType.Driving:
                raise RuntimeError('경로 지도점 누락/교차로/주행 차로 아님')
            if abs(wp.lane_width-4) > 0.01:
                raise RuntimeError('설계 차로 폭 불일치')
            error = wp.transform.location.distance(location(s, n, 0))
            max_error = max(max_error, error)
            if error > 0.05:
                raise RuntimeError('직선 평면 가정과 지도 차이 0.05m 초과')
        n, d, dd = shape(s)
        q = location(s, n, 0)
        points.append(dict(s_m=s, n_m=n, x_m=q.x, y_m=q.y, z_m=q.z,
                           yaw_deg=ref.rotation.yaw+math.degrees(math.atan(d)),
                           curvature_per_m=dd/(1+d*d)**1.5))
    box = json.loads(VEHICLE_RECORD.read_text())['bounding_box']
    check = geometry(box)
    if not check['passed']:
        raise RuntimeError('경로의 차체 외곽 여유 미달')
    plan = dict(server_pid=pid, server_version=client.get_server_version(), map=m.name,
                world_id=world.id, road_id=4, reference=pose(ref), points=points,
                shared_s_m=[25, 75], core_s_m=[45, 55], core_n_m=[-3.6, -0.4],
                stop_lines_s_m=dict(A=25, B=75), bounding_box=box,
                source_vehicle_record=str(VEHICLE_RECORD.relative_to(PROJECT)),
                max_map_projection_error_m=max_error, geometry=check,
                scope='정적 통행 제한 가정의 경로 후보; 주행/충돌/인지 검증 아님',
                limitations=['완벽한 경로 추종·평면 자세 가정', '정적 장애물/가림 미검증',
                             '표본 사이 연속 여유 미보장', '새 B정지선75는 설계 후보이며 미실행'])
    write_json_new(out/'path.json', plan)
    if args.preview:
        spectator = world.get_spectator()
        write_json_new(out/'camera-before.json', dict(world_id=world.id, pose=pose(spectator.get_transform())))
        def line(a, b, color):
            world.debug.draw_line(a, b, thickness=0.08, color=color, life_time=180, persistent_lines=False)
        for a, b in zip(points, points[1:]):
            line(location(a['s_m'], a['n_m']), location(b['s_m'], b['n_m']), carla.Color(255, 180, 0))
        corners = [(45, -3.6), (55, -3.6), (55, -0.4), (45, -0.4)]
        for a, b in zip(corners, corners[1:]+corners[:1]):
            line(location(*a), location(*b), carla.Color(255, 0, 0))
        line(location(25, 0), location(25, 4), carla.Color(0, 150, 255))
        line(location(75, -4), location(75, 0), carla.Color(0, 150, 255))
        spectator.set_transform(carla.Transform(location(50, -30, 65),
                                carla.Rotation(pitch=-65, yaw=ref.rotation.yaw+90)))
        write_json_new(out/'preview.json', dict(lines_requested=True, lifetime_s=180,
                        camera_move_requested=True, visual_confirmation='미수집'))
    assert sorted(a.id for a in world.get_actors()) == before_ids
    assert scalar_attributes(world.get_settings()) == before_settings
    write_json_new(out/'verification.json', dict(map_checks_passed=True, actor_ids_unchanged=True,
                    world_settings_unchanged=True, geometry=check,
                    max_map_projection_error_m=max_error, route_point_count=len(points)))
    print(json.dumps(dict(result=str(out), geometry=check, route_points=len(points),
                          map_error_m=max_error, preview=args.preview), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
