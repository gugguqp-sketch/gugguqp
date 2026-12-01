#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
melon_intersection.xodr 를 CARLA 0.9.15 에서 검사하고 불러오는 스크립트

  # 1) 서버 없이 맵 파일만 검사 (carla 파이썬 패키지만 있으면 됨)
  python load_map.py --check

  # 2) 실행 중인 CARLA 서버에 맵 로드 + 시나리오 기준점·경로 표시
  python load_map.py

  # 3) 로드 후 A·B·M·P1·P2·어린이를 기준 위치에 세워 보기 (Ctrl+C 로 정리)
  python load_map.py --spawn
"""
import argparse
import json
import os
import sys
import time
from collections import deque

import carla

HERE = os.path.dirname(os.path.abspath(__file__))

# CARLA 문서 기본값과 같음. wall_height=1.0 은 보도 바깥에 1 m 벽을 세워 차가 맵 밖으로 떨어지지 않게 함
GEN_PARAMS = dict(vertex_distance=2.0, max_road_length=50.0, wall_height=1.0,
                  additional_width=0.6, smooth_junctions=True,
                  enable_mesh_visibility=True, enable_pedestrian_navigation=True)

ROUTES = [  # (이름, 출발 road, lane, s, 도착 road, lane)
    ("A 좌회전  남(+1) -> 서(-1)", 1, 1, 60.0, 4, -1),
    ("B 우회전  북(+1) -> 서(-2)", 3, 1, 50.0, 4, -2),
    ("B 크게 우회전  북(+1) -> 서(-1)", 3, 1, 50.0, 4, -1),
    ("M 직진  남(+1) -> 북(-1)", 1, 1, 80.0, 3, -1),
    ("M 좌회전  남(+1) -> 서(-1)", 1, 1, 80.0, 4, -1),
]

COLORS = {"A": carla.Color(42, 120, 214), "B": carla.Color(235, 104, 52),
          "M": carla.Color(27, 175, 122), "P": carla.Color(90, 90, 90),
          "C": carla.Color(184, 34, 47), "X": carla.Color(230, 190, 40)}


def read_inputs(args):
    with open(args.xodr, encoding="utf-8") as f:
        xodr = f.read()
    with open(args.points, encoding="utf-8") as f:
        pts = json.load(f)
    return xodr, pts


def find_route(start, road, lane, step=1.0, max_nodes=6000):
    """waypoint.next() 를 따라가며 (road, lane) 에 도달하는 경로를 찾는다."""
    q = deque([(start, [start])])
    seen = set()
    while q:
        wp, route = q.popleft()
        if wp.road_id == road and wp.lane_id == lane:
            return route
        key = (wp.road_id, wp.lane_id, round(wp.s * 2))
        if key in seen:
            continue
        seen.add(key)
        if len(seen) > max_nodes:
            break
        for n in wp.next(step):
            q.append((n, route + [n]))
    return None


def count_polygons(points):
    """get_crosswalks() 결과: 닫힌 다각형(첫 점 반복)들이 이어져 있음."""
    polys, start = 0, 0
    for i in range(1, len(points)):
        if i > start and points[i].distance(points[start]) < 1e-3:
            polys += 1
            start = i + 1
    return polys


def check_map(cmap, pts):
    fails = 0

    def report(ok, msg):
        nonlocal fails
        print("  [%s] %s" % ("OK" if ok else "FAIL", msg))
        fails += 0 if ok else 1

    wps = cmap.generate_waypoints(2.0)
    report(len(wps) > 300, "waypoint %d 개 (2 m 간격)" % len(wps))
    report(len(cmap.get_topology()) >= 24, "topology 구간 %d 개" % len(cmap.get_topology()))
    juncs = {w.get_junction().id for w in wps if w.is_junction}
    report(len(juncs) == 1, "교차로 %d 개 %s" % (len(juncs), sorted(juncs)))
    cws = cmap.get_crosswalks()
    report(count_polygons(cws) == 4, "횡단보도 다각형 %d 개" % count_polygons(cws))

    for name, r0, l0, s0, r1, l1 in ROUTES:
        start = cmap.get_waypoint_xodr(r0, l0, s0)
        route = find_route(start, r1, l1) if start else None
        via = [w.road_id for w in route if w.is_junction][:1] if route else []
        report(route is not None, "%s  (교차로 연결로 %s)" % (name, via[0] if via else "-"))

    # scenario_points.json 의 CARLA 좌표가 실제 맵과 맞는지
    for key, p in pts["points"].items():
        loc = carla.Location(p["carla"]["x"], p["carla"]["y"], 0.0)
        lane_type = carla.LaneType.Sidewalk if p["lane_id"] in (-3, 3) else carla.LaneType.Driving
        wp = cmap.get_waypoint(loc, project_to_road=True, lane_type=lane_type)
        ok = wp is not None and wp.road_id == p["road_id"] and wp.lane_id == p["lane_id"]
        report(ok, "%-17s road %s lane %+d  (carla x=%.2f, y=%.2f)"
               % (key, p["road_id"], p["lane_id"], loc.x, loc.y))
    return fails


def draw_scenario(world, cmap, pts, life):
    dbg = world.debug
    up = carla.Location(z=0.4)
    for name, r0, l0, s0, r1, l1 in ROUTES[:4]:
        start = cmap.get_waypoint_xodr(r0, l0, s0)
        route = find_route(start, r1, l1) if start else None
        if not route:
            continue
        last = route[-1]
        route += last.next_until_lane_end(1.0)[:40]
        col = COLORS[name[0]]
        for a, b in zip(route, route[1:]):
            dbg.draw_line(a.transform.location + up, b.transform.location + up, 0.12, col, life)
    pairs = [("A_spawn", "A"), ("A_stop_line", "A"), ("A_goal", "A"), ("M_spawn", "M"),
             ("M_overtake_start", "M"), ("M_overtake_end", "M"), ("B_spawn", "B"), ("B_stop_line", "B"),
             ("P1", "P"), ("P2", "P"), ("child", "C"), ("conflict_point", "C")]
    for key, c in pairs:
        p = pts["points"][key]["carla"]
        loc = carla.Location(p["x"], p["y"], 0.5)
        dbg.draw_point(loc, 0.25, COLORS[c], life)
        dbg.draw_string(loc + carla.Location(z=1.5), key, False, COLORS[c], life)
    trig = pts["child_trigger"]["examples"][0]
    wp = cmap.get_waypoint_xodr(4, -1, trig["A_30kmh_trigger_s_on_west_road"])
    if wp:
        r = wp.transform.get_right_vector()
        c0 = wp.transform.location
        half = wp.lane_width / 2
        dbg.draw_line(c0 - r * half + up, c0 + r * half + up, 0.15, COLORS["C"], life)
        dbg.draw_string(c0 + carla.Location(z=2.0), "child trigger", False, COLORS["C"], life)
    cws = cmap.get_crosswalks()
    for a, b in zip(cws, cws[1:]):
        if a.distance(b) < 15:
            dbg.draw_line(a + up, b + up, 0.08, COLORS["X"], life)


def pick(lib, patterns, base_type=None):
    for pat in patterns:
        bps = lib.filter(pat)
        if bps:
            return bps[0]
    if base_type:
        for bp in lib.filter("vehicle.*"):
            if bp.has_attribute("base_type") and bp.get_attribute("base_type").as_str() == base_type:
                return bp
    return lib.filter("vehicle.*")[0]


def pick_child(lib):
    walkers = list(lib.filter("walker.pedestrian.*"))
    for bp in walkers:
        if bp.has_attribute("age") and bp.get_attribute("age").as_str() == "child":
            return bp
    for wid in ("0048", "0049", "0009", "0010", "0011", "0012", "0013", "0014"):
        found = [b for b in walkers if b.id.endswith(wid)]
        if found:
            return found[0]
    return walkers[0]


def spawn_demo(world, pts):
    lib = world.get_blueprint_library()
    plan = [
        ("A", pick(lib, ["vehicle.lincoln.mkz_2020", "vehicle.tesla.model3"]), "A_spawn"),
        ("B", pick(lib, ["vehicle.toyota.prius", "vehicle.audi.a2"]), "B_spawn"),
        ("M", pick(lib, ["vehicle.yamaha.yzf", "vehicle.kawasaki.ninja"], "motorcycle"), "M_spawn"),
        ("P1", pick(lib, ["vehicle.audi.a2", "vehicle.mini.cooper_s"]), "P1"),
        ("P2", pick(lib, ["vehicle.mercedes.sprinter", "vehicle.volkswagen.t2_2021", "vehicle.volkswagen.t2"], "van"), "P2"),
        ("C", pick_child(lib), "child"),
    ]
    actors = []
    for role, bp, key in plan:
        if bp.has_attribute("role_name"):
            bp.set_attribute("role_name", role)
        if bp.has_attribute("is_invincible"):
            bp.set_attribute("is_invincible", "false")
        p = pts["points"][key]["carla"]
        tf = carla.Transform(carla.Location(p["x"], p["y"], p["z"]), carla.Rotation(yaw=p["yaw"]))
        actor = world.try_spawn_actor(bp, tf)
        print("  %-3s %-32s %s" % (role, bp.id, "OK" if actor else "실패 (자리 겹침?)"))
        if actor is None:
            continue
        actors.append(actor)
        if role in ("P1", "P2"):
            actor.apply_control(carla.VehicleControl(hand_brake=True))
            actor.set_light_state(carla.VehicleLightState(
                carla.VehicleLightState.LeftBlinker | carla.VehicleLightState.RightBlinker))
        if role == "P2":
            print("      P2 길이 %.2f m (scenario_points 가정 5.9 m)" % (2 * actor.bounding_box.extent.x))
    return actors


def main():
    ap = argparse.ArgumentParser(description="melon_intersection 맵 검사/로드")
    ap.add_argument("--xodr", default=os.path.join(HERE, "melon_intersection.xodr"))
    ap.add_argument("--points", default=os.path.join(HERE, "scenario_points.json"))
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--check", action="store_true", help="서버 없이 맵 파일만 검사")
    ap.add_argument("--spawn", action="store_true", help="시나리오 차량·보행자를 기준 위치에 배치")
    ap.add_argument("--life", type=float, default=300.0, help="표시선 유지 시간(초)")
    args = ap.parse_args()
    xodr, pts = read_inputs(args)

    if args.check:
        print("== 오프라인 검사 (carla.Map)")
        fails = check_map(carla.Map("melon_intersection", xodr), pts)
        print("결과:", "모두 통과" if fails == 0 else "%d 개 실패" % fails)
        sys.exit(1 if fails else 0)

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    print("== 맵 생성 중 (수십 초 걸릴 수 있음)")
    world = client.generate_opendrive_world(xodr, carla.OpendriveGenerationParameters(**GEN_PARAMS))
    time.sleep(2.0)
    cmap = world.get_map()
    print("   map:", cmap.name, "/ spawn points:", len(cmap.get_spawn_points()))

    # 위에서 내려다보기: 화면 위쪽 = 북쪽(xodr +y = carla -y)
    world.get_spectator().set_transform(carla.Transform(
        carla.Location(x=-30.0, y=5.0, z=120.0), carla.Rotation(pitch=-90.0, yaw=-90.0)))
    draw_scenario(world, cmap, pts, args.life)
    print("== 기준점·경로 표시 완료 (%.0f 초 유지)" % args.life)

    if not args.spawn:
        return
    print("== 시나리오 액터 배치")
    actors = spawn_demo(world, pts)
    print("Ctrl+C 를 누르면 배치한 액터를 지웁니다.")
    try:
        while True:
            world.wait_for_tick()
    except KeyboardInterrupt:
        pass
    finally:
        client.apply_batch([carla.command.DestroyActor(a) for a in actors])
        print("정리 완료")


if __name__ == "__main__":
    main()
