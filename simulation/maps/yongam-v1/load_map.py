#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
yongam_map.xodr 를 CARLA 0.9.15 에 불러오고 차선·횡단보도·정지선을 그려 넣는 스크립트

  python load_map.py --check          # 서버 없이 맵 파일만 검사 (carla 파이썬 패키지만 필요)
  python load_map.py                  # 맵 로드 + 도색 + 전체를 위에서 보기
  python load_map.py --view center    # 가운데 교차로를 위에서 보기
  python load_map.py --no-paint       # 도색 없이 로드만

CARLA 의 OpenDRIVE 단독 모드는 도로 면만 만들고 도색은 그리지 않으므로,
이 스크립트가 맵 파일의 차선 정보를 읽어 화면에 선을 그립니다 (맵을 다시 불러오면 지워짐).
시나리오 스크립트에서 쓰려면:  from load_map import paint_markings ; paint_markings(world, xodr_text)
"""
import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET
from collections import deque

import carla

HERE = os.path.dirname(os.path.abspath(__file__))
GEN_PARAMS = dict(vertex_distance=2.0, max_road_length=50.0, wall_height=1.0, additional_width=0.6,
                  smooth_junctions=True, enable_mesh_visibility=True, enable_pedestrian_navigation=True)
STOP_LINE_S = 6.0        # 정지선 위치 (가운데 교차로 접근로 시작점에서, 횡단보도 1 m 앞)
PAINT_Z = 0.03           # 도로 면 위 높이

# CARLA 패키지 버전은 디버그 선 색을 1000배 밝게 그려서 0 이 아닌 채널은 모두 포화된다 -> 순색만 사용
WHITE = carla.Color(255, 255, 255)
YELLOW = carla.Color(255, 255, 0)


# ---------------------------------------------------------------------------
# OpenDRIVE 읽기 (이 맵에서 쓰는 직선/원호, 폭 다항식, roadMark, 횡단보도만 지원)
# ---------------------------------------------------------------------------
class Road:
    def __init__(self, el):
        self.id = int(el.get("id"))
        self.length = float(el.get("length"))
        self.junction = int(el.get("junction"))
        self.geoms = []
        for g in el.find("planView").findall("geometry"):
            k = float(g[0].get("curvature")) if g[0].tag == "arc" else 0.0
            self.geoms.append((float(g.get("s")), float(g.get("x")), float(g.get("y")), float(g.get("hdg")),
                               float(g.get("length")), g[0].tag, k))
        self.lanes, self.marks = {}, {}
        sec = el.find("lanes").find("laneSection")
        for side in ("left", "center", "right"):
            node = sec.find(side)
            if node is None:
                continue
            for ln in node.findall("lane"):
                lid = int(ln.get("id"))
                w = ln.find("width")
                if w is not None:
                    self.lanes[lid] = (ln.get("type"), tuple(float(w.get(c)) for c in "abcd"))
                rm = ln.find("roadMark")
                if rm is not None:
                    self.marks[lid] = rm.get("type")
        self.crosswalks = [(float(o.get("s")), float(o.get("width")), float(o.get("length")) / 2)
                           for o in el.iter("object") if o.get("type") == "crosswalk" and o.get("name") != "T910_crosswalk"]

    def pose(self, s):
        s = min(max(s, 0.0), self.length)
        g = self.geoms[0]
        for gg in self.geoms:
            if gg[0] <= s + 1e-9:
                g = gg
        s0, x, y, h, _, kind, k = g
        ds = s - s0
        if kind == "line":
            return x + ds * math.cos(h), y + ds * math.sin(h), h
        h1 = h + k * ds
        return x + (math.sin(h1) - math.sin(h)) / k, y - (math.cos(h1) - math.cos(h)) / k, h1

    def width(self, lid, s):
        a, b, c, d = self.lanes[lid][1]
        return a + b * s + c * s * s + d * s ** 3

    def border(self, lid, s):
        sign = 1 if lid > 0 else -1
        return sign * sum(self.width(sign * k, s) for k in range(1, abs(lid) + 1))

    def xy(self, s, t):
        x, y, h = self.pose(s)
        return x - t * math.sin(h), y + t * math.cos(h)

    def stations(self, s0, s1, step=1.5):
        """s0~s1 사이 샘플 위치: 직선은 양 끝만, 원호는 step 간격."""
        out = [s0]
        for gs, _, _, _, glen, kind, _ in self.geoms:
            a, b = max(gs, s0), min(gs + glen, s1)
            if b <= a:
                continue
            if kind == "arc":
                n = max(1, int(math.ceil((b - a) / step)))
                out += [a + (b - a) * i / n for i in range(1, n + 1)]
            else:
                out.append(b)
        return sorted(set(round(v, 6) for v in out))

    def n_driving(self, side):
        return sum(1 for lid, (lt, _) in self.lanes.items() if lt == "driving" and lid * side > 0)


def parse_roads(xodr_text):
    root = ET.fromstring(xodr_text.encode("utf-8"))
    return {r.id: r for r in (Road(e) for e in root.findall("road"))}, root


# ---------------------------------------------------------------------------
# 도색
# ---------------------------------------------------------------------------
class Painter:
    """폭이 있는 선을 가는 디버그 선 여러 줄로 채워 그린다 (굵은 선은 카메라를 향해 세워지므로)."""

    def __init__(self, world, life_time=0.0, clear_ranges=None):
        self.dbg = world.debug
        self.life = life_time
        self.calls = 0
        self.clear_ranges = clear_ranges or {}

    def _loc(self, p):
        return carla.Location(x=p[0], y=-p[1], z=PAINT_Z)          # xodr -> carla

    def polyline(self, pts, color):
        for a, b in zip(pts, pts[1:]):
            self.dbg.draw_line(self._loc(a), self._loc(b), 0.06, color, self.life, True)
            self.calls += 1

    def band(self, road, s0, s1, t_center, width, color):
        """도로 기준선을 따라 (t_center 중심, 폭 width) 띠를 칠한다."""
        spans=[(s0,s1)]
        for lo,hi in self.clear_ranges.get(str(road.id),[]):
            spans=[part for a,b in spans for part in ((a,min(b,lo)),(max(a,hi),b)) if part[1]>part[0]]
        if spans!=[(s0,s1)]:
            for a,b in spans:self.band(road,a,b,t_center,width,color)
            return
        n = max(1, int(round(width / 0.05)))
        st = road.stations(s0, s1)
        for i in range(n):
            t = t_center - width / 2 + width * (i + 0.5) / n
            self.polyline([road.xy(s, t) for s in st], color)

    def cross_band(self, road, s0, s1, t0, t1, color):
        """도로를 가로지르는 방향의 띠 (정지선 등): s0~s1 폭, t0~t1 길이."""
        n = max(1, int(round((s1 - s0) / 0.05)))
        for i in range(n):
            s = s0 + (s1 - s0) * (i + 0.5) / n
            self.polyline([road.xy(s, t0), road.xy(s, t1)], color)


def paint_markings(world, xodr_text, life_time=0.0, clear_ranges=None):
    roads, _ = parse_roads(xodr_text)
    p = Painter(world, life_time, clear_ranges)
    for r in roads.values():
        if r.junction != -1:
            continue
        s_from = STOP_LINE_S + 0.45 if r.crosswalks else 0.0
        # 중앙선
        center = r.marks.get(0, "none")
        if center == "solid solid":
            for off in (-0.15, 0.15):
                p.band(r, s_from, r.length, off, 0.12, YELLOW)
        elif center == "solid":
            p.band(r, s_from, r.length, 0.0, 0.15, YELLOW)
        # 같은 방향 차로 사이 백색 점선 (3 m 칠, 5 m 띄움)
        for lid, mtype in r.marks.items():
            if lid == 0 or mtype != "broken" or r.lanes.get(lid, ("",))[0] != "driving":
                continue
            s = s_from
            while s + 3.0 <= r.length:
                p.band(r, s, s + 3.0, r.border(lid, s), 0.15, WHITE)
                s += 8.0
        # 횡단보도, 정지선, 점자블록 (가운데 교차로 접근로)
        for s_c, wcw, half in r.crosswalks:
            n = int((2 * half + 0.5) // 1.0)
            first = -(n - 0.5) / 2 + 0.25
            for i in range(n):
                p.band(r, s_c - wcw / 2, s_c + wcw / 2, first + i, 0.5, WHITE)
            for t0 in (half, -half - 0.6):
                p.band(r, s_c - wcw / 2, s_c + wcw / 2, t0 + 0.3, 0.6, YELLOW)
            inbound = r.n_driving(+1) * r.width(1, 0.0)
            p.cross_band(r, STOP_LINE_S, STOP_LINE_S + 0.45, 0.3, inbound, WHITE)
    return p.calls


# ---------------------------------------------------------------------------
# 오프라인 검사
# ---------------------------------------------------------------------------
def find_route(start, road, lane, step=1.0, max_nodes=8000):
    q, seen = deque([(start, [start])]), set()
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


def check(xodr_text):
    cmap = carla.Map("yongam_map", xodr_text)
    roads, root = parse_roads(xodr_text)
    fails = 0

    def report(ok, msg):
        nonlocal fails
        print("  [%s] %s" % ("OK" if ok else "FAIL", msg))
        fails += 0 if ok else 1

    wps = cmap.generate_waypoints(2.0)
    report(len(wps) > 1000, "waypoint %d 개" % len(wps))
    juncs = {w.get_junction().id for w in wps if w.is_junction}
    report(len(juncs) == 5, "교차로 %d 개 %s" % (len(juncs), sorted(juncs)))
    cws = cmap.get_crosswalks()
    polys, start = 0, 0
    for i in range(1, len(cws)):
        if i > start and cws[i].distance(cws[start]) < 1e-3:
            polys, start = polys + 1, i + 1
    report(polys == 4, "횡단보도 %d 개" % polys)

    # 맵 파일의 모든 교차로 연결(차로 단위)을 실제로 따라가 보기
    road_el = {int(e.get("id")): e for e in root.findall("road")}
    ok_moves, total = 0, 0
    for j in root.findall("junction"):
        for con in j.findall("connection"):
            inc = roads[int(con.get("incomingRoad"))]
            cid = int(con.get("connectingRoad"))
            out_id = int(road_el[cid].find("link/successor").get("elementId"))
            for ll in con.findall("laneLink"):
                fr, to = int(ll.get("from")), int(ll.get("to"))
                if roads[cid].lanes[to][0] != "driving":
                    continue
                lane_el = [l for l in road_el[cid].iter("lane") if int(l.get("id")) == to][0]
                out_lane = int(lane_el.find("link/successor").get("id"))
                s0 = inc.length - 8.0 if fr < 0 else 8.0
                total += 1
                wp = cmap.get_waypoint_xodr(inc.id, fr, s0)
                route = find_route(wp, out_id, out_lane) if wp else None
                if route and any(w.road_id == cid for w in route):
                    ok_moves += 1
                else:
                    report(False, "J%s road %d%+d -> road %d%+d 경로 없음" % (j.get("id"), inc.id, fr, out_id, out_lane))
    report(ok_moves == total, "교차로 통행 경로 %d / %d 개 통과" % (ok_moves, total))
    wp = cmap.get_waypoint_xodr(1, 1, 40.0)
    route = find_route(wp, 4, -1) if wp else None
    report(route is not None, "남쪽 접근로 -> 가운데 교차로 좌회전 -> 서쪽 도로")
    return fails


def main():
    ap = argparse.ArgumentParser(description="yongam_map 검사/로드/도색")
    ap.add_argument("--xodr", default=os.path.join(HERE, "yongam_map.xodr"))
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--check", action="store_true", help="서버 없이 맵 파일만 검사")
    ap.add_argument("--no-paint", action="store_true", help="도색 없이 로드만")
    ap.add_argument("--view", choices=["map", "center"], default="map", help="시점: 전체(map) / 가운데 교차로(center)")
    args = ap.parse_args()
    with open(args.xodr, encoding="utf-8") as f:
        xodr = f.read()

    if args.check:
        print("== 오프라인 검사 (carla.Map)")
        fails = check(xodr)
        print("결과:", "모두 통과" if fails == 0 else "%d 개 실패" % fails)
        sys.exit(1 if fails else 0)

    client = carla.Client(args.host, args.port)
    client.set_timeout(120.0)
    print("== 맵 생성 중 (수십 초 걸릴 수 있음)")
    world = client.generate_opendrive_world(xodr, carla.OpendriveGenerationParameters(**GEN_PARAMS))
    world.wait_for_tick()
    print("   map:", world.get_map().name)
    if not args.no_paint:
        n = paint_markings(world, xodr)
        print("== 차선·횡단보도·정지선 도색 완료 (선 %d 개, 맵을 다시 불러오기 전까지 유지)" % n)
    if args.view == "center":
        tf = carla.Transform(carla.Location(x=0.0, y=0.0, z=60.0), carla.Rotation(pitch=-90.0, yaw=-90.0))
    else:
        tf = carla.Transform(carla.Location(x=0.0, y=-45.0, z=230.0), carla.Rotation(pitch=-90.0, yaw=-90.0))
    world.get_spectator().set_transform(tf)
    print("완료. 화면 위쪽 = 북쪽")


if __name__ == "__main__":
    main()
