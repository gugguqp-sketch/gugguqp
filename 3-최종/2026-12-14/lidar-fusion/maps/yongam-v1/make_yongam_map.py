#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
용암동 참조 교차로 맵 -> CARLA 0.9.15 용 OpenDRIVE(.xodr) 생성기

    python3 make_yongam_map.py                ->  yongam_map.xodr, map_info.json
    python3 make_yongam_map.py --out-dir maps

평면도(yongam_map_plan.png)와 같은 치수로 만든다. 표준 라이브러리만 사용.
같은 파라미터면 항상 같은 파일이 나온다 (재현성).

좌표: 원점 = 가운데(시나리오) 교차로 중심, x = 동(+), y = 북(+), 단위 m
CARLA : x_carla = x, y_carla = -y, yaw_carla(도) = -hdg(도)

도로 구성
    1 남북 남쪽 구간   2 동서 동쪽 구간   3 남북 북쪽 구간   4 동서 서쪽 구간
    5 순환도로 남서    6 순환도로 남동    7 순환도로 북동    8 순환도로 북서
    교차로 900(가운데, 십자) 910(서 T) 920(남 T) 930(동 T) 940(북 T, 사선)
"""

import argparse
import json
import math
import os
import xml.etree.ElementTree as ET

# ---------------------------------------------------------------------------
# 1. 치수 (평면도와 동일)
# ---------------------------------------------------------------------------
MAP_NAME = "yongam_map"
MAP_VERSION = "1.0"
MAP_DATE = "2026-10-30"

LANE = 3.3                                   # 모든 차로 폭
N_EW, N_NS, N_RG = 2, 1, 1                   # 편도 차로 수: 동서 / 남북 / 순환
WALK_EW, WALK_NS, WALK_RG = 3.0, 2.5, 2.5    # 보도 폭
BW, HS, H_W, H_E = 120.0, 60.0, 50.0, 150.0  # 블록 가로, 남쪽 블록 세로, 북쪽 블록 서단/동단 세로 (연석 기준)
RC = 7.0                                     # 교차로 모서리 연석 반경
RR = 12.0                                    # 순환도로 모서리 반경 (중심선)
SPEED = {"ew": 50, "ns": 30, "ring": 30}     # km/h
CROSSWALK = (1.0, 5.0)                       # 가운데 교차로 각 접근로 s = 1~5 m (폭 4 m)
STOP_LINE_S = 6.0                            # 정지선 (횡단보도 1 m 앞) - 도색 스크립트가 사용
NORTH_T = {"stem": 15.5, "west": 15.5, "east": 9.0}   # 사선 T자 교차로 경계: 두 중심선 교점에서의 거리

J_CENTER, J_WEST, J_SOUTH, J_EAST, J_NORTH = 900, 910, 920, 930, 940

# 파생 치수
EWH, NSH, RGH = N_EW * LANE, N_NS * LANE, N_RG * LANE   # 차도 반폭
XC = NSH + BW                     # 123.3 동/서 순환도로 안쪽 연석 x
XR = XC + RGH                     # 126.6 동/서 순환도로 중심선 x
YSC = -(EWH + HS)                 # -66.6 남쪽 순환도로 안쪽 연석 y
YR = YSC - RGH                    # -69.9 남쪽 순환도로 중심선 y
PA = (-XC, EWH + H_W)             # 북쪽 사선도로 안쪽 연석이 지나는 점
PB = (XC, EWH + H_E)
K = (PB[1] - PA[1]) / (PB[0] - PA[0])
NK = math.hypot(1.0, K)
X0 = NSH + RC                     # 10.3 가운데 교차로 경계 (동서 접근로 시작)
Y0 = EWH + RC                     # 13.6 가운데 교차로 경계 (남북 접근로 시작)


def ys(x, off=0.0):
    """북쪽 사선도로 안쪽 연석선 y (off > 0 이면 바깥쪽으로 수직 평행이동)."""
    return PA[1] + K * (x - PA[0]) + off * NK


# ---------------------------------------------------------------------------
# 2. 기하 도구
# ---------------------------------------------------------------------------
def wrap(a):
    a = math.fmod(a + math.pi, 2.0 * math.pi)
    if a <= 0.0:
        a += 2.0 * math.pi
    return a - math.pi


def unit(v):
    n = math.hypot(v[0], v[1])
    return v[0] / n, v[1] / n


def advance(x, y, h, kind, length, k):
    if kind == "line":
        return x + length * math.cos(h), y + length * math.sin(h), h
    h1 = h + k * length
    return x + (math.sin(h1) - math.sin(h)) / k, y - (math.cos(h1) - math.cos(h)) / k, h1


class Geo:
    """시작 자세 + [(kind, length, curvature)] 로 된 기준선."""

    def __init__(self, x, y, h, segs):
        self.x, self.y, self.h, self.segs = x, y, h, segs
        self.length = sum(sg[1] for sg in segs)

    def pose(self, s):
        x, y, h = self.x, self.y, self.h
        for kind, length, k in self.segs:
            if s <= length + 1e-12:
                return advance(x, y, h, kind, max(0.0, s), k)
            x, y, h = advance(x, y, h, kind, length, k)
            s -= length
        return x, y, h

    def point(self, s, t):
        x, y, h = self.pose(s)
        return x - t * math.sin(h), y + t * math.cos(h)

    def sub(self, s0, s1):
        x, y, h = self.pose(s0)
        segs, acc = [], 0.0
        for kind, length, k in self.segs:
            a, b = max(acc, s0), min(acc + length, s1)
            if b - a > 1e-9:
                segs.append((kind, b - a, k))
            acc += length
        return Geo(x, y, h, segs)


def fit_path(p0, h0, p1, h1, rmax=None):
    """(p0,h0) -> (p1,h1) 를 직선-원호-직선으로 잇는다. rmax 가 있으면 원호 반지름 상한."""
    dh = wrap(h1 - h0)
    rx, ry = p1[0] - p0[0], p1[1] - p0[1]
    if abs(dh) < 1e-9:
        if abs(math.cos(h0) * ry - math.sin(h0) * rx) > 1e-6:
            raise ValueError("직진 연결로의 양 끝이 한 직선 위에 있지 않습니다")
        return [("line", math.hypot(rx, ry), 0.0)]
    d0, d1 = (math.cos(h0), math.sin(h0)), (math.cos(h1), math.sin(h1))
    det = d0[0] * d1[1] - d0[1] * d1[0]
    a = (rx * d1[1] - ry * d1[0]) / det
    b = (d0[0] * ry - d0[1] * rx) / det
    if a < -1e-9 or b < -1e-9:
        raise ValueError("연결로 기하를 만들 수 없습니다")
    th = math.tan(abs(dh) / 2.0)
    radius = min(a, b) / th
    if rmax is not None:
        radius = min(radius, rmax)
    t = radius * th
    segs = []
    if a - t > 1e-9:
        segs.append(("line", a - t, 0.0))
    segs.append(("arc", radius * abs(dh), math.copysign(1.0 / radius, dh)))
    if b - t > 1e-9:
        segs.append(("line", b - t, 0.0))
    x, y, h = p0[0], p0[1], h0
    for kind, length, k in segs:
        x, y, h = advance(x, y, h, kind, length, k)
    if math.hypot(x - p1[0], y - p1[1]) > 1e-6 or abs(wrap(h - h1)) > 1e-9:
        raise ValueError("연결로 끝점 불일치")
    return segs


def blend(w0, w1, length):
    dw = w1 - w0
    return (w0, 0.0, 3.0 * dw / length ** 2, -2.0 * dw / length ** 3)


def num(v):
    if abs(v) < 1e-12:
        v = 0.0
    return format(v, ".12g")


# ---------------------------------------------------------------------------
# 3. 순환도로 (모서리를 반경 RR 로 둥글게 한 닫힌 경로)
# ---------------------------------------------------------------------------
def ring_geo():
    verts = [(-XR, YR), (XR, YR), (XR, ys(XR, RGH)), (-XR, ys(-XR, RGH))]   # 남서, 남동, 북동, 북서 (반시계)
    corners = []
    for i, V in enumerate(verts):
        P, N = verts[i - 1], verts[(i + 1) % 4]
        din, dout = unit((V[0] - P[0], V[1] - P[1])), unit((N[0] - V[0], N[1] - V[1]))
        alpha = math.acos(max(-1.0, min(1.0, -(din[0] * dout[0] + din[1] * dout[1]))))
        t = RR / math.tan(alpha / 2.0)
        corners.append(((V[0] - din[0] * t, V[1] - din[1] * t), (V[0] + dout[0] * t, V[1] + dout[1] * t),
                        math.pi - alpha))
    start = (-XR, 0.0)                         # 서쪽 T 교차로 중심에서 남쪽으로 출발
    segs, cur = [], start
    marks = {}
    for i, (tin, tout, turn) in enumerate(corners):
        segs.append(("line", math.dist(cur, tin), 0.0))
        segs.append(("arc", RR * turn, 1.0 / RR))
        cur = tout
    segs.append(("line", math.dist(cur, start), 0.0))
    g = Geo(start[0], start[1], -math.pi / 2, segs)
    end = g.pose(g.length)
    assert math.dist(end[:2], start) < 1e-9 and abs(wrap(end[2] + math.pi / 2)) < 1e-9

    def s_on(point):        # 직선 구간 위 점의 s
        acc = 0.0
        for kind, length, k in g.segs:
            x, y, h = g.pose(acc)
            if kind == "line":
                u = (point[0] - x) * math.cos(h) + (point[1] - y) * math.sin(h)
                v = -(point[0] - x) * math.sin(h) + (point[1] - y) * math.cos(h)
                if -1e-6 <= u <= length + 1e-6 and abs(v) < 1e-6:
                    return acc + u
            acc += length
        raise ValueError("point not on ring straight")

    marks["south"] = s_on((0.0, YR))
    marks["east"] = s_on((XR, 0.0))
    marks["north"] = s_on((0.0, ys(0.0, RGH)))
    return g, marks


RING, RING_S = ring_geo()


# ---------------------------------------------------------------------------
# 4. 도로(교차로 사이 구간)
# ---------------------------------------------------------------------------
def make_leg(rid, name, geo, n, walk, speed, center_mark, pred_j, succ_j, crosswalk=False):
    return dict(id=rid, name=name, geo=geo, n=n, walk=walk, speed=speed, center=center_mark,
                pred=pred_j, succ=succ_j, crosswalk=crosswalk)


def build_legs():
    yn = ys(0.0, RGH) - NORTH_T["stem"]
    L = {}
    L[1] = make_leg(1, "ns_south", Geo(0.0, -Y0, -math.pi / 2, [("line", (YR + RGH + RC) * -1 - Y0, 0.0)]),
                    N_NS, WALK_NS, SPEED["ns"], "solid solid", J_CENTER, J_SOUTH, True)
    L[2] = make_leg(2, "ew_east", Geo(X0, 0.0, 0.0, [("line", XR - RGH - RC - X0, 0.0)]),
                    N_EW, WALK_EW, SPEED["ew"], "solid solid", J_CENTER, J_EAST, True)
    L[3] = make_leg(3, "ns_north", Geo(0.0, Y0, math.pi / 2, [("line", yn - Y0, 0.0)]),
                    N_NS, WALK_NS, SPEED["ns"], "solid solid", J_CENTER, J_NORTH, True)
    L[4] = make_leg(4, "ew_west", Geo(-X0, 0.0, math.pi, [("line", XR - RGH - RC - X0, 0.0)]),
                    N_EW, WALK_EW, SPEED["ew"], "solid solid", J_CENTER, J_WEST, True)
    t_we, t_s = EWH + RC, NSH + RC                      # T자 교차로 경계 (순환도로 위 거리)
    sS, sE, sN = RING_S["south"], RING_S["east"], RING_S["north"]
    L[5] = make_leg(5, "ring_southwest", RING.sub(t_we, sS - t_s), N_RG, WALK_RG, SPEED["ring"], "solid",
                    J_WEST, J_SOUTH)
    L[6] = make_leg(6, "ring_southeast", RING.sub(sS + t_s, sE - t_we), N_RG, WALK_RG, SPEED["ring"], "solid",
                    J_SOUTH, J_EAST)
    L[7] = make_leg(7, "ring_northeast", RING.sub(sE + t_we, sN - NORTH_T["east"]), N_RG, WALK_RG, SPEED["ring"],
                    "solid", J_EAST, J_NORTH)
    L[8] = make_leg(8, "ring_northwest", RING.sub(sN + NORTH_T["west"], RING.length - t_we), N_RG, WALK_RG,
                    SPEED["ring"], "solid", J_NORTH, J_WEST)
    return L


LEGS = build_legs()

# ---------------------------------------------------------------------------
# 5. 교차로 안 이동 경로
#    (교차로, 진입 도로, 진입 차로, 진출 도로, 진출 차로, 종류, 보도 포함)
#    차로 번호는 각 도로의 OpenDRIVE 차로 id (음수 = 기준선 방향으로 주행)
# ---------------------------------------------------------------------------
MOVES = [
    # 가운데 십자 교차로 (모든 접근로가 이 교차로에서 시작: 진입 = +, 진출 = -)
    (J_CENTER, 1, 1, 3, -1, "through", False),
    (J_CENTER, 1, 1, 4, -1, "left", False),
    (J_CENTER, 1, 1, 2, -2, "right", True),
    (J_CENTER, 1, 1, 2, -1, "right_wide", False),
    (J_CENTER, 3, 1, 1, -1, "through", False),
    (J_CENTER, 3, 1, 2, -1, "left", False),
    (J_CENTER, 3, 1, 4, -2, "right", True),
    (J_CENTER, 3, 1, 4, -1, "right_wide", False),
    (J_CENTER, 2, 1, 4, -1, "through", False),
    (J_CENTER, 2, 2, 4, -2, "through", False),
    (J_CENTER, 2, 1, 1, -1, "left", False),
    (J_CENTER, 2, 2, 3, -1, "right", True),
    (J_CENTER, 4, 1, 2, -1, "through", False),
    (J_CENTER, 4, 2, 2, -2, "through", False),
    (J_CENTER, 4, 1, 3, -1, "left", False),
    (J_CENTER, 4, 2, 1, -1, "right", True),
    # 서쪽 T (줄기 4, 순환 8 -> 5 가 남쪽 방향)
    (J_WEST, 4, -2, 8, 1, "right", True),
    (J_WEST, 4, -1, 5, -1, "left", False),
    (J_WEST, 8, -1, 5, -1, "through", True),
    (J_WEST, 8, -1, 4, 1, "left", False),
    (J_WEST, 5, 1, 8, 1, "through", False),
    (J_WEST, 5, 1, 4, 2, "right", True),
    (J_WEST, 4, -1, 8, 1, "right_wide", False),     # 편도 2차로 줄기: 안쪽 차로 우회전도 허용 (교차로 바닥 빈틈 메움)
    (J_WEST, 5, 1, 4, 1, "right_wide", False),
    # 남쪽 T (줄기 1, 순환 5 -> 6 이 동쪽 방향)
    (J_SOUTH, 1, -1, 5, 1, "right", True),
    (J_SOUTH, 1, -1, 6, -1, "left", False),
    (J_SOUTH, 5, -1, 6, -1, "through", True),
    (J_SOUTH, 5, -1, 1, 1, "left", False),
    (J_SOUTH, 6, 1, 5, 1, "through", False),
    (J_SOUTH, 6, 1, 1, 1, "right", True),
    # 동쪽 T (줄기 2, 순환 6 -> 7 이 북쪽 방향)
    (J_EAST, 2, -2, 6, 1, "right", True),
    (J_EAST, 2, -1, 7, -1, "left", False),
    (J_EAST, 6, -1, 7, -1, "through", True),
    (J_EAST, 6, -1, 2, 1, "left", False),
    (J_EAST, 7, 1, 6, 1, "through", False),
    (J_EAST, 7, 1, 2, 2, "right", True),
    (J_EAST, 2, -1, 6, 1, "right_wide", False),
    (J_EAST, 7, 1, 2, 1, "right_wide", False),
    # 북쪽 사선 T (줄기 3, 순환 7 -> 8 이 서남서 방향)
    (J_NORTH, 3, -1, 7, 1, "right", True),
    (J_NORTH, 3, -1, 8, -1, "left", False),
    (J_NORTH, 7, -1, 8, -1, "through", True),
    (J_NORTH, 7, -1, 3, 1, "left", False),
    (J_NORTH, 8, 1, 7, 1, "through", False),
    (J_NORTH, 8, 1, 3, 1, "right", True),
]
CONN_BASE = {J_CENTER: 101, J_WEST: 201, J_SOUTH: 211, J_EAST: 221, J_NORTH: 231}


def lane_end(leg_id, lane, entering):
    """차로의 교차로 쪽 끝에서, 운전자 왼쪽(안쪽) 경계 위 점과 진행 방향."""
    g = LEGS[leg_id]["geo"]
    if entering:
        s = 0.0 if lane < 0 else g.length
    else:
        s = g.length if lane < 0 else 0.0
    t = math.copysign((abs(lane) - 1) * LANE, lane)
    h = g.pose(s)[2] + (math.pi if lane > 0 else 0.0)
    return g.point(s, t), wrap(h)


def build_connections():
    conns, count = [], {}
    for jid, a, la, b, lb, kind, walk in MOVES:
        cid = CONN_BASE[jid] + count.get(jid, 0)
        count[jid] = count.get(jid, 0) + 1
        p0, h0 = lane_end(a, la, False)
        p1, h1 = lane_end(b, lb, True)
        segs = fit_path(p0, h0, p1, h1, (RC + LANE) if kind == "right" else None)
        length = sum(sg[1] for sg in segs)
        lanes = [dict(id=-1, type="driving", width=(LANE, 0.0, 0.0, 0.0), pred=la, succ=lb)]
        if walk:
            ga, gb = LEGS[a], LEGS[b]
            lanes.append(dict(id=-2, type="sidewalk", width=blend(ga["walk"], gb["walk"], length),
                              pred=int(math.copysign(ga["n"] + 1, la)), succ=int(math.copysign(gb["n"] + 1, lb))))
        conns.append(dict(id=cid, junction=jid, a=a, la=la, b=b, lb=lb, kind=kind, geo=Geo(p0[0], p0[1], h0, segs),
                          lanes=lanes, speed=min(LEGS[a]["speed"], LEGS[b]["speed"]),
                          name="j%d_r%d%+d_to_r%d%+d_%s" % (jid, a, la, b, lb, kind)))
    return conns


# ---------------------------------------------------------------------------
# 6. OpenDRIVE XML
# ---------------------------------------------------------------------------
def sub(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {k.rstrip("_"): str(v) for k, v in attrs.items()})


def add_geometry(plan, geo):
    x, y, h, s = geo.x, geo.y, geo.h, 0.0
    for kind, length, k in geo.segs:
        g = sub(plan, "geometry", s=num(s), x=num(x), y=num(y), hdg=num(wrap(h)), length=num(length))
        if kind == "line":
            sub(g, "line")
        else:
            sub(g, "arc", curvature=num(k))
        x, y, h = advance(x, y, h, kind, length, k)
        s += length


def add_mark(lane_el, mark):
    if mark is None:
        sub(lane_el, "roadMark", sOffset="0", type="none", weight="standard", color="standard",
            material="standard", width="0", laneChange="none", height="0")
        return
    mtype, color = mark
    sub(lane_el, "roadMark", sOffset="0", type=mtype, weight="standard", color=color, material="standard",
        width="0.15", laneChange="both" if mtype == "broken" else "none", height="0.02")


def add_lane(parent, lane_id, lane_type, width, mark=None, link=None):
    ln = sub(parent, "lane", id=lane_id, type=lane_type, level="false")
    if link is not None:
        lk = sub(ln, "link")
        sub(lk, "predecessor", id=link[0])
        sub(lk, "successor", id=link[1])
    a, b, c, d = width
    sub(ln, "width", sOffset="0", a=num(a), b=num(b), c=num(c), d=num(d))
    add_mark(ln, mark)


def add_common(road, speed):
    t = sub(road, "type", s="0", type="town")
    sub(t, "speed", max=str(int(speed)), unit="km/h")


def add_profiles(road):
    ep = sub(road, "elevationProfile")
    sub(ep, "elevation", s="0", a="0", b="0", c="0", d="0")
    sub(road, "lateralProfile")


def write_leg(root, leg, cw_id):
    g = leg["geo"]
    road = sub(root, "road", name=leg["name"], length=num(g.length), id=leg["id"], junction="-1")
    lk = sub(road, "link")
    sub(lk, "predecessor", elementType="junction", elementId=leg["pred"])
    sub(lk, "successor", elementType="junction", elementId=leg["succ"])
    add_common(road, leg["speed"])
    add_geometry(sub(road, "planView"), g)
    add_profiles(road)
    sec = sub(sub(road, "lanes"), "laneSection", s="0")
    n, walk = leg["n"], leg["walk"]
    left = sub(sec, "left")
    add_lane(left, n + 1, "sidewalk", (walk, 0, 0, 0))
    for k in range(n, 0, -1):
        add_lane(left, k, "driving", (LANE, 0, 0, 0), ("broken", "white") if k < n else ("solid", "white"))
    cl = sub(sub(sec, "center"), "lane", id="0", type="none", level="false")
    add_mark(cl, (leg["center"], "yellow"))
    right = sub(sec, "right")
    for k in range(1, n + 1):
        add_lane(right, -k, "driving", (LANE, 0, 0, 0), ("broken", "white") if k < n else ("solid", "white"))
    add_lane(right, -(n + 1), "sidewalk", (walk, 0, 0, 0))
    if leg["crosswalk"]:
        objs = sub(road, "objects")
        half = n * LANE
        s_c = (CROSSWALK[0] + CROSSWALK[1]) / 2.0
        wcw = CROSSWALK[1] - CROSSWALK[0]
        ob = sub(objs, "object", type="crosswalk", name="crosswalk", id=cw_id, s=num(s_c), t="0", zOffset="0",
                 validLength="0", orientation="none", length=num(2 * half), width=num(wcw), height="0",
                 hdg=num(math.pi / 2), pitch="0", roll="0")
        ol = sub(ob, "outline")
        for u, v in [(-half, -wcw / 2), (half, -wcw / 2), (half, wcw / 2), (-half, wcw / 2), (-half, -wcw / 2)]:
            sub(ol, "cornerLocal", u=num(u), v=num(v), z="0", height="0")


def write_connection(root, c):
    g = c["geo"]
    road = sub(root, "road", name=c["name"], length=num(g.length), id=c["id"], junction=c["junction"])
    lk = sub(road, "link")
    sub(lk, "predecessor", elementType="road", elementId=c["a"], contactPoint="end" if c["la"] < 0 else "start")
    sub(lk, "successor", elementType="road", elementId=c["b"], contactPoint="start" if c["lb"] < 0 else "end")
    add_common(road, c["speed"])
    add_geometry(sub(road, "planView"), g)
    add_profiles(road)
    sec = sub(sub(road, "lanes"), "laneSection", s="0")
    add_mark(sub(sub(sec, "center"), "lane", id="0", type="none", level="false"), None)
    right = sub(sec, "right")
    for ln in c["lanes"]:
        add_lane(right, ln["id"], ln["type"], ln["width"], None, (ln["pred"], ln["succ"]))


def outer_bounds():
    xs, ys_ = [], []
    off = RGH + WALK_RG
    for i in range(0, 2001):
        s = RING.length * i / 2000
        for t in (-off, off):
            x, y = RING.point(s, t)
            xs.append(x)
            ys_.append(y)
    return max(ys_), min(ys_), max(xs), min(xs)


def build_xodr(conns):
    root = ET.Element("OpenDRIVE")
    root.append(ET.Comment(" yongam_map: Yongam-dong (Cheongju) reference block, team MelonMusk. "
                           "Generated by make_yongam_map.py - edit the generator, not this file. "))
    north, south, east, west = outer_bounds()
    hd = sub(root, "header", revMajor="1", revMinor="4", name=MAP_NAME, version=MAP_VERSION, date=MAP_DATE,
             north=num(north), south=num(south), east=num(east), west=num(west), vendor="MelonMusk")
    geo = sub(hd, "geoReference")   # 청주 용암동 부근 (명목값, GNSS 센서용)
    geo.text = "+proj=tmerc +lat_0=36.6115 +lon_0=127.5005 +k=1 +x_0=0 +y_0=0 +datum=WGS84 +units=m +no_defs"
    cw = 1001
    for rid in sorted(LEGS):
        write_leg(root, LEGS[rid], cw)
        cw += 1 if LEGS[rid]["crosswalk"] else 0
    for c in conns:
        write_connection(root, c)
    names = {J_CENTER: "center_x", J_WEST: "west_t", J_SOUTH: "south_t", J_EAST: "east_t", J_NORTH: "north_t"}
    for jid in (J_CENTER, J_WEST, J_SOUTH, J_EAST, J_NORTH):
        j = sub(root, "junction", name=names[jid], id=jid)
        for i, c in enumerate([c for c in conns if c["junction"] == jid]):
            con = sub(j, "connection", id=i, incomingRoad=c["a"], connectingRoad=c["id"], contactPoint="start")
            for ln in c["lanes"]:
                sub(con, "laneLink", from_=ln["pred"], to=ln["id"])
    ET.indent(root, space="  ")
    return root


def map_info(conns):
    def carla_xy(p):
        return {"x": round(p[0], 3), "y": round(-p[1] + 0.0, 3)}
    centers = {J_CENTER: (0.0, 0.0), J_WEST: (-XR, 0.0), J_SOUTH: (0.0, YR), J_EAST: (XR, 0.0),
               J_NORTH: (0.0, ys(0.0, RGH))}
    return {
        "map": MAP_NAME + ".xodr",
        "frame_note": "xodr: x=동, y=북. carla: y_carla=-y. 위치는 carla.Map.get_waypoint_xodr(road, lane, s) 로 구하세요.",
        "lane_width": LANE,
        "roads": {str(r): {"name": l["name"], "length": round(l["geo"].length, 3), "lanes_each_way": l["n"],
                           "sidewalk": l["walk"], "speed_kmh": l["speed"],
                           "from_junction": l["pred"], "to_junction": l["succ"]} for r, l in LEGS.items()},
        "junctions": {str(j): {"xodr": {"x": round(p[0], 3), "y": round(p[1], 3)}, "carla": carla_xy(p)}
                      for j, p in centers.items()},
        "connecting_roads": {str(c["id"]): "%d:%d%+d -> %d%+d (%s)" % (c["junction"], c["a"], c["la"], c["b"],
                                                                       c["lb"], c["kind"]) for c in conns},
        "crosswalk_s_range_on_roads_1_to_4": list(CROSSWALK),
        "stop_line_s_on_roads_1_to_4": STOP_LINE_S,
    }


def main():
    ap = argparse.ArgumentParser(description="용암동 참조 맵 OpenDRIVE 생성")
    ap.add_argument("--out-dir", default=os.path.dirname(os.path.abspath(__file__)))
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    conns = build_connections()
    root = build_xodr(conns)
    path = os.path.join(args.out_dir, MAP_NAME + ".xodr")
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write('<?xml version="1.0" encoding="UTF-8"?>\n')
        f.write(ET.tostring(root, encoding="unicode"))
        f.write("\n")
    with open(os.path.join(args.out_dir, "map_info.json"), "w", encoding="utf-8") as f:
        json.dump(map_info(conns), f, ensure_ascii=False, indent=2)
        f.write("\n")
    print("written:", path)
    print("roads: %d + %d junction roads, junctions: 5" % (len(LEGS), len(conns)))


if __name__ == "__main__":
    main()
