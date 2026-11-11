#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
멜론머스크 비신호 십자 교차로 맵 생성기  (CARLA 0.9.15 OpenDRIVE 단독 모드용)

    python3 make_map.py                  ->  melon_intersection.xodr, scenario_points.json
    python3 make_map.py --out-dir maps   ->  출력 폴더 지정

표준 라이브러리만 사용합니다 (pip 설치 불필요). 같은 파라미터면 항상 같은 파일이 나옵니다.

좌표계
    OpenDRIVE : x = 동(+), y = 북(+), 교차로 중심 (0, 0), hdg = 반시계(+) 라디안
    CARLA     : x_carla = x,  y_carla = -y,  yaw_carla(도) = -hdg(도)

시나리오 (① → ④ → ⑤)
    남쪽에서 올라온 자율주행차 A 가 북쪽에서 우회전하는 수동차 B 에 양보하며 대기 →
    뒤에서 중앙선을 넘어 추월하는 오토바이 M 을 먼저 보냄 → 서쪽으로 좌회전 →
    횡단보도 8 m 앞 불법 정차 차량 P1 옆을 지남 → 직진 중 정차 승합차 P2 앞에서 어린이 C 가 튀어나옴.
"""

import argparse
import json
import math
import os
import xml.etree.ElementTree as ET

# ---------------------------------------------------------------------------
# 1. 설계 파라미터  (단위: m, km/h)
# ---------------------------------------------------------------------------
MAP_NAME = "melon_intersection"
MAP_VERSION = "1.0"
MAP_DATE = "2026-10-30"          # 재현성을 위해 고정 (실행 시각을 넣지 않음)

LANE_NS, WALK_NS, N_NS = 3.50, 2.50, 1   # 남북 도로: 편도 1차로(왕복 2), 보도 2.5 m
LANE_EW, WALK_EW, N_EW = 3.25, 3.00, 2   # 동서 도로: 편도 2차로(왕복 4), 보도 3.0 m

# 교차로 경계: 남/북 접근로는 |y| = Y0, 동/서 접근로는 |x| = X0 에서 시작한다.
# X0 = Y0 - LANE_EW 로 두면 우회전 연결로가 반지름 X0 인 1/4 원이 되고
# 연석 회전반경은 약 X0 - 차로폭 = 5.8 m (도시부 소로 수준)가 된다.
Y0 = 12.50
X0 = Y0 - LANE_EW                # 9.25

LEG_LEN = {"S": 120.0, "E": 80.0, "N": 100.0, "W": 150.0}
SPEED = {"S": 30, "N": 30, "E": 50, "W": 50}     # 안전속도 5030 (이면도로 30, 4차로 50)

CROSSWALK = (1.0, 5.0)    # 횡단보도: 각 접근로 시작점(교차로 경계)에서 s = 1 ~ 5 m, 폭 4 m
STOP_LINE_S = 6.0         # 정지선: 횡단보도 1 m 앞 (시나리오 스크립트 참고용, 맵에는 그리지 않음)

JUNCTION_ID = 900         # CARLA 는 도로 id 와 같은 번호를 교차로로 인식하지 못하므로 겹치지 않게 둔다
CONN_ID0 = 101            # 교차로 안 연결로 id 시작 번호
CROSSWALK_ID0 = 1001

# 접근로: 기준선은 교차로 경계에서 바깥쪽을 향한다.
#   - 음수 차로(-1, -2 …) = 기준선 오른쪽 = 교차로에서 나가는 차로
#   - 양수 차로(+1, +2 …) = 기준선 왼쪽   = 교차로로 들어오는 차로
#   - 가장 바깥 차로 = 보도
LEGS = {
    "S": dict(id=1, x=0.0, y=-Y0, hdg=-math.pi / 2, n=N_NS, w=LANE_NS, walk=WALK_NS, name="south_approach"),
    "E": dict(id=2, x=X0, y=0.0, hdg=0.0, n=N_EW, w=LANE_EW, walk=WALK_EW, name="east_approach"),
    "N": dict(id=3, x=0.0, y=Y0, hdg=math.pi / 2, n=N_NS, w=LANE_NS, walk=WALK_NS, name="north_approach"),
    "W": dict(id=4, x=-X0, y=0.0, hdg=math.pi, n=N_EW, w=LANE_EW, walk=WALK_EW, name="west_approach"),
}
for _k, _leg in LEGS.items():
    _leg["length"] = LEG_LEN[_k]
    _leg["speed"] = SPEED[_k]

# 교차로 통행 경로: (진입 접근로, 진입 차로(+), 진출 접근로, 진출 차로(-), 종류)
#   'right' 연결로에는 모서리 보도도 함께 만든다.
MOVES = [
    ("S", 1, "N", 1, "through"),     # M: 추월 후 직진할 때
    ("S", 1, "W", 1, "left"),        # A: 좌회전 -> 서쪽 1차로
    ("S", 1, "E", 2, "right"),
    ("S", 1, "E", 1, "right_wide"),
    ("N", 1, "S", 1, "through"),
    ("N", 1, "E", 1, "left"),
    ("N", 1, "W", 2, "right"),       # B: 우회전 -> 서쪽 2차로
    ("N", 1, "W", 1, "right_wide"),  # B: P1 때문에 1차로로 크게 우회전하는 경우
    ("E", 1, "W", 1, "through"),
    ("E", 2, "W", 2, "through"),
    ("E", 1, "S", 1, "left"),
    ("E", 2, "N", 1, "right"),
    ("W", 1, "E", 1, "through"),
    ("W", 2, "E", 2, "through"),
    ("W", 1, "N", 1, "left"),
    ("W", 2, "S", 1, "right"),
]

# 시나리오 배치 (서쪽 접근로 s 는 교차로 경계에서 서쪽으로 잰 거리)
P1_LEN, P2_LEN = 4.8, 5.9          # 승용차 / 승합차(예: vehicle.mercedes.sprinter) 길이
P1_REAR_S = CROSSWALK[1] + 8.0     # 횡단보도 끝에서 8 m (도로교통법 32조 6호: 10 m 이내 정차 금지)
P2_REAR_S = 48.0                   # P1 앞범퍼에서 약 30 m
PARK_T = -5.25                     # 바깥 차로(-2) 안에서 연석 쪽으로 붙인 정차 위치 (연석 t = -6.5)
CHILD_GAP = 0.65                   # P2 앞범퍼와 어린이 사이 간격
CHILD_T = -6.90                    # 보도 위, 연석에서 0.4 m


# ---------------------------------------------------------------------------
# 2. 기하 계산
# ---------------------------------------------------------------------------
def wrap(a):
    """각도를 (-pi, pi] 로."""
    a = math.fmod(a + math.pi, 2.0 * math.pi)
    if a <= 0.0:
        a += 2.0 * math.pi
    return a - math.pi


def leg_point(leg, s, t):
    """접근로 기준선의 (s, t) -> 월드 (x, y). t 는 기준선 진행방향 왼쪽이 +."""
    g = LEGS[leg]
    c, sn = math.cos(g["hdg"]), math.sin(g["hdg"])
    return g["x"] + s * c - t * sn, g["y"] + s * sn + t * c


def lane_center_t(leg, lane):
    """접근로 차로 중심의 t."""
    g = LEGS[leg]
    k = abs(lane)
    if k <= g["n"]:
        t = (k - 0.5) * g["w"]
    else:
        t = g["n"] * g["w"] + g["walk"] / 2.0
    return t if lane > 0 else -t


def advance(x, y, h, kind, length, k):
    """선/원호를 따라 length 만큼 이동."""
    if kind == "line":
        return x + length * math.cos(h), y + length * math.sin(h), h
    h1 = h + k * length
    return (x + (math.sin(h1) - math.sin(h)) / k,
            y - (math.cos(h1) - math.cos(h)) / k,
            h1)


def fit_path(p0, h0, p1, h1):
    """(p0, h0) -> (p1, h1) 을 직선-원호-직선으로 잇는다. 원호 반지름은 들어갈 수 있는 최대값."""
    dh = wrap(h1 - h0)
    rx, ry = p1[0] - p0[0], p1[1] - p0[1]
    if abs(dh) < 1e-12:
        cross = math.cos(h0) * ry - math.sin(h0) * rx
        if abs(cross) > 1e-9:
            raise ValueError("직진 연결로의 시작/끝이 같은 직선 위에 있지 않습니다")
        return [("line", math.hypot(rx, ry), 0.0)]
    d0 = (math.cos(h0), math.sin(h0))
    d1 = (math.cos(h1), math.sin(h1))
    det = d0[0] * d1[1] - d0[1] * d1[0]
    a = (rx * d1[1] - ry * d1[0]) / det     # p0 에서 두 접선의 교점까지
    b = (d0[0] * ry - d0[1] * rx) / det     # 교점에서 p1 까지
    if a < 0 or b < 0:
        raise ValueError("연결로 기하를 만들 수 없습니다 (접선 교점이 경로 밖)")
    tan_half = math.tan(abs(dh) / 2.0)
    radius = min(a, b) / tan_half
    tangent = radius * tan_half
    segs = []
    if a - tangent > 1e-9:
        segs.append(("line", a - tangent, 0.0))
    segs.append(("arc", radius * abs(dh), math.copysign(1.0 / radius, dh)))
    if b - tangent > 1e-9:
        segs.append(("line", b - tangent, 0.0))
    # 끝점 검증
    x, y, h = p0[0], p0[1], h0
    for kind, length, k in segs:
        x, y, h = advance(x, y, h, kind, length, k)
    if math.hypot(x - p1[0], y - p1[1]) > 1e-9 or abs(wrap(h - h1)) > 1e-9:
        raise ValueError("연결로 끝점이 목표 차로와 맞지 않습니다")
    return segs


def blend(w0, w1, length):
    """폭을 w0 -> w1 로 부드럽게 바꾸는 3차 다항식 (양 끝 기울기 0)."""
    dw = w1 - w0
    return (w0, 0.0, 3.0 * dw / length ** 2, -2.0 * dw / length ** 3)


def num(v):
    if abs(v) < 1e-12:
        v = 0.0
    return format(v, ".12g")


# ---------------------------------------------------------------------------
# 3. 연결로(교차로 안 도로) 구성
# ---------------------------------------------------------------------------
def build_connections():
    conns = []
    for i, (lin, kin, lout, kout, kind) in enumerate(MOVES):
        gi, go = LEGS[lin], LEGS[lout]
        # 기준선 = 진행 차로의 왼쪽 경계 (운전자 기준)
        p0 = leg_point(lin, 0.0, (kin - 1) * gi["w"])
        h0 = wrap(gi["hdg"] + math.pi)
        p1 = leg_point(lout, 0.0, -(kout - 1) * go["w"])
        h1 = go["hdg"]
        segs = fit_path(p0, h0, p1, h1)
        length = sum(sg[1] for sg in segs)
        lanes = [dict(id=-1, type="driving", width=blend(gi["w"], go["w"], length),
                      pred=kin, succ=-kout)]
        if kind == "right":
            lanes.append(dict(id=-2, type="sidewalk", width=blend(gi["walk"], go["walk"], length),
                              pred=gi["n"] + 1, succ=-(go["n"] + 1)))
        conns.append(dict(
            id=CONN_ID0 + i, kind=kind, lin=lin, kin=kin, lout=lout, kout=kout,
            name="conn_%s%+d_to_%s%+d_%s" % (lin, kin, lout, -kout, kind),
            p0=p0, h0=h0, segs=segs, length=length, lanes=lanes,
            speed=min(gi["speed"], go["speed"]),
        ))
    return conns


def conn_id(conns, lin, kin, lout, kout):
    for c in conns:
        if (c["lin"], c["kin"], c["lout"], c["kout"]) == (lin, kin, lout, kout):
            return c["id"]
    raise KeyError((lin, kin, lout, kout))


# ---------------------------------------------------------------------------
# 4. OpenDRIVE XML 작성
# ---------------------------------------------------------------------------
def sub(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {k.rstrip("_"): str(v) for k, v in attrs.items()})


def add_geometry(plan, x, y, h, segs):
    s = 0.0
    for kind, length, k in segs:
        g = sub(plan, "geometry", s=num(s), x=num(x), y=num(y), hdg=num(h), length=num(length))
        if kind == "line":
            sub(g, "line")
        else:
            sub(g, "arc", curvature=num(k))
        x, y, h = advance(x, y, h, kind, length, k)
        s += length


def add_lane(parent, lane_id, lane_type, width, mark=None, link=None):
    ln = sub(parent, "lane", id=lane_id, type=lane_type, level="false")
    if link is not None:
        lk = sub(ln, "link")
        sub(lk, "predecessor", id=link[0])
        sub(lk, "successor", id=link[1])
    a, b, c, d = width
    sub(ln, "width", sOffset="0", a=num(a), b=num(b), c=num(c), d=num(d))
    add_mark(ln, mark)
    return ln


def add_mark(lane_el, mark):
    if mark is None:
        sub(lane_el, "roadMark", sOffset="0", type="none", weight="standard", color="standard",
            material="standard", width="0", laneChange="none", height="0")
        return
    mtype, color = mark
    sub(lane_el, "roadMark", sOffset="0", type=mtype, weight="standard", color=color,
        material="standard", width="0.15",
        laneChange="both" if mtype == "broken" else "none", height="0.02")


def add_road_common(road, speed):
    t = sub(road, "type", s="0", type="town")
    sub(t, "speed", max=str(int(speed)), unit="km/h")


def add_flat_profile(road):
    ep = sub(road, "elevationProfile")
    sub(ep, "elevation", s="0", a="0", b="0", c="0", d="0")
    sub(road, "lateralProfile")


def write_leg(root, key, cw_id):
    g = LEGS[key]
    road = sub(root, "road", name=g["name"], length=num(g["length"]), id=g["id"], junction="-1")
    lk = sub(road, "link")
    sub(lk, "predecessor", elementType="junction", elementId=JUNCTION_ID)
    add_road_common(road, g["speed"])
    plan = sub(road, "planView")
    add_geometry(plan, g["x"], g["y"], g["hdg"], [("line", g["length"], 0.0)])
    add_flat_profile(road)

    lanes = sub(road, "lanes")
    sec = sub(lanes, "laneSection", s="0")
    n, w, walk = g["n"], g["w"], g["walk"]
    left = sub(sec, "left")
    add_lane(left, n + 1, "sidewalk", (walk, 0, 0, 0))
    for k in range(n, 0, -1):
        add_lane(left, k, "driving", (w, 0, 0, 0), ("broken", "white") if k < n else ("solid", "white"))
    center = sub(sec, "center")
    cl = sub(center, "lane", id="0", type="none", level="false")
    add_mark(cl, ("solid solid", "yellow"))
    right = sub(sec, "right")
    for k in range(1, n + 1):
        add_lane(right, -k, "driving", (w, 0, 0, 0), ("broken", "white") if k < n else ("solid", "white"))
    add_lane(right, -(n + 1), "sidewalk", (walk, 0, 0, 0))

    # 횡단보도: CARLA 관례대로 u 축을 도로 가로 방향(hdg = pi/2)으로, 외곽선은 닫힌 다각형(첫 점 반복)
    objs = sub(road, "objects")
    half = n * w
    s_c = (CROSSWALK[0] + CROSSWALK[1]) / 2.0
    wcw = CROSSWALK[1] - CROSSWALK[0]
    ob = sub(objs, "object", type="crosswalk", name="crosswalk", id=cw_id, s=num(s_c), t="0",
             zOffset="0", validLength="0", orientation="none", length=num(2 * half), width=num(wcw),
             height="0", hdg=num(math.pi / 2), pitch="0", roll="0")
    ol = sub(ob, "outline")
    for u, v in [(-half, -wcw / 2), (half, -wcw / 2), (half, wcw / 2), (-half, wcw / 2), (-half, -wcw / 2)]:
        sub(ol, "cornerLocal", u=num(u), v=num(v), z="0", height="0")


def write_connection(root, c):
    road = sub(root, "road", name=c["name"], length=num(c["length"]), id=c["id"], junction=JUNCTION_ID)
    lk = sub(road, "link")
    sub(lk, "predecessor", elementType="road", elementId=LEGS[c["lin"]]["id"], contactPoint="start")
    sub(lk, "successor", elementType="road", elementId=LEGS[c["lout"]]["id"], contactPoint="start")
    add_road_common(road, c["speed"])
    plan = sub(road, "planView")
    add_geometry(plan, c["p0"][0], c["p0"][1], c["h0"], c["segs"])
    add_flat_profile(road)
    lanes = sub(road, "lanes")
    sec = sub(lanes, "laneSection", s="0")
    center = sub(sec, "center")
    cl = sub(center, "lane", id="0", type="none", level="false")
    add_mark(cl, None)
    right = sub(sec, "right")
    for ln in c["lanes"]:
        add_lane(right, ln["id"], ln["type"], ln["width"], None, (ln["pred"], ln["succ"]))


def bounds(conns):
    xs, ys = [], []
    for key, g in LEGS.items():
        edge = g["n"] * g["w"] + g["walk"]
        for s in (0.0, g["length"]):
            for t in (-edge, edge):
                x, y = leg_point(key, s, t)
                xs.append(x)
                ys.append(y)
    return max(ys), min(ys), max(xs), min(xs)


def build_xodr(conns):
    root = ET.Element("OpenDRIVE")
    root.append(ET.Comment(
        " melon_intersection: unsignalized 4-way intersection for team MelonMusk (CBNU). "
        "Generated by make_map.py - edit the generator, not this file. "))
    north, south, east, west = bounds(conns)
    hd = sub(root, "header", revMajor="1", revMinor="4", name=MAP_NAME, version=MAP_VERSION,
             date=MAP_DATE, north=num(north), south=num(south), east=num(east), west=num(west),
             vendor="MelonMusk")
    # GNSS 용 기준점 (충북대 부근, 명목값)
    geo = sub(hd, "geoReference")
    geo.text = ("+proj=tmerc +lat_0=36.6283 +lon_0=127.4562 +k=1 +x_0=0 +y_0=0 "
                "+datum=WGS84 +units=m +no_defs")
    for i, key in enumerate(["S", "E", "N", "W"]):
        write_leg(root, key, CROSSWALK_ID0 + i)
    for c in conns:
        write_connection(root, c)

    junc = sub(root, "junction", name="melon_unsignalized_x", id=JUNCTION_ID)
    for i, c in enumerate(conns):
        con = sub(junc, "connection", id=i, incomingRoad=LEGS[c["lin"]]["id"],
                  connectingRoad=c["id"], contactPoint="start")
        for ln in c["lanes"]:
            sub(con, "laneLink", from_=ln["pred"], to=ln["id"])
    ET.indent(root, space="  ")
    return ET.ElementTree(root)


# ---------------------------------------------------------------------------
# 5. 시나리오 기준점 (scenario_points.json)
# ---------------------------------------------------------------------------
def point_record(desc, leg, lane, s, t=None, heading=None, kind="vehicle"):
    g = LEGS[leg]
    if t is None:
        t = lane_center_t(leg, lane)
    x, y = leg_point(leg, s, t)
    if heading is None:   # 차로 진행 방향
        heading = g["hdg"] if lane < 0 else wrap(g["hdg"] + math.pi)
    z = 0.3 if kind == "vehicle" else 1.0
    yaw = -math.degrees(heading)
    yaw = (yaw + 180.0) % 360.0 - 180.0
    return {
        "desc": desc,
        "road_id": g["id"], "lane_id": lane, "s": round(s, 3), "t": round(t, 3),
        "xodr": {"x": round(x, 3), "y": round(y, 3), "hdg_deg": round(math.degrees(heading), 2)},
        "carla": {"x": round(x, 3), "y": round(-y + 0.0, 3), "z": z, "yaw": round(yaw, 2)},
    }


def build_points(conns):
    w = LEGS["W"]
    p1_s = P1_REAR_S + P1_LEN / 2.0
    p2_s = P2_REAR_S + P2_LEN / 2.0
    child_s = P2_REAR_S + P2_LEN + CHILD_GAP
    a_lane_t = lane_center_t("W", -1)
    toward_road = wrap(w["hdg"] + math.pi / 2)   # 북쪽 보도에서 도로 쪽(남쪽)
    pts = {
        "A_spawn": point_record("자율주행차 A 출발 (남쪽 접근로, 북쪽으로 진행 후 서쪽 좌회전)", "S", 1, 60.0),
        "A_stop_line": point_record("A 대기 위치 = 정지선 (앞범퍼 기준)", "S", 1, STOP_LINE_S),
        "M_spawn": point_record("추월 오토바이 M 출발 (A 뒤 20 m)", "S", 1, 80.0),
        "M_overtake_start": point_record("M 중앙선 침범 시작 지점 (반대 차로)", "S", -1, 35.0,
                                         heading=wrap(LEGS["S"]["hdg"] + math.pi)),
        "M_overtake_end": point_record("M 이 반대 차로로 교차로에 들어가는 지점", "S", -1, 2.0,
                                       heading=wrap(LEGS["S"]["hdg"] + math.pi)),
        "M_exit_through": point_record("M 직진 출구 (북쪽)", "N", -1, 30.0),
        "M_exit_left": point_record("M 좌회전 출구 (서쪽 1차로)", "W", -1, 30.0),
        "B_spawn": point_record("수동 운전차 B 출발 (북쪽 접근로, 남쪽으로 진행 후 우회전)", "N", 1, 50.0),
        "B_stop_line": point_record("B 정지선 (앞범퍼 기준)", "N", 1, STOP_LINE_S),
        "B_exit": point_record("B 출구 (P1 때문에 서쪽 1차로로 진입하는 경우)", "W", -1, 100.0),
        "P1": point_record("④ 불법 정차 차량 P1 중심 (서쪽 2차로, 횡단보도 8 m 앞)", "W", -2, p1_s, PARK_T),
        "P2": point_record("⑤ 정차 승합차 P2 중심 (서쪽 2차로, P1 에서 약 30 m)", "W", -2, p2_s, PARK_T),
        "child": point_record("⑤ 어린이 C 대기 위치 (북쪽 보도, P2 앞범퍼 바로 앞)", "W", -3, child_s,
                              CHILD_T, heading=toward_road, kind="walker"),
        "conflict_point": point_record("어린이 경로와 A 경로(서쪽 1차로 중심)가 만나는 점", "W", -1, child_s,
                                       a_lane_t, kind="walker"),
        "A_goal": point_record("A 목표 지점 (서쪽 1차로)", "W", -1, 120.0),
    }
    # 어린이가 A 차체 오른쪽 끝(차폭 1.9 m 가정)까지 가야 하는 거리
    child_to_path = abs(CHILD_T - (a_lane_t - 0.95))
    return {
        "map": MAP_NAME + ".xodr",
        "frame_note": "xodr: x=동, y=북, hdg 반시계. carla: y_carla=-y, yaw=-hdg(도). "
                      "road/lane/s 로 carla.Map.get_waypoint_xodr(road_id, lane_id, s) 호출 가능.",
        "roads": {
            "south": LEGS["S"]["id"], "east": LEGS["E"]["id"],
            "north": LEGS["N"]["id"], "west": LEGS["W"]["id"],
            "junction": JUNCTION_ID,
            "A_left_turn": conn_id(conns, "S", 1, "W", 1),
            "B_right_turn": conn_id(conns, "N", 1, "W", 2),
            "B_right_turn_wide": conn_id(conns, "N", 1, "W", 1),
            "M_through": conn_id(conns, "S", 1, "N", 1),
        },
        "crosswalk_s_range": list(CROSSWALK),
        "stop_line_s": STOP_LINE_S,
        "points": pts,
        "child_trigger": {
            "note": "A 앞범퍼가 conflict_point 에 닿기 TTC 초 전에 어린이 출발. TTC = 이동거리 / 어린이 속도",
            "child_distance_to_A_path_m": round(child_to_path, 2),
            "examples": [
                {"child_speed_mps": v, "ttc_s": round(child_to_path / v, 2),
                 "A_30kmh_trigger_s_on_west_road": round(child_s - (30 / 3.6) * child_to_path / v, 1)}
                for v in (1.4, 2.0, 2.5)
            ],
        },
    }


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="멜론머스크 비신호 교차로 OpenDRIVE 맵 생성")
    ap.add_argument("--out-dir", default=os.path.dirname(os.path.abspath(__file__)))
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)

    conns = build_connections()
    tree = build_xodr(conns)
    xodr_path = os.path.join(args.out_dir, MAP_NAME + ".xodr")
    with open(xodr_path, "w", encoding="utf-8", newline="\n") as f:
        f.write('<?xml version="1.0" encoding="UTF-8"?>\n')
        f.write(ET.tostring(tree.getroot(), encoding="unicode"))
        f.write("\n")

    pts_path = os.path.join(args.out_dir, "scenario_points.json")
    with open(pts_path, "w", encoding="utf-8") as f:
        json.dump(build_points(conns), f, ensure_ascii=False, indent=2)
        f.write("\n")

    print("written:", xodr_path)
    print("written:", pts_path)
    print("roads: %d legs + %d junction roads, junction id %d"
          % (len(LEGS), len(conns), JUNCTION_ID))


if __name__ == "__main__":
    main()
