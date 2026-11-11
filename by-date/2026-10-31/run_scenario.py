#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
용암동 맵 시나리오 실행기  (CARLA 0.9.15, 파이썬 에이전트) - 판단 과정 시각화판

시나리오
  ① 남쪽에서 온 자율차 A 가 정지선에서 맞은편 차 B 에 양보
     B 는 서쪽 도로로 들어감 (B 기준 우회전). 1차로/2차로는 실행마다 랜덤 (--seed 로 재현)
     2차로로 들어가면 불법 정차 P1 을 피해 1차로로 끼어듦
     A 뒤를 따라오던 오토바이 M 이, A 가 좌회전을 시작하면 중앙선을 넘어 왼쪽으로 추월하며
     A 앞을 가로질러 직진 -> A 는 교차로 안에서 멈춰 M 을 먼저 보낸 뒤 좌회전을 마침
  ④ 서쪽 도로 2차로의 불법 정차 P1 옆을 지나감
  ⑤ 정차 승합차 P2 앞에서 어린이가 튀어나옴

실행 (먼저 python load_map.py 로 맵을 불러온 상태여야 함)
  python run_scenario.py                    우리 방법 (교차로 양보 + 가림 구간 감속 + 비상제동)
  python run_scenario.py --mode baseline    비교 기준 (경로 추종 + 비상제동)
  python run_scenario.py --no-yield         ablation: 양보만 끔
  python run_scenario.py --no-slowdown      ablation: 감속만 끔
  python run_scenario.py --b-lane 2         B 를 2차로로 고정 (random / 1 / 2)
  python run_scenario.py --cruise 45 --child-speed 2.5   더 빠른 A, 뛰어나오는 어린이
  python run_scenario.py --runs 10 --speed 0 --no-hud    반복 실험: 화면 없이 최대 속도
  python run_scenario.py --record frames    판단 화면을 그림으로 저장 (발표 영상용)
  python run_scenario.py --weather dim --cam-gamma 2.0   화면이 너무 밝을 때

판단 화면 키
  SPACE 일시정지/재생   ←/→ 느리게/빠르게   N 한 칸씩(일시정지 중)
  Z/X 지도 확대/축소     [ ] 카메라 어둡게/밝게   C 자동 대비   H 가려진 물체   ESC 끝내기

결과: results/summary.csv (실행마다 한 줄), results/<모드>_runNN.csv (0.05 초마다 기록)

인지는 CARLA 가 아는 실제 위치를 쓰되, 다른 차에 가려진 물체는 보이지 않게 처리합니다
(나중에 LiDAR 인지 모듈을 만들면 EgoBrain.perceive() 만 바꾸면 됨).
"""
import argparse
import collections
import csv
import itertools
import math
import os
import queue
import random
import sys
import time
import xml.etree.ElementTree as ET

import carla

sys.path.append(os.path.expanduser("~/carla/PythonAPI/carla"))
from agents.navigation.basic_agent import BasicAgent   # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
pg = None   # pygame: 판단 화면을 켤 때만 불러옴
np = None   # numpy

# ---------------------------------------------------------------------------
# 시나리오 배치 (도로 번호, 차로, s, 차로 중심에서 오른쪽(+)으로 옮길 거리)
#   도로 1 = 남쪽 접근로, 3 = 북쪽, 4 = 서쪽. 가운데 교차로에서 바깥쪽으로 s 가 늘어남 (map_info.json)
# ---------------------------------------------------------------------------
APPROACH = (1, 1)                    # A 가 교차로로 들어가는 차로
A_START = (1, 1, 30.0, 0.0)          # 자율차 A: 남쪽 접근로 북행, 교차로 30 m 전
M_START = (1, 1, 44.0, 0.0)          # 오토바이 M: A 뒤 14 m
B_START = (3, 1, 30.0, 0.0)          # 맞은편 차 B: 북쪽 접근로 남행 -> 서쪽 도로로 (A 와 비슷한 때 교차로 도착)
A_GOAL = (4, -1, 85.0)               # A 목적지: 서쪽 도로 1차로
B_END_S = 100.0                      # B 가 멈추는 곳: 서쪽 도로 1차로
P1_POS = (4, -2, 15.4, 0.45)         # 불법 정차 P1: 서쪽 도로 2차로, 횡단보도 끝에서 8 m, 연석 쪽
P2_POS = (4, -2, 50.95, 0.45)        # 정차 승합차 P2
CHILD_POS = (4, -3, 54.55, -1.1)     # 어린이: 북쪽 보도, P2 앞범퍼 바로 앞 (차도 쪽으로 1.1 m)
STOP_LINE_S = 6.0                    # 정지선 위치 (교차로에서 6 m)
JUNCTION_CENTER = (0.0, 0.0)

CRUISE_KMH = 30.0                    # A 순항 속도
SLOW_KMH = 20.0                      # 정차 차량 옆 감속 속도 (우리 방법)
M_KMH = 40.0                         # 오토바이 추월 속도
M_FOLLOW_KMH = 30.0                  # 오토바이가 A 뒤를 따라올 때 속도
B_KMH = 25.0                         # B 접근 속도
B_TURN_KMH = 15.0                    # B 교차로 안 속도
B_EXIT_KMH = 35.0                    # B 서쪽 도로 속도

SENSE_R = 60.0                       # 인지 거리 (m)
WATCH_R = 45.0                       # 교차로 감시 반경: 이 안에서 다가오는 차가 있으면 양보
BUSY_R = 18.0                        # 교차로 중심 이 거리 안에 차가 있으면 양보
CLEAR_TIME = 1.0                     # 교차로가 이 시간 동안 비어 있어야 출발 (s)
DECEL = 6.0                          # 정지거리 계산용 감속도 (m/s^2)
REACT = 0.3                          # 정지거리 계산용 반응 시간 (s)
AEB_MARGIN = 4.0                     # 멈춘 뒤 남길 여유 거리 (m)
A_LAT = 2.5                          # 커브에서 허용하는 횡가속도 (m/s^2) -> 반경 12 m 좌회전은 약 20 km/h
CURVE_DECEL = 2.0                    # 커브 앞에서 미리 줄이는 감속도 (m/s^2)

MODULES = {"cruise": ("순항", "Cruise"), "curve": ("커브 감속", "Curve"), "follow": ("앞차 따라가기", "Follow"),
           "occlusion": ("가림 구간 감속", "Occlusion"), "yield": ("교차로 양보", "Yield"),
           "aeb": ("비상 제동", "AEB")}
PRIORITY = {"cruise": 0, "curve": 1, "follow": 2, "occlusion": 3, "yield": 4, "aeb": 5}
STATE_OF = {"cruise": "DRIVE", "curve": "DRIVE", "follow": "FOLLOW", "occlusion": "SLOW", "yield": "YIELD",
            "aeb": "AEB"}
STATE_KO = {"DRIVE": "주행", "FOLLOW": "앞차 추종", "SLOW": "감속", "YIELD": "양보 대기",
            "AEB": "비상 제동", "GOAL": "도착"}
STATE_RGB = {"DRIVE": (70, 200, 100), "FOLLOW": (70, 200, 225), "SLOW": (95, 150, 255),
             "YIELD": (240, 200, 45), "AEB": (240, 65, 65), "GOAL": (225, 225, 225)}


# ---------------------------------------------------------------------------
# 도구
# ---------------------------------------------------------------------------
def speed(actor):
    v = actor.get_velocity()
    return math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def xodr_transform(cmap, road, lane, s, right=0.0, z=0.3):
    wp = cmap.get_waypoint_xodr(road, lane, s)
    if wp is None:
        raise RuntimeError("맵에서 도로 %d 차로 %d s=%.1f 를 찾을 수 없습니다. load_map.py 로 맵을 먼저 불러오세요."
                           % (road, lane, s))
    tf = wp.transform
    r = tf.get_right_vector()
    loc = carla.Location(x=tf.location.x + r.x * right, y=tf.location.y + r.y * right, z=tf.location.z + z)
    return carla.Transform(loc, carla.Rotation(pitch=0.0, yaw=tf.rotation.yaw, roll=0.0))


def lane_xy(cmap, road, lane, s):
    wp = cmap.get_waypoint_xodr(road, lane, float(s))
    if wp is None:
        raise RuntimeError("도로 %d 차로 %d s=%.1f 없음" % (road, lane, s))
    return wp.transform.location.x, wp.transform.location.y


def stop_line_points(cmap):
    wp = cmap.get_waypoint_xodr(APPROACH[0], APPROACH[1], STOP_LINE_S + 0.2)
    l, r, hw = wp.transform.location, wp.transform.get_right_vector(), wp.lane_width / 2.0
    return (l.x - r.x * hw, l.y - r.y * hw, l.z), (l.x + r.x * hw, l.y + r.y * hw, l.z)


def bbox_center(actor):
    """바운딩 박스 중심 (x, y, z) 와 방향(rad)."""
    tf = actor.get_transform()
    bb = actor.bounding_box
    yaw = math.radians(tf.rotation.yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    cx = tf.location.x + bb.location.x * c - bb.location.y * s
    cy = tf.location.y + bb.location.x * s + bb.location.y * c
    return cx, cy, tf.location.z + bb.location.z, yaw


def footprint(actor):
    """바닥 사각형 꼭짓점 4개 (월드 2D)."""
    cx, cy, _, yaw = bbox_center(actor)
    c, s = math.cos(yaw), math.sin(yaw)
    ex, ey = actor.bounding_box.extent.x, actor.bounding_box.extent.y
    return [(cx + dx * c - dy * s, cy + dx * s + dy * c) for dx, dy in ((ex, ey), (-ex, ey), (-ex, -ey), (ex, -ey))]


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def segment_hits_box(p, q, box):
    for i in range(4):
        a, b = box[i], box[(i + 1) % 4]
        if _cross(a, b, p) * _cross(a, b, q) < 0 and _cross(p, q, a) * _cross(p, q, b) < 0:
            return True
    return False


def _seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    u = 0.0 if l2 < 1e-9 else clamp(((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2, 0.0, 1.0)
    return math.hypot(p[0] - a[0] - u * dx, p[1] - a[1] - u * dy)


def _inside(p, poly):
    signs = [_cross(poly[i], poly[(i + 1) % 4], p) for i in range(4)]
    return all(c >= 0 for c in signs) or all(c <= 0 for c in signs)


def footprint_gap(a, b):
    """두 물체 바닥 사각형 사이의 최소 간격 (닿으면 0)."""
    pa, pb = footprint(a), footprint(b)
    if any(_inside(p, pb) for p in pa) or any(_inside(p, pa) for p in pb):
        return 0.0
    for i in range(4):
        if segment_hits_box(pa[i], pa[(i + 1) % 4], pb):
            return 0.0
    return min(min(_seg_dist(p, q[j], q[(j + 1) % 4]) for p in r for j in range(4)) for r, q in ((pa, pb), (pb, pa)))


def seg_params(p, q, r, s):
    """선분 pq 와 rs 가 만나면 (pq 위 비율, rs 위 비율), 아니면 None."""
    d1x, d1y, d2x, d2y = q[0] - p[0], q[1] - p[1], s[0] - r[0], s[1] - r[1]
    den = d1x * d2y - d1y * d2x
    if abs(den) < 1e-9:
        return None
    rx, ry = r[0] - p[0], r[1] - p[1]
    u = (rx * d2y - ry * d2x) / den
    w = (rx * d1y - ry * d1x) / den
    return (u, w) if 0.0 <= u <= 1.0 and 0.0 <= w <= 1.0 else None


def path_project(pt, path):
    """점을 경로(폴리라인)에 투영 -> (수직 거리, 경로를 따라간 거리, 경로 시작보다 뒤인지, 부호 있는 거리, 접선)."""
    best, acc = None, 0.0
    for i, (a, b) in enumerate(zip(path, path[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        seg = math.hypot(dx, dy)
        if seg < 1e-6:
            continue
        raw = ((pt[0] - a[0]) * dx + (pt[1] - a[1]) * dy) / (seg * seg)
        u = clamp(raw, 0.0, 1.0)
        px, py = a[0] + u * dx, a[1] + u * dy
        d = math.hypot(pt[0] - px, pt[1] - py)
        if best is None or d < best[0]:
            tx, ty = dx / seg, dy / seg
            signed = (pt[0] - px) * (-ty) + (pt[1] - py) * tx
            best = (d, acc + u * seg, i == 0 and raw < 0.0, signed, (tx, ty))
        acc += seg
    return best if best is not None else (1e9, 0.0, True, 0.0, (1.0, 0.0))


def point_along(path, dist):
    """경로를 따라 dist 만큼 간 점과 그곳의 접선."""
    acc = 0.0
    last = None
    for a, b in zip(path, path[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg < 1e-6:
            continue
        tx, ty = (b[0] - a[0]) / seg, (b[1] - a[1]) / seg
        if acc + seg >= dist:
            u = max(0.0, dist - acc)
            return a[0] + tx * u, a[1] + ty * u, tx, ty
        acc += seg
        last = (b[0], b[1], tx, ty)
    return last


def is_yongam(cmap):
    wp = cmap.get_waypoint_xodr(A_START[0], A_START[1], A_START[2])
    if wp is None:
        return False
    loc = wp.transform.location
    return abs(loc.x - 1.65) < 0.6 and abs(loc.y - 43.6) < 0.6


# ---------------------------------------------------------------------------
# B, M: 정해진 경로 (x, y, 목표속도 km/h) 를 따라가는 운전자
# ---------------------------------------------------------------------------
class PathFollower:
    """정해진 경로를 따라가는 운전자. 앞차는 따라가고 앞의 사람은 피하지만,
    옆에서 끼어드는 자율차 A 에게 양보하지는 않음 (시나리오 상대역)."""

    def __init__(self, vehicle, points, no_yield_to=None, wheelbase=None):
        self.v, self.pts, self.i = vehicle, points, 0
        self.no_yield_to = no_yield_to
        self.half_w = vehicle.bounding_box.extent.y
        self.half_len = vehicle.bounding_box.extent.x
        self.wb = wheelbase or 1.15 * vehicle.bounding_box.extent.x
        try:
            self.max_steer = math.radians(vehicle.get_physics_control().wheels[0].max_steer_angle)
        except Exception:
            self.max_steer = 0.0
        if self.max_steer <= 0.0:
            self.max_steer = math.radians(70.0)
        self.blocked_by = None
        self.finished = False

    def set_path(self, points):
        self.pts, self.i, self.finished = points, 0, False

    def _lead(self, others, loc, spd):
        """앞쪽 경로 위의 가장 가까운 차나 사람 -> (물체, 거리) 또는 None."""
        rng = max(12.0, 6.0 + 2.0 * spd)
        ahead, acc, j = [(loc.x, loc.y)], 0.0, self.i
        while j < len(self.pts) and acc < rng + 3.0:
            p = self.pts[j]
            acc += math.hypot(p[0] - ahead[-1][0], p[1] - ahead[-1][1])
            ahead.append((p[0], p[1]))
            j += 1
        if len(ahead) < 2:
            return None
        my_yaw = self.v.get_transform().rotation.yaw
        best = None
        for a in others:
            if a.id == self.v.id:
                continue
            if a.id == self.no_yield_to:                 # A 는 같은 방향으로 앞에 있을 때만 (추돌 방지)
                dyaw = (a.get_transform().rotation.yaw - my_yaw + 180.0) % 360.0 - 180.0
                if abs(dyaw) > 45.0:
                    continue
            l = a.get_location()
            lat, along, behind, _, _ = path_project((l.x, l.y), ahead)
            if behind or along > rng:
                continue
            if lat < self.half_w + a.bounding_box.extent.y + 0.3 and (best is None or along < best[1]):
                best = (a, along)
        return best

    def step(self, others):
        tf = self.v.get_transform()
        loc = tf.location
        spd = speed(self.v)
        last = self.pts[-1]
        if self.i >= len(self.pts) - 1 and math.hypot(loc.x - last[0], loc.y - last[1]) < 3.0:
            self.finished = True
        if self.finished:
            return carla.VehicleControl(throttle=0.0, steer=0.0, brake=1.0)
        ld = max(4.0, 0.8 * spd + 2.5)
        while self.i < len(self.pts) - 1 and math.hypot(self.pts[self.i][0] - loc.x,
                                                        self.pts[self.i][1] - loc.y) < ld:
            self.i += 1
        tx, ty = self.pts[self.i][0], self.pts[self.i][1]
        ang = math.atan2(ty - loc.y, tx - loc.x) - math.radians(tf.rotation.yaw)
        ang = math.atan2(math.sin(ang), math.cos(ang))
        dist = max(math.hypot(tx - loc.x, ty - loc.y), 1.0)
        steer = clamp(math.atan2(2.0 * self.wb * math.sin(ang), dist) / self.max_steer, -1.0, 1.0)
        target = min(p[2] for p in self.pts[self.i:self.i + 4]) / 3.6
        lead = self._lead(others, loc, spd)
        self.blocked_by = None
        if lead is not None:                             # 앞차 따라가기 / 사람 앞에서 멈춤
            a, along = lead
            gap = along - self.half_len - a.bounding_box.extent.x
            if gap < max(2.0, 1.0 + 0.4 * spd) or a.type_id.startswith("walker."):
                self.blocked_by = a
                return carla.VehicleControl(throttle=0.0, steer=steer, brake=1.0)
            target = min(target, max(0.0, speed(a) + 0.5 * (gap - (3.0 + 1.0 * spd))))
        err = target - spd
        throttle = clamp(0.35 * err + 0.25, 0.0, 0.85) if err > 0 else 0.0
        brake = clamp(-0.3 * err, 0.0, 1.0) if err < -0.8 else 0.0
        return carla.VehicleControl(throttle=throttle, steer=steer, brake=brake)


def junction_points(cmap, in_road, in_lane, out_road, out_lane, step=1.0):
    """교차로 연결로 중 (in_road, in_lane) 에서 (out_road, out_lane) 으로 가는 길의 점들."""
    start = cmap.get_waypoint_xodr(in_road, in_lane, 0.5)
    for cand in start.next(1.0):
        pts, w = [], cand
        for _ in range(300):
            pts.append((w.transform.location.x, w.transform.location.y))
            nxt = w.next(step)
            if not nxt:
                break
            w = nxt[0]
            if w.road_id == out_road and w.lane_id == out_lane:
                return pts
            if not w.is_junction:
                break
    raise RuntimeError("교차로 연결로를 찾지 못했습니다: 도로 %d/%d -> 도로 %d/%d" % (in_road, in_lane, out_road, out_lane))


def m_follow_path(cmap):
    """M 1단계: A 뒤를 따라 남쪽 접근로 1차로를 달림 (A 가 서면 뒤에 섬)."""
    return [lane_xy(cmap, 1, 1, s) + (M_FOLLOW_KMH,) for s in range(int(M_START[2]), 3, -2)]


def m_overtake_path(cmap, s_now):
    """M 2단계: 지금 위치(s_now)에서 중앙선을 넘어 반대 차로로 -> A 왼쪽으로 추월하며 교차로 직진 -> 북쪽 도로."""
    s0 = clamp(s_now - 1.0, 4.0, 40.0)
    shift = min(7.0, s0 - 1.0)
    pts = []
    for i in range(1, 6):                                            # shift m 동안 반대 차로로 넘어감
        u = i / 5.0
        w = u * u * (3.0 - 2.0 * u)
        s = s0 - shift * u
        a, b = lane_xy(cmap, 1, 1, s), lane_xy(cmap, 1, -1, s)
        pts.append((a[0] + (b[0] - a[0]) * w, a[1] + (b[1] - a[1]) * w, M_KMH))
    s = s0 - shift - 2.0
    while s > 0.5:
        pts.append(lane_xy(cmap, 1, -1, s) + (M_KMH,))
        s -= 2.0
    a, c = lane_xy(cmap, 1, -1, 0.5), lane_xy(cmap, 1, -1, 4.5)
    ux, uy = (a[0] - c[0]) / 4.0, (a[1] - c[1]) / 4.0                 # 북쪽 방향
    half = math.hypot(a[0] - JUNCTION_CENTER[0], a[1] - JUNCTION_CENTER[1])
    k = 2.0
    while k <= half:                                                 # 교차로 가운데까지는 반대 차로 줄 그대로 직진
        pts.append((a[0] + ux * k, a[1] + uy * k, M_KMH))
        k += 2.0
    m0 = (a[0] + ux * half, a[1] + uy * half)
    b = lane_xy(cmap, 3, -1, 2.0)
    for i in range(1, 7):                                            # 그다음 제 차로(북쪽 도로)로 돌아감
        u = i / 6.0
        w = u * u * (3.0 - 2.0 * u)
        y = m0[1] + (b[1] - m0[1]) * u
        x = m0[0] + (b[0] - m0[0]) * w
        pts.append((x, y, M_KMH))
    pts += [lane_xy(cmap, 3, -1, s) + (M_KMH,) for s in range(4, 62, 3)]
    return pts


def b_path(cmap, lane):
    """B: 북쪽 접근로 -> 서쪽 도로 lane 차로로 진입. 2차로면 P1 을 피해 1차로로 끼어듦."""
    s0 = int(B_START[2])
    pts = [lane_xy(cmap, 3, 1, s) + (B_KMH,) for s in range(s0, 0, -2)]
    pts += [p + (B_TURN_KMH,) for p in junction_points(cmap, 3, 1, 4, -lane)]
    mid = B_TURN_KMH + 5.0

    def v_road(s):                                                   # 서쪽 도로 속도: 끝에서 천천히 멈춤
        return 15.0 if s > B_END_S - 15.0 else B_EXIT_KMH

    if lane == 1:
        pts += [lane_xy(cmap, 4, -1, s) + (mid if s < 12 else v_road(s),) for s in range(2, int(B_END_S), 3)]
    else:
        pts += [lane_xy(cmap, 4, -2, s) + (mid,) for s in (1.5, 3.5)]
        for i in range(1, 5):                                        # s 4~12 m 에서 1차로로 옮김 (P1 뒤 범퍼 13.5 m)
            u = i / 4.0
            w = u * u * (3.0 - 2.0 * u)
            s = 4.0 + 8.0 * u
            a, b = lane_xy(cmap, 4, -2, s), lane_xy(cmap, 4, -1, s)
            pts.append((a[0] + (b[0] - a[0]) * w, a[1] + (b[1] - a[1]) * w, mid))
        pts += [lane_xy(cmap, 4, -1, s) + (v_road(s),) for s in range(15, int(B_END_S), 3)]
    pts.append(lane_xy(cmap, 4, -1, B_END_S) + (10.0,))
    return pts


# ---------------------------------------------------------------------------
# 자율차 A: 인지 -> 판단 (판단 근거를 화면에 보여주려고 모두 기록)
# ---------------------------------------------------------------------------
class EgoBrain:
    def __init__(self, cmap, ego, agent, use_yield, use_slowdown, names, parked_ids):
        self.map, self.ego, self.agent = cmap, ego, agent
        self.use_yield, self.use_slowdown = use_yield, use_slowdown
        self.names, self.parked_ids = names, parked_ids
        self.half_len = ego.bounding_box.extent.x
        self.half_w = ego.bounding_box.extent.y
        self.clear_time = 0.0                 # 교차로가 연속으로 비어 있던 시간
        self.stopped_at_line = False
        self.passed_stop_line = False
        self.wait_time = 0.0
        self.state, self.active = "DRIVE", "cruise"
        self.reason = ("출발", "start")
        self.target_kmh = CRUISE_KMH
        self.factors = [("cruise", CRUISE_KMH, ("목표 속도", "target speed"))]
        self.path, self.sensor = [], (0.0, 0.0)
        self.sight = {}                       # id -> (보임, 가린 물체 id, 인지 범위 안)
        self.seen_ids = set()
        self.busy = []                        # 교차로 감시: [(물체, 중심 거리, 다가오는지)]
        self.on_approach, self.d_stop = False, None
        self.stop_dist = 0.0
        self.aeb_id = self.slow_id = self.lead_id = None
        self.events = collections.deque(maxlen=300)
        self._last_log = {}
        self.first_aeb_t = None
        self.cross_id = self.cross_stop = None
        self.cross_margin = {}
        self.junction_wait = 0.0

    def nm(self, actor_id):
        return self.names.get(actor_id, ("?", "?"))

    def log(self, t, ko, en, key=None, gap=0.8):
        k = key or ko
        last = self._last_log.get(k)
        if last is not None and t - last < gap:
            return
        self._last_log[k] = t
        self.events.append((t, ko, en))

    # --- 인지: 실제 위치 + 가림 판정 (나중에 LiDAR 인지 결과로 바꿀 곳) -----------
    def perceive(self, others):
        tf = self.ego.get_transform()
        fwd = tf.get_forward_vector()
        sensor = (tf.location.x + fwd.x * 1.0, tf.location.y + fwd.y * 1.0)
        self.sensor = sensor
        boxes = {a.id: footprint(a) for a in others if a.type_id.startswith("vehicle.")}
        seen, sight = [], {}
        for a in others:
            loc = a.get_location()
            if math.hypot(loc.x - sensor[0], loc.y - sensor[1]) > SENSE_R:
                sight[a.id] = (False, None, False)
                continue
            targets = [(loc.x, loc.y)] + (boxes[a.id] if a.id in boxes else [])
            visible, blocker = False, None
            for p in targets:                 # 한 점이라도 가리는 것 없이 보이면 '보임'
                hit = None
                for oid, box in boxes.items():
                    if oid != a.id and segment_hits_box(sensor, p, box):
                        hit = oid
                        break
                if hit is None:
                    visible = True
                    break
                if blocker is None:
                    blocker = hit
            sight[a.id] = (visible, None if visible else blocker, True)
            if visible:
                seen.append(a)
        self.sight = sight
        return seen

    def _log_visibility(self, t, seen):
        now = {a.id for a in seen}
        for aid, (vis, blk, in_range) in self.sight.items():
            if aid in self.parked_ids:
                continue
            n = self.nm(aid)
            if aid in now and aid not in self.seen_ids:
                self.log(t, "%s 인지" % n[0], "%s detected" % n[1], key="vis%d" % aid)
            elif aid not in now and aid in self.seen_ids and in_range and blk is not None:
                b = self.nm(blk)
                self.log(t, "%s 놓침 (%s에 가려짐)" % (n[0], b[0]), "%s lost (behind %s)" % (n[1], b[1]),
                         key="vis%d" % aid)
        self.seen_ids = now

    def plan_path(self):
        loc = self.ego.get_location()
        pts = [(loc.x, loc.y)]
        for wp, _ in itertools.islice(self.agent.get_local_planner().get_plan(), 0, 40):
            pts.append((wp.transform.location.x, wp.transform.location.y))
        return pts

    @staticmethod
    def curve_limit(path):
        """경로 점 세 개로 곡률을 구해, 그 커브를 횡가속도 A_LAT 로 돌 수 있는 속도를 지금 위치 기준으로 환산."""
        best, acc = None, 0.0
        for i in range(2, len(path) - 1):
            a, b, c = path[i - 1], path[i], path[i + 1]
            ab = math.hypot(b[0] - a[0], b[1] - a[1])
            bc = math.hypot(c[0] - b[0], c[1] - b[1])
            ca = math.hypot(a[0] - c[0], a[1] - c[1])
            acc += ab
            if acc > 45.0:
                break
            if ab < 0.8 or bc < 0.8:
                continue
            k = 2.0 * abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) / (ab * bc * ca)
            if k < 1.0 / 200.0:
                continue
            v_here = math.sqrt(A_LAT / k + 2.0 * CURVE_DECEL * max(0.0, acc - 1.0))
            if best is None or v_here < best[0]:
                best = (v_here, 1.0 / k, acc)
        return None if best is None else (best[0] * 3.6, best[1], best[2])

    def crossing_conflicts(self, seen, path):
        """내 경로를 가로지를 차 -> [(물체, 내 앞범퍼~교차점, 그 차~교차점, 그 차 속도, 교차 구간 반폭)].
        그 차가 지금 방향·속도 그대로 간다고 보고 5 초 앞까지 직선으로 예측."""
        out = []
        if len(path) < 2:
            return out
        for a in seen:
            if a.id in self.parked_ids or not a.type_id.startswith("vehicle."):
                continue
            vel = a.get_velocity()
            sp = math.hypot(vel.x, vel.y)
            if sp < 1.0:
                continue
            ux, uy = vel.x / sp, vel.y / sp
            l, ext = a.get_location(), a.bounding_box.extent
            back = ext.x + 1.5                               # 차 꽁무니가 지나갈 때까지 봄
            r0 = (l.x - ux * back, l.y - uy * back)
            r1 = (l.x + ux * (sp * 5.0 + 5.0), l.y + uy * (sp * 5.0 + 5.0))
            ray_len = math.hypot(r1[0] - r0[0], r1[1] - r0[1])
            acc = 0.0
            for p, q in zip(path, path[1:]):
                seg = math.hypot(q[0] - p[0], q[1] - p[1])
                if seg < 1e-6:
                    continue
                hit = seg_params(p, q, r0, r1)
                if hit is not None:
                    tx, ty = (q[0] - p[0]) / seg, (q[1] - p[1]) / seg
                    cosang = tx * ux + ty * uy
                    if cosang > 0.87:                        # 같은 방향 (앞차) -> 따라가기가 맡음
                        break
                    sinang = math.sqrt(max(0.0, 1.0 - cosang * cosang))
                    margin = (self.half_w + ext.y + 1.0) / max(sinang, 0.4) + ext.x
                    out.append((a, acc + hit[0] * seg - self.half_len, hit[1] * ray_len - back, sp, margin))
                    break
                acc += seg
                if acc > 40.0:
                    break
        return out

    def junction_busy(self, seen):
        """정지선에서 볼 때 교차로가 바쁜지: 교차로 쪽으로 오거나 교차로 안에 있는 차.
        A 뒤에서 같은 방향으로 오는 차(뒤따르던 오토바이 등)는 정지선에서는 예상하지 않음."""
        out = []
        etf = self.ego.get_transform()
        ef, el = etf.get_forward_vector(), etf.location
        for a in seen:
            if a.id in self.parked_ids or not a.type_id.startswith("vehicle."):
                continue
            loc, vel = a.get_location(), a.get_velocity()
            behind = (loc.x - el.x) * ef.x + (loc.y - el.y) * ef.y < 0.0
            dyaw = (a.get_transform().rotation.yaw - etf.rotation.yaw + 180.0) % 360.0 - 180.0
            if behind and abs(dyaw) < 45.0:
                continue
            dx, dy = JUNCTION_CENTER[0] - loc.x, JUNCTION_CENTER[1] - loc.y
            d = math.hypot(dx, dy)
            approaching = (vel.x * dx + vel.y * dy) / max(d, 1e-3) > 0.5    # 교차로 쪽으로 0.5 m/s 넘게 다가옴
            if d < BUSY_R or (d < WATCH_R and approaching):
                out.append((a, d, approaching))
        out.sort(key=lambda x: x[1])
        return out

    # --- 판단: 모듈마다 속도 상한을 내고 가장 낮은 값을 따름 (Autoware 의 velocity factor 와 같은 방식) ---
    def step(self, t, dt, others):
        v = speed(self.ego)
        seen = self.perceive(others)
        self._log_visibility(t, seen)
        self.path = path = self.plan_path()
        tf = self.ego.get_transform()
        loc, fwd, right = tf.location, tf.get_forward_vector(), tf.get_right_vector()
        F = [("cruise", CRUISE_KMH, ("목표 속도 %.0f km/h" % CRUISE_KMH, "target %.0f km/h" % CRUISE_KMH))]
        brake = 0.0
        self.aeb_id = self.slow_id = self.lead_id = None

        # (0) 커브 감속: 회전 반경에 맞춰 미리 속도를 줄임 (모든 모드 공통의 기본 주행)
        cv = self.curve_limit(path)
        if cv is not None and cv[0] < CRUISE_KMH:
            F.append(("curve", cv[0], ("반경 %.0f m 커브, %.0f m 앞" % (cv[1], cv[2]),
                                       "curve radius %.0f m, %.0f m ahead" % (cv[1], cv[2]))))

        # (1) 교차로 양보: 비신호 교차로라 정지선에서 일단 멈추고, 교차로가 1 초 동안 비면 출발
        #     (도로교통법 26조: 좌회전 차는 직진·우회전 차에 양보. 뒤에서 추월하는 차도 기다림)
        wp = self.map.get_waypoint(loc)
        self.on_approach, self.d_stop, self.busy = False, None, []
        if (self.use_yield and not self.passed_stop_line and wp is not None
                and wp.road_id == APPROACH[0] and wp.lane_id == APPROACH[1]):
            self.on_approach = True
            d_stop = wp.s - STOP_LINE_S - self.half_len           # 앞범퍼 ~ 정지선
            self.d_stop = d_stop
            self.busy = self.junction_busy(seen)
            self.clear_time = 0.0 if self.busy else self.clear_time + dt
            if v < 0.3 and d_stop < 1.5 and not self.stopped_at_line:
                self.stopped_at_line = True
                self.log(t, "정지선에 멈춤", "stopped at the stop line", key="stopline")
            must_wait = not self.stopped_at_line or self.clear_time < CLEAR_TIME
            if must_wait and d_stop < 30.0:
                cap = 3.6 * math.sqrt(max(0.0, 2.0 * 2.0 * (d_stop - 0.5)))   # 정지선에서 멈추는 속도 곡선
                if self.busy:
                    a, d, appr = self.busy[0]
                    n = self.nm(a.id)
                    why = (("%s 교차로로 접근 중 (%.0f m)" if appr else "%s 교차로 안 (%.0f m)") % (n[0], d),
                           ("%s approaching (%.0f m)" if appr else "%s in junction (%.0f m)") % (n[1], d))
                elif not self.stopped_at_line:
                    why = ("비신호 교차로: 정지선에서 일단 멈춤 (%.0f m)" % max(d_stop, 0.0),
                           "unsignalized junction: stop at the line (%.0f m)" % max(d_stop, 0.0))
                else:
                    why = ("교차로가 비었는지 확인 %.1f / %.1f s" % (self.clear_time, CLEAR_TIME),
                           "checking junction clear %.1f / %.1f s" % (self.clear_time, CLEAR_TIME))
                F.append(("yield", cap, why))
                if d_stop < 0.8:
                    brake = 1.0
                elif v * 3.6 > cap + 5.0:
                    brake = 0.4
                if v < 0.3 and d_stop < 3.0:
                    self.wait_time += dt
            elif not must_wait:
                self.passed_stop_line = True
                self.log(t, "교차로 진입: %.0f초 동안 비어 있음" % CLEAR_TIME,
                         "entering junction: clear for %.0f s" % CLEAR_TIME, key="enter")
        elif wp is not None and wp.road_id != APPROACH[0]:
            self.passed_stop_line = True

        # (1-2) 가로지르는 차 양보: 내 경로를 가로지를 차가 먼저 지나갈 것 같으면 교차 지점 앞에서 멈춤
        #       (좌회전 중 왼쪽에서 추월해 오는 오토바이 등)
        self.cross_id = self.cross_stop = None
        if self.use_yield:
            for a, s_a, s_v, sp, margin in self.crossing_conflicts(seen, path):
                margin = max(margin, self.cross_margin.get(a.id, 0.0))   # 교차 구간은 줄어들지 않게
                self.cross_margin[a.id] = margin
                v_eff = max(v, 2.5)                          # 멈춰 있어도 곧 출발한다고 보고 계산
                t_a_in, t_a_out = max(0.0, s_a - margin) / v_eff, (s_a + margin) / v_eff
                t_v_in, t_v_out = (s_v - margin) / sp, (s_v + margin) / sp
                if t_v_out <= 0.0 or not (t_v_in < t_a_out + 1.0 and t_a_in < t_v_out + 1.0):
                    continue
                s_stop = s_a - margin                        # 교차 구간 바로 앞
                n = self.nm(a.id)
                if s_stop < 0.0:                             # 이미 교차 구간 안
                    if (s_a + margin) / max(v, 1.0) < t_v_in - 0.5:
                        continue                             # 그 차가 오기 전에 빠져나갈 수 있음
                    cap = 0.0
                    brake = 1.0
                else:
                    cap = 3.6 * math.sqrt(max(0.0, 2.0 * 2.0 * (s_stop - 2.0)))   # 2 m 여유를 두고 서는 속도 곡선
                    if v * 3.6 > cap + 1.0:
                        brake = max(brake, clamp((v * 3.6 - cap) / 8.0, 0.3, 1.0))
                F.append(("yield", cap, ("앞을 가로지를 차 %s: %.0f m 앞에서 멈춤 (%.1f초 뒤 지나감)" % (n[0], max(s_stop, 0.0), max(t_v_in, 0.0)),
                                         "%s will cross: stop %.0f m ahead (passes in %.1f s)" % (n[1], max(s_stop, 0.0), max(t_v_in, 0.0)))))
                if self.cross_id is None or s_stop < self.cross_stop:
                    self.cross_id, self.cross_stop = a.id, s_stop
            if self.cross_id is not None and v < 0.3 and self.passed_stop_line:
                self.junction_wait += dt

        # (2) 가림 구간 감속: 정차 차량 앞쪽에서 사람이 나올 수 있으니 미리 천천히
        if self.use_slowdown:
            best = None
            for a in others:
                if a.id not in self.parked_ids:
                    continue
                af = a.get_transform().get_forward_vector()
                cx, cy, _, _ = bbox_center(a)
                ext = a.bounding_box.extent.x
                front = (cx + af.x * ext, cy + af.y * ext)
                lon = (front[0] - loc.x) * fwd.x + (front[1] - loc.y) * fwd.y
                if lon < self.half_len - 3.0:                       # 앞범퍼를 3 m 지나면 끝
                    continue
                lat, along, behind, _, _ = path_project(front, path)
                if behind:
                    lat = abs((front[0] - loc.x) * right.x + (front[1] - loc.y) * right.y)
                    along = 0.0
                if 1.5 < lat < 6.5 and along < 45.0 and (best is None or along < best[1]):
                    best = (a, along)
            if best is not None:
                a, along = best
                n = self.nm(a.id)
                self.slow_id = a.id
                F.append(("occlusion", SLOW_KMH,
                          ("정차 차량 %s 앞까지 %.0f m: 사람이 나올 수 있음" % (n[0], along),
                           "parked %s, %.0f m: someone may step out" % (n[1], along))))

        # (3) 경로 위 물체: 앞차 따라가기 + 비상제동 (보이는 물체만)
        self.stop_dist = v * v / (2.0 * DECEL) + v * REACT
        need = self.stop_dist + AEB_MARGIN
        for a in seen:
            aloc = a.get_location()
            lat, along, behind, signed, (tx, ty) = path_project((aloc.x, aloc.y), path)
            if behind:
                continue
            ext = a.bounding_box.extent
            n = self.nm(a.id)
            if a.type_id.startswith("walker."):
                gap = along - self.half_len - ext.y
                corridor = self.half_w + ext.y + 0.5
                vel = a.get_velocity()
                vn = vel.x * (-ty) + vel.y * tx                      # 경로를 가로지르는 속도
                horizon = min(6.0, max(gap, 0.0) / max(v, 0.5) + 1.0)
                s1 = signed + vn * horizon                           # 내가 도착할 때쯤 사람의 위치
                if max(signed, s1) >= -corridor and min(signed, s1) <= corridor:
                    if gap < need + 2.0 or (v < 0.5 and gap < need + 10.0):
                        brake = 1.0
                        self.aeb_id = a.id
                        F.append(("aeb", 0.0, ("%s 경로 진입 예측: %.1f m 앞 (정지거리 %.1f m)" % (n[0], gap, self.stop_dist),
                                               "%s entering path: %.1f m (stop %.1f m)" % (n[1], gap, self.stop_dist))))
            else:
                corridor = self.half_w + ext.y + 0.4
                if lat > corridor:
                    continue
                gap = along - self.half_len - ext.x
                lead = speed(a)
                cap = 3.6 * max(0.0, lead + 0.5 * (gap - (6.0 + 1.5 * v)))
                if gap < 30.0:
                    F.append(("follow", min(cap, CRUISE_KMH), ("%s 앞 %.1f m, %.0f km/h" % (n[0], gap, lead * 3.6),
                                                             "%s ahead %.1f m, %.0f km/h" % (n[1], gap, lead * 3.6))))
                    if self.lead_id is None:
                        self.lead_id = a.id
                if gap < max(4.0, 0.6 * need):
                    brake = max(brake, 0.8)
                    self.aeb_id = a.id
                    F.append(("aeb", 0.0, ("%s 너무 가까움: %.1f m" % (n[0], gap), "%s too close: %.1f m" % (n[1], gap))))

        # (4) 가장 낮은 속도 상한을 따름
        best = {}
        for f in F:
            if f[0] not in best or f[1] < best[f[0]][1]:
                best[f[0]] = f
        self.factors = sorted(best.values(), key=lambda f: PRIORITY[f[0]])
        key, cap, why = min(self.factors, key=lambda f: (f[1], -PRIORITY[f[0]]))
        state = STATE_OF[key]
        self.active, self.target_kmh = key, cap
        self.agent.set_target_speed(max(0.0, cap))
        control = self.agent.run_step()
        if cap < 0.5 and v < 0.5:
            brake = max(brake, 0.6)                                  # 멈춘 상태 유지
        if brake > 0.0:
            control.throttle = 0.0
            control.brake = max(control.brake, brake)
        if state != self.state:
            self.log(t, "%s: %s" % (STATE_KO[state], why[0]), "%s: %s" % (state, why[1]), key="state:" + state)
        self.state, self.reason = state, why
        if state == "AEB" and self.first_aeb_t is None:
            self.first_aeb_t = t
        return control


# ---------------------------------------------------------------------------
# CARLA 화면 위에 판단 결과 그리기 (경로, 인지 상자, 판단 이유)
#   CARLA 패키지 버전은 디버그 색을 아주 밝게 그려서 순색(빨강·초록·파랑·노랑·하늘·흰색)만 씀
# ---------------------------------------------------------------------------
class WorldPainter:
    COLOR = {"DRIVE": (0, 255, 0), "FOLLOW": (0, 255, 255), "YIELD": (255, 255, 0),
             "SLOW": (0, 0, 255), "AEB": (255, 0, 0), "GOAL": (255, 255, 255)}

    def __init__(self, world, cmap, dt):
        self.dbg = world.debug
        self.life = dt * 1.5                  # 다음 장면까지만 보이게
        a, b = stop_line_points(cmap)
        self.stop_line = (carla.Location(x=a[0], y=a[1], z=a[2] + 0.15), carla.Location(x=b[0], y=b[1], z=b[2] + 0.15))

    def draw(self, brain, ego, others):
        rgb = self.COLOR.get(brain.state, (255, 255, 255))
        col = carla.Color(*rgb)
        z = ego.get_location().z + 0.3
        pts = brain.path[:30]
        for a, b in zip(pts, pts[1:]):
            self.dbg.draw_line(carla.Location(x=a[0], y=a[1], z=z), carla.Location(x=b[0], y=b[1], z=z),
                               thickness=0.15, color=col, life_time=self.life)
        if brain.state == "YIELD" and brain.on_approach:
            self.dbg.draw_line(self.stop_line[0], self.stop_line[1], thickness=0.35,
                               color=carla.Color(255, 0, 0), life_time=self.life)
        busy_ids = {a.id for a, _, _ in brain.busy}
        for a in others:
            if a.id not in brain.seen_ids:
                continue                      # 못 본 물체는 상자 없음
            if a.id == brain.aeb_id:
                c = (255, 0, 0)
            elif a.id == brain.slow_id:
                c = (0, 0, 255)
            elif a.id in busy_ids or a.id in (brain.lead_id, brain.cross_id):
                c = (255, 255, 0)
            else:
                c = (0, 255, 0)
            cx, cy, cz, _ = bbox_center(a)
            e = a.bounding_box.extent
            box = carla.BoundingBox(carla.Location(x=cx, y=cy, z=cz), carla.Vector3D(x=e.x, y=e.y, z=e.z))
            self.dbg.draw_box(box, a.get_transform().rotation, thickness=0.06, color=carla.Color(*c),
                              life_time=self.life)
        l = ego.get_location()
        self.dbg.draw_string(carla.Location(x=l.x, y=l.y, z=l.z + 2.8), "%s | %s" % (brain.state, brain.reason[1]),
                             draw_shadow=True, color=col, life_time=self.life)


# ---------------------------------------------------------------------------
# 판단 화면 (pygame): 전방 카메라 + 인지 상자 / 위에서 본 지도 / 판단 상태판
# ---------------------------------------------------------------------------
def shade(c, k):
    return (int(c[0] * k), int(c[1] * k), int(c[2] * k))


def dashed_line(surf, color, p0, p1, width=1, dash=7.0, gap=5.0):
    dashed_lines(surf, color, [p0, p1], width, dash, gap)


def dashed_lines(surf, color, pts, width, dash, gap, closed=False):
    if closed:
        pts = list(pts) + [pts[0]]
    on, remain = True, dash
    for a, b in zip(pts, pts[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        seg = math.hypot(dx, dy)
        if seg < 1e-6:
            continue
        pos = 0.0
        while pos < seg - 1e-6:
            st = min(remain, seg - pos)
            if on:
                pg.draw.line(surf, color, (a[0] + dx * pos / seg, a[1] + dy * pos / seg),
                             (a[0] + dx * (pos + st) / seg, a[1] + dy * (pos + st) / seg), width)
            pos += st
            remain -= st
            if remain <= 1e-6:
                on = not on
                remain = dash if on else gap


def tf_matrix(tf):
    """carla.Transform -> 4x4 행렬 (CARLA 예제 client_bounding_boxes.py 와 같은 식)."""
    r, l = tf.rotation, tf.location
    cy, sy = math.cos(math.radians(r.yaw)), math.sin(math.radians(r.yaw))
    cr, sr = math.cos(math.radians(r.roll)), math.sin(math.radians(r.roll))
    cp, sp = math.cos(math.radians(r.pitch)), math.sin(math.radians(r.pitch))
    m = np.identity(4)
    m[0, 3], m[1, 3], m[2, 3] = l.x, l.y, l.z
    m[0, 0], m[0, 1], m[0, 2] = cp * cy, cy * sp * sr - sy * cr, -cy * sp * cr - sy * sr
    m[1, 0], m[1, 1], m[1, 2] = sy * cp, sy * sp * sr + cy * cr, -sy * sp * cr + cy * sr
    m[2, 0], m[2, 1], m[2, 2] = sp, -cp * sr, cp * cr
    return m


class MapLayer:
    """맵 파일에서 차로·보도를 읽어 지도 그림을 한 번만 그려 둠."""
    PAD = 30
    BG, SIDEWALK, ROAD = (16, 18, 22), (72, 76, 84), (44, 46, 52)
    YELLOW, WHITE = (225, 185, 60), (205, 205, 205)

    def __init__(self, cmap):
        xodr = ""
        try:
            xodr = cmap.to_opendrive()
        except Exception:
            xodr = ""
        if not xodr:
            with open(os.path.join(HERE, "yongam_map.xodr"), encoding="utf-8") as f:
                xodr = f.read()
        root = ET.fromstring(xodr.encode("utf-8"))
        self.lanes = []
        xs, ys = [], []
        for road in root.iter("road"):
            rid, length = int(road.get("id")), float(road.get("length"))
            junction = road.get("junction", "-1") != "-1"
            secs = road.findall("./lanes/laneSection")
            for k, sec in enumerate(secs):
                s0 = float(sec.get("s", "0"))
                s1 = float(secs[k + 1].get("s")) if k + 1 < len(secs) else length
                if s1 - s0 < 0.05:
                    continue
                for side in ("left", "right"):
                    for ln in sec.findall("./%s/lane" % side):
                        lid, kind = int(ln.get("id")), ln.get("type")
                        if kind not in ("driving", "sidewalk"):
                            continue
                        left, right = self._sample(cmap, rid, lid, s0, s1)
                        if len(left) < 2:
                            continue
                        self.lanes.append((kind, rid, lid, junction, left, right))
                        for p in left + right:
                            xs.append(p[0])
                            ys.append(p[1])
        self.xmin, self.xmax, self.ymin, self.ymax = min(xs), max(xs), min(ys), max(ys)
        self.crosswalks = self._crosswalks(cmap)
        self.stop_lines = []
        for rid in (1, 2, 3, 4):
            for lid in (1, 2):
                wp = cmap.get_waypoint_xodr(rid, lid, STOP_LINE_S + 0.22)
                if wp is None or wp.lane_type != carla.LaneType.Driving:
                    continue
                l, r, hw = wp.transform.location, wp.transform.get_right_vector(), wp.lane_width / 2.0
                self.stop_lines.append(((l.x - r.x * hw, l.y - r.y * hw), (l.x + r.x * hw, l.y + r.y * hw)))
        self._cache = {}

    @staticmethod
    def _sample(cmap, rid, lid, s0, s1):
        n = max(2, int(math.ceil((s1 - s0) / 1.0)) + 1)
        left, right = [], []
        for i in range(n):
            s = clamp(s0 + (s1 - s0) * i / (n - 1), s0 + 0.01, s1 - 0.01)
            wp = cmap.get_waypoint_xodr(rid, lid, s)
            if wp is None:
                continue
            l, r, hw = wp.transform.location, wp.transform.get_right_vector(), wp.lane_width / 2.0
            left.append((l.x - r.x * hw, l.y - r.y * hw))      # 진행 방향 왼쪽 = 도로 중앙 쪽
            right.append((l.x + r.x * hw, l.y + r.y * hw))
        return left, right

    @staticmethod
    def _crosswalks(cmap):
        try:
            pts = cmap.get_crosswalks()
        except Exception:
            return []
        polys, cur = [], []
        for p in pts:
            q = (p.x, p.y)
            if len(cur) > 2 and math.hypot(q[0] - cur[0][0], q[1] - cur[0][1]) < 1e-3:
                polys.append(cur)
                cur = []
            else:
                cur.append(q)
        if len(cur) > 2:
            polys.append(cur)
        return polys

    def surface(self, scale):
        key = round(scale, 2)
        if key not in self._cache:
            self._cache[key] = self._render(scale)
        return self._cache[key]

    def _render(self, S):
        w = int((self.xmax - self.xmin) * S) + 2 * self.PAD
        h = int((self.ymax - self.ymin) * S) + 2 * self.PAD
        surf = pg.Surface((w, h))
        surf.fill(self.BG)

        def P(p):
            return ((p[0] - self.xmin) * S + self.PAD, (p[1] - self.ymin) * S + self.PAD)

        for kind, col in (("sidewalk", self.SIDEWALK), ("driving", self.ROAD)):
            for k, rid, lid, junction, left, right in self.lanes:
                if k == kind:
                    pg.draw.polygon(surf, col, [P(p) for p in left] + [P(p) for p in reversed(right)])
        for k, rid, lid, junction, left, right in self.lanes:
            if k != "driving" or junction:
                continue
            pts = [P(p) for p in left]
            if abs(lid) == 1:
                pg.draw.lines(surf, self.YELLOW, False, pts, max(1, int(S * 0.3)))
            elif abs(lid) == 2:
                dashed_lines(surf, self.WHITE, pts, max(1, int(S * 0.15)), 3.0 * S, 5.0 * S)
        for poly in self.crosswalks:                # 얼룩말 무늬
            if len(poly) != 4:
                pg.draw.polygon(surf, self.WHITE, [P(p) for p in poly], 1)
                continue
            p0, p1, _, p3 = poly
            e1 = (p1[0] - p0[0], p1[1] - p0[1])
            e3 = (p3[0] - p0[0], p3[1] - p0[1])
            long_e, short_e = (e1, e3) if math.hypot(*e1) >= math.hypot(*e3) else (e3, e1)
            L = math.hypot(*long_e)
            ux, uy = long_e[0] / L, long_e[1] / L
            k = 0.25
            while k + 0.5 <= L:
                a = (p0[0] + ux * k, p0[1] + uy * k)
                b = (p0[0] + ux * (k + 0.5), p0[1] + uy * (k + 0.5))
                pg.draw.polygon(surf, self.WHITE, [P(a), P(b), P((b[0] + short_e[0], b[1] + short_e[1])),
                                                   P((a[0] + short_e[0], a[1] + short_e[1]))])
                k += 1.0
        for a, b in self.stop_lines:
            pg.draw.line(surf, self.WHITE, P(a), P(b), max(2, int(S * 0.45)))
        return surf


class Frame:
    """판단 화면에 넘기는 한 순간의 상태."""
    def __init__(self, **kw):
        self.__dict__.update(kw)


def mode_label(args, ko):
    if args.mode == "baseline":
        return "비교 기준 (baseline)" if ko else "BASELINE"
    parts = []
    if args.no_yield:
        parts.append("양보 끔" if ko else "no-yield")
    if args.no_slowdown:
        parts.append("감속 끔" if ko else "no-slowdown")
    return ("우리 방법" if ko else "OURS") + (" (" + ", ".join(parts) + ")" if parts else "")


class Hud:
    W, H = 1280, 800
    CW, CH = 640, 360                        # 카메라 영역
    ZOOMS = [3.0, 4.0, 5.0, 6.5, 8.0]         # 지도 배율 (화면 픽셀 / m)

    def __init__(self, cmap, args):
        global pg, np
        import numpy
        import pygame
        pg, np = pygame, numpy
        pg.init()
        self.screen = pg.display.set_mode((self.W, self.H))
        pg.display.set_caption("Yongam scenario - %s" % args.tag)
        path = self._find_font()
        self.ko = path is not None
        self.f_s, self.f = self._font(path, 14), self._font(path, 16)
        self.f_b, self.f_big = self._font(path, 18, True), self._font(path, 30, True)
        sp = [0.1, 0.25, 0.5, 1.0, 2.0]
        if args.speed > 0 and args.speed not in sp:
            sp = sorted(sp + [args.speed])
        self.speeds = sp + [0.0]
        self.speed_idx = len(self.speeds) - 1 if args.speed <= 0 else self.speeds.index(args.speed)
        self.zoom_idx = 3
        self.paused = self.step_once = self.quit = False
        self.show_hidden = True
        self.map = MapLayer(cmap)
        self.stop_line = stop_line_points(cmap)
        self.cam_surface = self.cam_info = None
        self.cam_gamma = args.cam_gamma
        self.cam_auto = not args.no_autocontrast
        self.real_factor = 0.0
        self.banner = None
        self.record_dir, self.frame_no, self.rec_no = args.record, 0, 0
        if self.record_dir:
            os.makedirs(self.record_dir, exist_ok=True)

    @property
    def speed(self):
        return self.speeds[self.speed_idx]

    @staticmethod
    def _find_font():
        for name in ("notosanscjkkr", "notosanskr", "nanumgothic", "nanumbarungothic", "notosanscjk",
                     "notosanscjkjp", "undotum", "unbatang"):
            try:
                p = pg.font.match_font(name)
            except Exception:
                p = None
            if p:
                return p
        return None

    @staticmethod
    def _font(path, size, bold=False):
        f = pg.font.Font(path, size) if path else pg.font.Font(None, int(size * 1.3))
        if bold:
            f.set_bold(True)
        return f

    def T(self, ko, en):
        return ko if self.ko else en

    # --- 입력 ---------------------------------------------------------------
    def handle_events(self):
        for e in pg.event.get():
            if e.type == pg.QUIT:
                self.quit = True
            elif e.type == pg.KEYDOWN:
                k = e.key
                if k in (pg.K_ESCAPE, pg.K_q):
                    self.quit = True
                elif k == pg.K_SPACE:
                    self.paused = not self.paused
                elif k in (pg.K_RIGHT, pg.K_UP, pg.K_EQUALS, pg.K_PLUS, pg.K_KP_PLUS):
                    self.speed_idx = min(len(self.speeds) - 1, self.speed_idx + 1)
                elif k in (pg.K_LEFT, pg.K_DOWN, pg.K_MINUS, pg.K_KP_MINUS):
                    self.speed_idx = max(0, self.speed_idx - 1)
                elif k in (pg.K_n, pg.K_PERIOD):
                    self.step_once = self.paused
                elif k == pg.K_z:
                    self.zoom_idx = min(len(self.ZOOMS) - 1, self.zoom_idx + 1)
                elif k == pg.K_x:
                    self.zoom_idx = max(0, self.zoom_idx - 1)
                elif k == pg.K_h:
                    self.show_hidden = not self.show_hidden
                elif k == pg.K_LEFTBRACKET:
                    self.cam_gamma = min(3.0, round(self.cam_gamma + 0.2, 2))     # 어둡게
                elif k == pg.K_RIGHTBRACKET:
                    self.cam_gamma = max(0.6, round(self.cam_gamma - 0.2, 2))     # 밝게
                elif k == pg.K_c:
                    self.cam_auto = not self.cam_auto
            elif e.type == getattr(pg, "MOUSEWHEEL", -1):
                self.zoom_idx = int(clamp(self.zoom_idx + (1 if e.y > 0 else -1), 0, len(self.ZOOMS) - 1))

    def hold(self, fr, seconds):
        """실행이 끝난 뒤 결과를 잠깐 보여줌 (일시정지하면 계속 보여줌)."""
        end = time.perf_counter() + seconds
        while (time.perf_counter() < end or self.paused) and not self.quit:
            self.handle_events()
            self.render(fr, new=False)
            time.sleep(0.03)

    def wait_close(self, seconds):
        """마지막 화면 위에 안내만 덧그리고 ESC/창 닫기/시간 초과까지 기다림."""
        self.draw_banner()
        pg.display.flip()
        end = time.perf_counter() + seconds
        while time.perf_counter() < end and not self.quit:
            for e in pg.event.get():
                if e.type == pg.QUIT or (e.type == pg.KEYDOWN and e.key in (pg.K_ESCAPE, pg.K_q, pg.K_SPACE)):
                    self.quit = True
            time.sleep(0.05)

    # --- 그리기 도구 ------------------------------------------------------------
    def text(self, surf, s, pos, font=None, color=(225, 225, 225), max_w=None, anchor="topleft"):
        font = font or self.f
        pos = (int(pos[0]), int(pos[1]))
        if max_w is not None and font.size(s)[0] > max_w:
            while s and font.size(s + "...")[0] > max_w:
                s = s[:-1]
            s += "..."
        img = font.render(s, True, color)
        r = img.get_rect(**{anchor: pos})
        surf.blit(img, r)
        return r

    def wrap(self, s, font, max_w, max_lines):
        lines, cur = [], ""
        for word in s.split(" "):
            trial = word if not cur else cur + " " + word
            if font.size(trial)[0] <= max_w:
                cur = trial
            else:
                if cur:
                    lines.append(cur)
                cur = word
        if cur:
            lines.append(cur)
        if len(lines) > max_lines:
            lines = lines[:max_lines - 1] + [" ".join(lines[max_lines - 1:])]
        return lines

    def chip(self, surf, pos, s, bg, fg=(240, 240, 240), font=None):
        font = font or self.f_s
        img = font.render(s, True, fg)
        r = img.get_rect(topleft=(int(pos[0]) + 8, int(pos[1]) + 3))
        box = r.inflate(16, 6)
        pg.draw.rect(surf, bg, box, border_radius=6)
        surf.blit(img, r)
        return box.right

    def label(self, surf, s, pos, color, placed=None, right=False):
        """물체 옆 이름표. placed 에 이미 그린 이름표 자리를 모아 두면 겹치지 않게 위로 올림."""
        img = self.f_s.render(s, True, (15, 15, 15))
        if right:
            r = img.get_rect(bottomright=(int(pos[0]) - 4, int(pos[1]) - 2))
        else:
            r = img.get_rect(bottomleft=(int(pos[0]) + 4, int(pos[1]) - 2))
        box = r.inflate(8, 2)
        if placed is not None:
            for _ in range(6):
                hit = next((q for q in placed if box.colliderect(q)), None)
                if hit is None:
                    break
                dy = box.bottom - hit.top + 1
                box.y -= dy
                r.y -= dy
            placed.append(box.copy())
        if box.left < 0:
            r.x -= box.left
            box.x = 0
        if box.top < 0:
            r.y -= box.top
            box.y = 0
        pg.draw.rect(surf, color, box, border_radius=3)
        surf.blit(img, r)

    def bar(self, surf, x, y, w, name, value, color):
        r = self.text(surf, name, (x, y), self.f_s, (180, 180, 190))
        bx = r.right + 6
        frame = pg.Rect(bx, y + 4, max(10, x + w - bx), 10)
        pg.draw.rect(surf, (50, 52, 60), frame, border_radius=4)
        if value > 0.005:
            fill = frame.copy()
            fill.w = max(2, int(frame.w * clamp(value, 0.0, 1.0)))
            pg.draw.rect(surf, color, fill, border_radius=4)

    def obj_color(self, a, fr):
        b = fr.brain
        if a.id == b.aeb_id:
            return STATE_RGB["AEB"]
        if a.id == b.slow_id:
            return STATE_RGB["SLOW"]
        if a.id in {x.id for x, _, _ in b.busy} or a.id in (b.lead_id, b.cross_id):
            return STATE_RGB["YIELD"]
        if a.id in fr.parked_ids:
            return (170, 140, 225)
        if a.type_id.startswith("walker."):
            return (255, 125, 125)
        return (255, 170, 70)

    # --- 카메라 -----------------------------------------------------------------
    def set_camera(self, image):
        arr = np.frombuffer(image.raw_data, dtype=np.uint8).reshape((image.height, image.width, 4))
        rgb = arr[:, :, 2::-1].astype(np.float32)
        if self.cam_auto:                                     # 뿌연 밝기를 걷어 냄 (C 키): 가장 밝은 곳은 두고 나머지를 어둡게 펼침
            sample = rgb[::4, ::4]
            lo, hi = float(np.percentile(sample, 1.0)), float(np.percentile(sample, 99.7))
            if hi - lo > 12.0:
                gain = min(235.0 / (hi - lo), 3.0)
                rgb = 245.0 - (hi - rgb) * gain
        rgb = 255.0 * np.clip(rgb / 255.0, 0.0, 1.0) ** self.cam_gamma   # 감마 1 보다 크면 어두움 ([ ] 키)
        rgb = np.ascontiguousarray(rgb.astype(np.uint8).swapaxes(0, 1))
        self.cam_surface = pg.surfarray.make_surface(rgb)
        self.cam_info = (image.transform, image.width, image.height, image.fov)

    @staticmethod
    def project_box(a, inv, f, w, h):
        cx, cy, cz, yaw = bbox_center(a)
        e = a.bounding_box.extent
        c, s = math.cos(yaw), math.sin(yaw)
        pts = [(cx + dx * c - dy * s, cy + dx * s + dy * c, cz + dz, 1.0)
               for dx in (-e.x, e.x) for dy in (-e.y, e.y) for dz in (-e.z, e.z)]
        cam = inv.dot(np.array(pts).T)                 # 카메라 좌표 (x 앞, y 오른쪽, z 위)
        if (cam[0] < 0.3).any():
            return None
        u = f * cam[1] / cam[0] + w / 2.0
        v = -f * cam[2] / cam[0] + h / 2.0
        l, r, t, b = u.min(), u.max(), v.min(), v.max()
        if r < 0 or l > w or b < 0 or t > h:
            return None
        l, t, r, b = max(l, 0), max(t, 0), min(r, w - 1), min(b, h - 1)
        return pg.Rect(int(l), int(t), max(2, int(r - l)), max(2, int(b - t)))

    def draw_camera(self, fr):
        area = pg.Rect(0, 0, self.CW, self.CH)
        if self.cam_surface is not None:
            self.screen.blit(self.cam_surface, area)
        else:
            pg.draw.rect(self.screen, (30, 32, 38), area)
            self.text(self.screen, self.T("카메라 꺼짐 (--no-camera)", "camera off (--no-camera)"), area.center,
                      self.f, (150, 150, 150), anchor="center")
        if self.cam_info is not None:
            tf, w, h, fov = self.cam_info
            f = w / (2.0 * math.tan(math.radians(fov) / 2.0))
            inv = np.linalg.inv(tf_matrix(tf))
            el = fr.ego.get_location()
            placed = []
            for a in fr.others:
                vis = a.id in fr.brain.seen_ids
                if not vis and not self.show_hidden:
                    continue
                rect = self.project_box(a, inv, f, w, h)
                if rect is None:
                    continue
                n = fr.names.get(a.id, ("?", "?"))
                l = a.get_location()
                d = math.hypot(l.x - el.x, l.y - el.y)
                if vis:
                    col = self.obj_color(a, fr)
                    pg.draw.rect(self.screen, col, rect, 2)
                    self.label(self.screen, "%s %.0fm" % (self.T(*n), d), (rect.x, rect.y), col, placed)
                else:
                    dashed_lines(self.screen, (175, 175, 175), [rect.topleft, rect.topright, rect.bottomright,
                                                                 rect.bottomleft], 1, 6, 4, closed=True)
                    in_range = fr.brain.sight.get(a.id, (False, None, False))[2]
                    self.label(self.screen, self.T("%s (%s)" % (n[0], "가려짐" if in_range else "인지 범위 밖"),
                                                   "%s (%s)" % (n[1], "hidden" if in_range else "out of range")),
                               (rect.x, rect.y), (150, 150, 150), placed)
        x = self.chip(self.screen, (8, 8), self.T("전방 카메라 · 인지 결과", "front camera - perception"), (40, 44, 52))
        self.chip(self.screen, (x + 6, 8), self.T("밝기 감마 %.1f · 자동 대비 %s" % (self.cam_gamma, "켬" if self.cam_auto else "끔"),
                                                  "gamma %.1f · auto contrast %s" % (self.cam_gamma, "on" if self.cam_auto else "off")),
                  (40, 44, 52), fg=(170, 170, 180))

    # --- 상태판 -----------------------------------------------------------------
    def draw_status(self, fr):
        scr, y0, w = self.screen, self.CH, self.CW
        b = fr.brain
        pg.draw.rect(scr, (24, 26, 31), (0, y0, w, self.H - y0))
        x = self.chip(scr, (10, y0 + 8), mode_label(fr.args, self.ko), (55, 95, 185)) + 8
        if fr.b_lane:
            x = self.chip(scr, (x, y0 + 8), self.T("B 진입: %d차로" % fr.b_lane, "B lane %d" % fr.b_lane),
                          (85, 85, 98)) + 8
        self.chip(scr, (x, y0 + 8), "seed %d" % fr.seed, (60, 60, 70))
        sp = self.speed
        play = self.T("일시정지", "PAUSED") if self.paused else (
            "x%.2f" % sp if sp > 0 else self.T("최대 속도", "max"))
        self.text(scr, "t %.1f s   %s   (%s x%.2f)" % (fr.t, play, self.T("실제", "real"), self.real_factor),
                  (w - 12, y0 + 10), self.f, (200, 200, 205), anchor="topright")

        col = STATE_RGB.get(b.state, (200, 200, 200))
        badge = pg.Rect(12, y0 + 40, 196, 58)
        pg.draw.rect(scr, col, badge, border_radius=8)
        if self.ko:
            self.text(scr, b.state, (badge.centerx, badge.y + 2), self.f_big, (15, 15, 15), anchor="midtop")
            self.text(scr, STATE_KO.get(b.state, ""), (badge.centerx, badge.bottom - 3), self.f_s, (25, 25, 25),
                      anchor="midbottom")
        else:
            self.text(scr, b.state, badge.center, self.f_big, (15, 15, 15), anchor="center")
        mod = MODULES.get(b.active, ("", ""))
        self.text(scr, self.T("판단 근거: ", "because: ") + self.T(*mod), (222, y0 + 42), self.f_b, col, max_w=406)
        for i, ln in enumerate(self.wrap(self.T(*b.reason), self.f, 406, 2)):
            self.text(scr, ln, (222, y0 + 66 + i * 18), self.f, (228, 228, 228), max_w=406)

        v = speed(fr.ego) * 3.6
        self.text(scr, self.T("현재 %.1f km/h    목표 %.1f km/h    정지거리 %.1f m",
                              "speed %.1f km/h    target %.1f km/h    stop dist %.1f m")
                  % (v, b.target_kmh, b.stop_dist), (12, y0 + 106), self.f, (220, 220, 225))
        bar = pg.Rect(12, y0 + 128, w - 24, 10)
        pg.draw.rect(scr, (50, 52, 60), bar, border_radius=4)
        vmax = max(40.0, CRUISE_KMH + 10.0)
        if v > 0.05:
            fill = bar.copy()
            fill.w = max(2, int(bar.w * clamp(v / vmax, 0.0, 1.0)))
            pg.draw.rect(scr, (230, 230, 230), fill, border_radius=4)
        tx = bar.x + int(bar.w * clamp(b.target_kmh / vmax, 0.0, 1.0))
        pg.draw.line(scr, col, (tx, bar.y - 4), (tx, bar.bottom + 4), 3)

        c = fr.control
        self.bar(scr, 12, y0 + 146, 190, self.T("가속", "throttle"), c.throttle, (70, 200, 100))
        self.bar(scr, 222, y0 + 146, 190, self.T("브레이크", "brake"), c.brake, (235, 70, 70))
        r = self.text(scr, self.T("조향", "steer"), (432, y0 + 146), self.f_s, (180, 180, 190))
        sb = pg.Rect(r.right + 6, y0 + 150, w - 12 - (r.right + 6), 10)
        pg.draw.rect(scr, (50, 52, 60), sb, border_radius=4)
        pg.draw.line(scr, (120, 120, 130), (sb.centerx, sb.y - 2), (sb.centerx, sb.bottom + 2), 1)
        sx = sb.centerx + int(sb.w / 2 * clamp(c.steer, -1.0, 1.0))
        pg.draw.line(scr, (230, 230, 230), (sb.centerx, sb.centery), (sx, sb.centery), 4)

        y = y0 + 170
        self.text(scr, self.T("속도 제한 요인 (가장 낮은 값을 따름)", "speed limits (the lowest one wins)"), (12, y),
                  self.f_s, (150, 150, 162))
        y += 19
        rows = [(k, cap, why, True) for k, cap, why in b.factors]
        if not b.use_yield:
            rows.append(("yield", None, (self.T("꺼짐 (비교 실험)", "off (ablation)"),) * 2, False))
        if not b.use_slowdown:
            rows.append(("occlusion", None, (self.T("꺼짐 (비교 실험)", "off (ablation)"),) * 2, False))
        for key, cap, why, on in rows[:5]:
            active = on and key == b.active
            if active:
                pg.draw.rect(scr, shade(STATE_RGB[STATE_OF[key]], 0.38), (8, y - 1, w - 16, 21), border_radius=4)
                pg.draw.polygon(scr, (240, 240, 240), [(14, y + 4), (14, y + 15), (21, y + 9)])
            fg = (242, 242, 242) if active else ((195, 195, 202) if on else (110, 110, 118))
            self.text(scr, self.T(*MODULES[key]), (26, y + 1), self.f, fg, max_w=132)
            if cap is not None:
                self.text(scr, self.T("정지", "stop") if cap < 0.05 else "%.1f km/h" % cap, (164, y + 1), self.f, fg,
                          max_w=86)
            self.text(scr, self.T(*why), (256, y + 1), self.f, fg, max_w=w - 268)
            y += 22

        y += 6
        seen, hidden = [], []
        for a in fr.others:
            vis, blk, in_range = b.sight.get(a.id, (False, None, False))
            if not in_range:
                continue
            n = self.T(*fr.names.get(a.id, ("?", "?")))
            if vis:
                seen.append(n)
            else:
                bn = self.T(*fr.names.get(blk, ("?", "?")))
                hidden.append(self.T("%s(%s 뒤)" % (n, bn), "%s(behind %s)" % (n, bn)))
        s = self.T("인지 %.0f m - 보임: " % SENSE_R, "perception %.0f m - seen: " % SENSE_R) + (", ".join(seen) or "-")
        if hidden:
            s += self.T("   가려짐: ", "   hidden: ") + ", ".join(hidden)
        self.text(scr, s, (12, y), self.f, (205, 215, 230), max_w=w - 24)
        y += 21
        if b.on_approach:
            if b.busy:
                items = ", ".join("%s %.0fm%s" % (self.T(*fr.names.get(a.id, ("?", "?"))), d,
                                                  self.T(" 접근", " in") if appr else "") for a, d, appr in b.busy)
            else:
                items = self.T("비어 있음", "clear")
            line = self.T("멈춤", "stopped") if b.stopped_at_line else "%.1f m" % max(b.d_stop or 0.0, 0.0)
            s = self.T("교차로 감시: %s   정지선 %s   비어 있던 시간 %.1f / %.1f s",
                       "junction: %s   stop line %s   clear %.1f / %.1f s") % (
                items, line, min(b.clear_time, CLEAR_TIME), CLEAR_TIME)
        else:
            m = fr.mins
            s = self.T("최소 간격 - 어린이 %s · M %s · B %s    정지선 대기 %.1f s",
                       "min gap - child %s · M %s · B %s    waited %.1f s") % tuple(
                ["%.1fm" % m[k] if m[k] < 1e8 else "-" for k in ("child", "M", "B")] + [b.wait_time])
        self.text(scr, s, (12, y), self.f, (205, 215, 230), max_w=w - 24)

        y += 27
        self.text(scr, self.T("판단 기록", "decision log"), (12, y), self.f_s, (150, 150, 162))
        y += 18
        n_lines = max(1, int((self.H - 6 - y) // 18))
        for t, ko, en in list(b.events)[-n_lines:]:
            self.text(scr, "%5.1f s  %s" % (t, self.T(ko, en)), (12, y), self.f, (215, 215, 222), max_w=w - 24)
            y += 18

    # --- 위에서 본 지도 -----------------------------------------------------------
    def draw_bev(self, fr):
        X0, Wd, Hd = self.CW, self.W - self.CW, self.H
        panel = self.screen.subsurface(pg.Rect(X0, 0, Wd, Hd))
        panel.fill(MapLayer.BG)
        S = self.ZOOMS[self.zoom_idx]
        b = fr.brain
        etf = fr.ego.get_transform()
        el, ef = etf.location, etf.get_forward_vector()
        vx, vy = el.x + ef.x * 12.0, el.y + ef.y * 12.0          # 진행 방향 쪽을 더 넓게
        cx, cy = Wd / 2.0, Hd / 2.0 - 20.0
        surf = self.map.surface(S)
        src = pg.Rect(int((vx - self.map.xmin) * S + MapLayer.PAD - cx),
                      int((vy - self.map.ymin) * S + MapLayer.PAD - cy), Wd, Hd)
        clip = src.clip(surf.get_rect())
        if clip.w > 0 and clip.h > 0:
            panel.blit(surf, (clip.x - src.x, clip.y - src.y), clip)

        def P(x, y):
            return (cx + (x - vx) * S, cy + (y - vy) * S)

        placed = []
        ov = pg.Surface((Wd, Hd), pg.SRCALPHA)
        pg.draw.circle(ov, (90, 200, 255, 70), P(*b.sensor), int(SENSE_R * S), 2)
        if b.on_approach:
            pg.draw.circle(ov, (240, 200, 45, 28), P(*JUNCTION_CENTER), int(WATCH_R * S))
            pg.draw.circle(ov, (240, 200, 45, 60), P(*JUNCTION_CENTER), int(BUSY_R * S))
        panel.blit(ov, (0, 0))

        col = STATE_RGB.get(b.state, (220, 220, 220))
        if len(b.path) >= 2:
            pg.draw.lines(panel, col, False, [P(*p) for p in b.path], max(2, int(S * 0.6)))
            q = point_along(b.path, b.half_len + b.stop_dist)
            if q is not None:
                nx, ny = -q[3], q[2]
                pg.draw.line(panel, (240, 240, 240), P(q[0] + nx * 1.4, q[1] + ny * 1.4),
                             P(q[0] - nx * 1.4, q[1] - ny * 1.4), 2)
        if b.state == "YIELD" and b.on_approach:    # 멈출 곳 (Autoware 의 virtual wall)
            a, c = self.stop_line
            pg.draw.line(panel, STATE_RGB["AEB"], P(a[0], a[1]), P(c[0], c[1]), max(3, int(S * 0.8)))
            self.label(panel, self.T("정지선: 양보", "stop line: yield"), P(a[0], a[1]), STATE_RGB["AEB"],
                       placed, right=True)
        if b.cross_stop is not None and len(b.path) >= 2:   # 가로지르는 차를 기다릴 곳
            q = point_along(b.path, b.half_len + max(b.cross_stop, 0.0))
            if q is not None:
                nx, ny = -q[3], q[2]
                pa, pb = P(q[0] + nx * 1.9, q[1] + ny * 1.9), P(q[0] - nx * 1.9, q[1] - ny * 1.9)
                pg.draw.line(panel, STATE_RGB["AEB"], pa, pb, max(3, int(S * 0.8)))
                n = self.T(*fr.names.get(b.cross_id, ("?", "?")))
                self.label(panel, self.T("%s 지나갈 때까지 대기" % n, "wait for %s" % n), pb, STATE_RGB["AEB"], placed)
        if b.aeb_id is not None and len(b.path) >= 2:
            tgt = next((a for a in fr.others if a.id == b.aeb_id), None)
            if tgt is not None:
                l = tgt.get_location()
                _, along, _, _, _ = path_project((l.x, l.y), b.path)
                q = point_along(b.path, max(0.0, along - tgt.bounding_box.extent.x - 1.0))
                if q is not None:
                    nx, ny = -q[3], q[2]
                    pg.draw.line(panel, STATE_RGB["AEB"], P(q[0] + nx * 1.9, q[1] + ny * 1.9),
                                 P(q[0] - nx * 1.9, q[1] - ny * 1.9), max(3, int(S * 0.8)))

        for a in fr.others:                         # 시야선: 보이면 초록, 가려지면 빨간 점선
            if a.id in fr.parked_ids:
                continue
            vis, blk, in_range = b.sight.get(a.id, (False, None, False))
            if not in_range:
                continue
            l = a.get_location()
            if vis:
                pg.draw.line(panel, (70, 200, 110), P(*b.sensor), P(l.x, l.y), 1)
            elif self.show_hidden:
                dashed_line(panel, (215, 85, 85), P(*b.sensor), P(l.x, l.y), 1, 6, 5)

        poly = [P(*q) for q in footprint(fr.ego)]    # 자율차 A
        pg.draw.polygon(panel, (238, 238, 238), poly)
        fx, fy = el.x + ef.x * (b.half_len + 1.3), el.y + ef.y * (b.half_len + 1.3)
        pg.draw.polygon(panel, col, [poly[0], P(fx, fy), poly[3]])
        self.label(panel, "A", (max(p[0] for p in poly), min(p[1] for p in poly)), (238, 238, 238), placed)

        for a in fr.others:
            vis = a.id in b.seen_ids
            if not vis and not self.show_hidden:
                continue
            ocol = self.obj_color(a, fr) if vis else (150, 150, 150)
            l = a.get_location()
            sx, sy = P(l.x, l.y)
            if not (-60 < sx < Wd + 60 and -60 < sy < Hd + 60):
                continue                            # 화면 밖
            if a.type_id.startswith("walker."):
                c = P(l.x, l.y)
                rad = max(4, int(0.5 * S))
                pg.draw.circle(panel, ocol, c, rad, 0 if vis else 1)
                anchor = (c[0] + rad, c[1] - rad)
            else:
                poly = [P(*q) for q in footprint(a)]
                if vis:
                    pg.draw.polygon(panel, shade(ocol, 0.55), poly)
                    pg.draw.polygon(panel, ocol, poly, 2)
                else:
                    dashed_lines(panel, ocol, poly, 1, 5, 4, closed=True)
                anchor = (max(p[0] for p in poly), min(p[1] for p in poly))
            n = self.T(*fr.names.get(a.id, ("?", "?")))
            d = math.hypot(l.x - el.x, l.y - el.y)
            v = speed(a) * 3.6
            s = "%s %.0fm" % (n, d) + (" %.0fkm/h" % v if v > 1.0 else "")
            if not vis:
                in_range = b.sight.get(a.id, (False, None, False))[2]
                s += self.T(" (가려짐)" if in_range else " (범위 밖)", " (hidden)" if in_range else " (out of range)")
            self.label(panel, s, anchor, ocol, placed)

        self.chip(panel, (8, 8), self.T("위에서 본 지도 (북쪽이 위)", "bird's-eye view (north up)"), (40, 44, 52))
        L = 10.0 * S
        y = Hd - 74
        pg.draw.line(panel, (220, 220, 220), (14, y), (14 + L, y), 2)
        pg.draw.line(panel, (220, 220, 220), (14, y - 4), (14, y + 4), 2)
        pg.draw.line(panel, (220, 220, 220), (14 + L, y - 4), (14 + L, y + 4), 2)
        self.text(panel, "10 m", (20 + L, y - 9), self.f_s, (220, 220, 220))
        y = Hd - 50
        pg.draw.rect(panel, (255, 170, 70), (14, y + 3, 14, 10))
        x = self.text(panel, self.T("보임", "seen"), (32, y), self.f_s, (200, 200, 205)).right + 14
        dashed_lines(panel, (150, 150, 150), [(x, y + 3), (x + 14, y + 3), (x + 14, y + 13), (x, y + 13)], 1, 4, 3,
                     closed=True)
        x = self.text(panel, self.T("가려짐 (실제 위치)", "hidden (true position)"), (x + 18, y), self.f_s,
                      (200, 200, 205)).right + 14
        pg.draw.line(panel, (70, 200, 110), (x, y + 8), (x + 18, y + 8), 2)
        x = self.text(panel, self.T("시야", "line of sight"), (x + 22, y), self.f_s, (200, 200, 205)).right + 14
        dashed_line(panel, (215, 85, 85), (x, y + 8), (x + 18, y + 8), 2, 4, 3)
        self.text(panel, self.T("가려진 시야", "blocked"), (x + 22, y), self.f_s, (200, 200, 205))
        self.text(panel, self.T("SPACE 일시정지 · ←/→ 재생 속도 · N 한 칸 · Z/X 확대 · [ ] 카메라 밝기 · C 대비 · H 가려진 물체 · ESC",
                                "SPACE pause - Left/Right speed - N step - Z/X zoom - [ ] camera - C contrast - H hidden - ESC"),
                  (14, Hd - 26), self.f_s, (165, 165, 175), max_w=Wd - 20)
        if self.paused:
            self.chip(panel, (Wd // 2 - 120, 44), self.T("일시정지 - SPACE 로 재생, N 한 칸", "PAUSED - SPACE resume, N step"),
                      (200, 120, 30), font=self.f_b)

    def draw_banner(self):
        if not self.banner:
            return
        s, col = self.banner
        img = self.f_big.render(s, True, (15, 15, 15))
        r = img.get_rect(center=(self.W // 2, self.H // 2 - 40))
        pg.draw.rect(self.screen, col, r.inflate(48, 24), border_radius=12)
        self.screen.blit(img, r)

    def render(self, fr, new=True):
        self.screen.fill((14, 16, 20))
        self.draw_camera(fr)
        self.draw_status(fr)
        self.draw_bev(fr)
        self.draw_banner()
        pg.display.flip()
        if new and self.record_dir:
            self.frame_no += 1
            if self.frame_no % 2 == 0:              # 시뮬레이션 0.1 초마다 한 장 (10 fps 영상)
                p = os.path.join(self.record_dir, "frame_%05d.jpg" % self.rec_no)
                try:
                    pg.image.save(self.screen, p)
                except Exception:
                    pg.image.save(self.screen, p[:-4] + ".png")
                self.rec_no += 1


# ---------------------------------------------------------------------------
# 실행
# ---------------------------------------------------------------------------
def pick(lib, ids):
    for i in ids:
        f = lib.filter(i)
        if f:
            return f[0]
    raise RuntimeError("blueprint 없음: %s" % ids)


def spawn(world, bp, tf, role):
    if bp.has_attribute("role_name"):
        bp.set_attribute("role_name", role)
    a = world.try_spawn_actor(bp, tf)
    if a is None:
        raise RuntimeError("%s 생성 실패 (자리에 다른 물체가 있나요?)" % role)
    return a


def gap_out(v):
    return None if v > 1e8 else round(v, 2)


def vehicle_near_child(cmap, vehicles, child_s):
    """다른 차가 어린이 건너는 곳 근처를 지나는 중이면 True (어린이 출발을 미룸)."""
    for a in vehicles:
        if a is None:
            continue
        w = cmap.get_waypoint(a.get_location())
        if (w is not None and w.road_id == CHILD_POS[0] and w.lane_id in (-1, -2)
                and child_s - 30.0 <= w.s <= child_s + 3.0):
            return True
    return False


def run_once(client, world, cmap, args, run_idx, out_dir, hud):
    lib = world.get_blueprint_library()
    seed = args.seed + run_idx
    rng = random.Random(seed)
    b_lane = 0 if args.no_b else (rng.choice((1, 2)) if args.b_lane == "random" else int(args.b_lane))
    dt = world.get_settings().fixed_delta_seconds or 0.05
    actors = []
    try:
        ego = spawn(world, pick(lib, ["vehicle.lincoln.mkz_2020", "vehicle.tesla.model3"]),
                    xodr_transform(cmap, *A_START), "hero")
        actors.append(ego)
        p1 = spawn(world, pick(lib, ["vehicle.audi.a2", "vehicle.mini.cooper_s_2021"]),
                   xodr_transform(cmap, *P1_POS), "P1")
        p2 = spawn(world, pick(lib, ["vehicle.mercedes.sprinter", "vehicle.volkswagen.t2_2021"]),
                   xodr_transform(cmap, *P2_POS), "P2")
        actors += [p1, p2]
        for p in (p1, p2):
            p.apply_control(carla.VehicleControl(hand_brake=True))
            p.set_light_state(carla.VehicleLightState(carla.VehicleLightState.LeftBlinker |
                                                      carla.VehicleLightState.RightBlinker))
        b = m = None
        if not args.no_b:
            b = spawn(world, pick(lib, ["vehicle.toyota.prius", "vehicle.nissan.micra"]),
                      xodr_transform(cmap, *B_START), "B")
            actors.append(b)
        if not args.no_m:
            m = spawn(world, pick(lib, ["vehicle.yamaha.yzf", "vehicle.kawasaki.ninja",
                                        "vehicle.harley-davidson.low_rider"]),
                      xodr_transform(cmap, *M_START), "M")
            actors.append(m)
        walkers = [w for w in lib.filter("walker.pedestrian.*")
                   if w.has_attribute("age") and w.get_attribute("age").as_str() == "child"]
        wbp = walkers[0] if walkers else lib.filter("walker.pedestrian.*")[0]
        if wbp.has_attribute("is_invincible"):
            wbp.set_attribute("is_invincible", "false")
        child = spawn(world, wbp, xodr_transform(cmap, *CHILD_POS, z=1.0), "child")
        actors.append(child)
        names = {ego.id: ("A", "A"), p1.id: ("P1", "P1"), p2.id: ("P2", "P2"), child.id: ("어린이", "child")}
        if b is not None:
            names[b.id] = ("B", "B")
        if m is not None:
            names[m.id] = ("M", "M")

        col_events = []
        col = world.spawn_actor(lib.find("sensor.other.collision"), carla.Transform(), attach_to=ego)
        actors.append(col)
        col.listen(lambda e: col_events.append((e.timestamp, e.other_actor.id, e.other_actor.type_id)))
        cam_q = None
        if hud is not None and not args.no_camera:
            cam_bp = lib.find("sensor.camera.rgb")
            cam_bp.set_attribute("image_size_x", str(Hud.CW))
            cam_bp.set_attribute("image_size_y", str(Hud.CH))
            cam_bp.set_attribute("fov", "90")
            # 화면이 하얗게 날아가지 않게 노출을 낮춤 (CARLA 버전에 따라 없는 속성은 건너뜀)
            for k, v in (("exposure_compensation", "%.2f" % args.cam_exposure),
                         ("enable_postprocess_effects", "false" if args.no_postfx else "true"),
                         ("bloom_intensity", "0.0"), ("lens_flare_intensity", "0.0")):
                if cam_bp.has_attribute(k):
                    cam_bp.set_attribute(k, v)
            cam = world.spawn_actor(cam_bp, carla.Transform(carla.Location(x=0.9, z=1.6), carla.Rotation(pitch=-4.0)),
                                    attach_to=ego)
            actors.append(cam)
            cam_q = queue.Queue()
            cam.listen(cam_q.put)
        if hud is not None:
            hud.cam_surface = hud.cam_info = None

        world.tick()
        ego_agent = BasicAgent(ego, target_speed=CRUISE_KMH,
                               opt_dict={"ignore_traffic_lights": True, "ignore_stop_signs": True,
                                         "ignore_vehicles": True, "max_brake": 0.5}, map_inst=cmap)
        ego_agent.set_destination(cmap.get_waypoint_xodr(*A_GOAL).transform.location)
        use_yield = args.mode == "ours" and not args.no_yield
        use_slow = args.mode == "ours" and not args.no_slowdown
        parked_ids = {p1.id, p2.id}
        brain = EgoBrain(cmap, ego, ego_agent, use_yield, use_slow, names, parked_ids)
        b_ctrl = PathFollower(b, b_path(cmap, b_lane), no_yield_to=ego.id) if b is not None else None
        m_ctrl = PathFollower(m, m_follow_path(cmap), no_yield_to=ego.id) if m is not None else None
        painter = None if args.no_draw else WorldPainter(world, cmap, dt)
        others = [a for a in (p1, p2, b, m, child) if a is not None]
        everyone = [ego] + others
        if b is not None:
            brain.log(0.0, "B는 서쪽 도로 %d차로로 진입 예정 (seed %d)" % (b_lane, seed),
                      "B will enter west road lane %d (seed %d)" % (b_lane, seed))
        if m is not None:
            brain.log(0.0, "M은 A 뒤를 따라오는 중", "M is following A", key="mfollow")

        child_s, ttc_child = CHILD_POS[2], 4.4 / args.child_speed
        child_started = child_seen = trigger_v = None
        child_done = child_skipped = m_overtaking = wall_logged = False
        t0 = world.get_snapshot().timestamp.elapsed_seconds
        mins = {"child": 1e9, "M": 1e9, "B": 1e9}
        outcome, t_end = "timeout", None
        fr = Frame(t=0.0, args=args, brain=brain, ego=ego, others=others, names=names, parked_ids=parked_ids,
                   b_lane=b_lane, seed=seed, control=carla.VehicleControl(), mins=mins)
        log_path = os.path.join(out_dir, "%s_run%02d.csv" % (args.tag, run_idx))
        with open(log_path, "w", newline="") as f:
            log = csv.writer(f)
            log.writerow(["t", "x", "y", "speed_kmh", "target_kmh", "state", "module", "throttle", "brake", "steer",
                          "gap_child", "gap_M", "gap_B", "child_moving", "child_seen", "n_seen", "b_lane"])
            wall = time.perf_counter()
            while True:
                # 키 입력, 일시정지
                if hud is not None:
                    hud.handle_events()
                    if hud.quit:
                        outcome, t_end = "aborted", fr.t
                        break
                    if hud.paused and not hud.step_once:
                        hud.render(fr, new=False)
                        time.sleep(0.03)
                        wall = time.perf_counter()
                        continue
                    hud.step_once = False
                # 재생 속도 맞추기 (동기 모드는 서버가 최대한 빨리 돌아서 그냥 두면 빨라 보임)
                spd = hud.speed if hud is not None else args.speed
                if spd > 0:
                    wait = dt / spd - (time.perf_counter() - wall)
                    if wait > 0:
                        time.sleep(wait)
                now = time.perf_counter()
                if hud is not None:
                    hud.real_factor = 0.9 * hud.real_factor + 0.1 * dt / max(now - wall, 1e-4)
                wall = now
                frame = world.tick()
                snap = world.get_snapshot()
                t = snap.timestamp.elapsed_seconds - t0
                dt_now = snap.timestamp.delta_seconds or dt

                # A
                control = brain.step(t, dt_now, others)
                ego.apply_control(control)
                # B
                if b_ctrl is not None:
                    b.apply_control(b_ctrl.step(everyone))
                # M: 처음부터 중앙선을 넘어 A 를 추월하며 교차로를 직진
                ewp = cmap.get_waypoint(ego.get_location())
                # M: A 뒤를 따라오다가, A 가 정지선을 넘어 좌회전을 시작하면 중앙선을 넘어 왼쪽으로 추월
                #    -> 좌회전하는 A 앞을 가로질러 직진
                if m_ctrl is not None:
                    if not m_overtaking and t > 0.5 and speed(ego) > 0.5 and ewp is not None and (
                            ewp.road_id != APPROACH[0] or ewp.s - brain.half_len < STOP_LINE_S):
                        m_overtaking = True
                        mwp = cmap.get_waypoint(m.get_location())
                        s_now = mwp.s if mwp is not None and mwp.road_id == APPROACH[0] else 4.0
                        m_ctrl.set_path(m_overtake_path(cmap, s_now))
                        brain.log(t, "M 추월 시작: 중앙선을 넘어 A 왼쪽으로", "M overtakes on A's left over the center line")
                    m.apply_control(m_ctrl.step(everyone))
                # 어린이: A 앞범퍼가 (속도 x 건너는 시간) 거리 안에 들어오면 출발
                if (child_started is None and not child_skipped and ewp is not None
                        and ewp.road_id == A_GOAL[0] and ewp.lane_id == A_GOAL[1]):
                    gap = child_s - (ewp.s + brain.half_len)
                    trig = max(speed(ego) * ttc_child, 6.0)
                    if 0.0 < gap <= trig:
                        if vehicle_near_child(cmap, (b, m), child_s):
                            if gap < 0.6 * trig:
                                child_skipped = True
                                brain.log(t, "어린이 출발 생략 (다른 차가 너무 가까움)", "child skipped (other car too close)")
                        else:
                            child_started, trigger_v = t, speed(ego) * 3.6
                            brain.log(t, "어린이 출발 (A %.0f km/h, %.1f m 앞)" % (trigger_v, gap),
                                      "child darts out (A %.0f km/h, %.1f m)" % (trigger_v, gap))
                if child_started is not None and not child_done:
                    if child.get_location().y < 7.0:          # 건너편 보도까지 건넘
                        child.apply_control(carla.WalkerControl(direction=carla.Vector3D(x=0.0, y=1.0, z=0.0),
                                                                speed=args.child_speed))
                    else:
                        child.apply_control(carla.WalkerControl(speed=0.0))
                        child_done = True
                if child_started is not None and child_seen is None and child.id in brain.seen_ids:
                    child_seen = t

                # 기록
                el = ego.get_location()

                def dist(a):                          # 차체 사이 최소 간격 (m)
                    return float("nan") if a is None else footprint_gap(ego, a)
                dc, dm, db = dist(child), dist(m), dist(b)
                for k, val in (("child", dc), ("M", dm), ("B", db)):
                    if val == val:
                        mins[k] = min(mins[k], val)
                log.writerow(["%.2f" % t, "%.2f" % el.x, "%.2f" % el.y, "%.1f" % (speed(ego) * 3.6),
                              "%.1f" % brain.target_kmh, brain.state, brain.active, "%.2f" % control.throttle,
                              "%.2f" % control.brake, "%.2f" % control.steer, "%.2f" % dc, "%.2f" % dm, "%.2f" % db,
                              int(child_started is not None and not child_done), int(child.id in brain.seen_ids),
                              len(brain.seen_ids), b_lane])

                # 화면
                fr.t, fr.control = t, control
                if painter is not None:
                    painter.draw(brain, ego, others)
                tf = ego.get_transform()
                if args.view == "chase":
                    fw = tf.get_forward_vector()
                    world.get_spectator().set_transform(carla.Transform(
                        carla.Location(x=el.x - fw.x * 12, y=el.y - fw.y * 12, z=el.z + 6),
                        carla.Rotation(pitch=-18, yaw=tf.rotation.yaw)))
                else:
                    world.get_spectator().set_transform(carla.Transform(
                        carla.Location(x=el.x, y=el.y, z=55), carla.Rotation(pitch=-90, yaw=-90)))
                if hud is not None:
                    if cam_q is not None:
                        img = None
                        try:
                            while True:
                                im = cam_q.get(timeout=1.0)
                                if im.frame >= frame:
                                    img = im
                                    break
                        except queue.Empty:
                            pass
                        if img is not None:
                            hud.set_camera(img)
                    hud.render(fr)

                # 끝나는 조건
                hits = [c for c in col_events if c[2].startswith(("vehicle.", "walker."))]
                if hits:                                      # 차·사람과 부딪힘
                    oid, otype = hits[0][1], hits[0][2]
                    outcome, t_end = "collision:" + names.get(oid, (otype, otype))[1], t
                    break
                if col_events and not wall_logged:            # 벽·연석 접촉은 기록만 하고 계속
                    wall_logged = True
                    brain.log(t, "벽/연석 접촉 (%s) - 계속 진행" % col_events[0][2],
                              "touched %s - ignored" % col_events[0][2])
                if ego_agent.done() or (ewp is not None and ewp.road_id == A_GOAL[0] and ewp.lane_id == A_GOAL[1]
                                        and ewp.s >= A_GOAL[2] - 3.0):
                    outcome, t_end = "success", t
                    break
                if t > args.timeout:
                    t_end = t
                    break

        if outcome == "success":
            brain.state = "GOAL"
            brain.log(t_end, "도착 (%.1f s)" % t_end, "goal reached (%.1f s)" % t_end)
        elif outcome.startswith("collision"):
            n = outcome.split(":", 1)[1]
            brain.log(t_end, "충돌: %s" % ("어린이" if n == "child" else n), "collision: %s" % n)
        if hud is not None and not hud.quit:
            if outcome == "success":
                hud.banner = (hud.T("도착  %.1f s" % t_end, "SUCCESS  %.1f s" % t_end), (90, 210, 120))
            elif outcome.startswith("collision"):
                n = outcome.split(":", 1)[1]
                hud.banner = (hud.T("충돌: %s" % ("어린이" if n == "child" else n), "COLLISION: %s" % n), (240, 80, 80))
            elif outcome == "timeout":
                hud.banner = (hud.T("시간 초과", "TIMEOUT"), (240, 200, 45))
            hud.hold(fr, 2.5)
            hud.banner = None
        return {"run": run_idx, "seed": seed, "mode": args.tag, "b_lane": b_lane, "child_speed": args.child_speed,
                "outcome": outcome, "time_s": round(t_end or 0.0, 2),
                "wait_at_stop_line_s": round(brain.wait_time, 2),
                "wait_in_junction_s": round(brain.junction_wait, 2),
                "cruise_kmh": CRUISE_KMH,
                "min_gap_child_m": gap_out(mins["child"]), "min_gap_M_m": gap_out(mins["M"]),
                "min_gap_B_m": gap_out(mins["B"]),
                "child_trigger_t": None if child_started is None else round(child_started, 2),
                "ego_kmh_at_trigger": None if trigger_v is None else round(trigger_v, 1),
                "child_seen_t": None if child_seen is None else round(child_seen, 2),
                "first_aeb_t": None if brain.first_aeb_t is None else round(brain.first_aeb_t, 2),
                "log": log_path}
    finally:
        for a in actors:
            if a.type_id.startswith("sensor."):
                a.stop()
        client.apply_batch_sync([carla.command.DestroyActor(a.id) for a in actors], True)
        world.tick()


SUMMARY_FIELDS = ["stamp", "run", "seed", "mode", "b_lane", "child_speed", "outcome", "time_s", "wait_at_stop_line_s",
                  "wait_in_junction_s", "cruise_kmh", "min_gap_child_m", "min_gap_M_m", "min_gap_B_m", "child_trigger_t", "ego_kmh_at_trigger",
                  "child_seen_t", "first_aeb_t", "log"]


def main():
    global CRUISE_KMH, SLOW_KMH
    ap = argparse.ArgumentParser(description="용암동 맵 시나리오 (① 양보·추월 오토바이 -> ④ 정차 차량 -> ⑤ 어린이 돌발)")
    ap.add_argument("--mode", choices=["ours", "baseline"], default="ours")
    ap.add_argument("--no-yield", action="store_true", help="(ours) 교차로 양보 끄기")
    ap.add_argument("--no-slowdown", action="store_true", help="(ours) 정차 차량 옆 감속 끄기")
    ap.add_argument("--no-m", action="store_true", help="오토바이 M 없이")
    ap.add_argument("--no-b", action="store_true", help="맞은편 차 B 없이")
    ap.add_argument("--b-lane", choices=["random", "1", "2"], default="random",
                    help="B 가 들어가는 서쪽 도로 차로 (기본: 실행마다 랜덤)")
    ap.add_argument("--seed", type=int, default=0, help="랜덤 시드. 실행 i 는 seed+i 를 씀 (같은 시드 = 같은 결과)")
    ap.add_argument("--child-speed", type=float, default=1.4, help="어린이 속도 m/s (걷기 1.4, 뛰기 2.5)")
    ap.add_argument("--cruise", type=float, default=CRUISE_KMH, help="A 순항 속도 km/h (서쪽 도로 제한 50)")
    ap.add_argument("--slow", type=float, default=SLOW_KMH, help="정차 차량 옆 감속 속도 km/h (우리 방법)")
    ap.add_argument("--runs", type=int, default=1)
    ap.add_argument("--timeout", type=float, default=90.0, help="한 번 실행의 최대 시뮬레이션 시간 (s)")
    ap.add_argument("--speed", type=float, default=0.5,
                    help="재생 속도 (1 = 실제 속도, 0.5 = 절반 느리게, 0 = 최대한 빨리)")
    ap.add_argument("--no-hud", action="store_true", help="판단 화면 끄기 (반복 실험용)")
    ap.add_argument("--no-camera", action="store_true", help="판단 화면의 카메라 끄기 (더 가벼움)")
    ap.add_argument("--cam-exposure", type=float, default=-2.0,
                    help="카메라 노출 보정 (음수일수록 어두움, 기본 -2). 화면이 하얗게 나오면 -3 ~ -4")
    ap.add_argument("--no-postfx", action="store_true", help="카메라 후처리(자동 노출·번짐) 끄기")
    ap.add_argument("--cam-gamma", type=float, default=1.6,
                    help="판단 화면 카메라 감마 (1 보다 크면 어둡게, 기본 1.6). 실행 중 [ ] 키로도 조절")
    ap.add_argument("--no-autocontrast", action="store_true", help="판단 화면 카메라의 자동 대비 끄기")
    ap.add_argument("--weather", choices=["keep", "clear", "cloudy", "dim"], default="cloudy",
                    help="날씨: cloudy(기본, 눈부심 적음) / dim(더 어두움) / clear(맑음) / keep(바꾸지 않음)")
    ap.add_argument("--no-draw", action="store_true", help="CARLA 화면 위 그림 끄기")
    ap.add_argument("--record", metavar="DIR", help="판단 화면을 DIR 폴더에 그림으로 저장 (발표 영상용)")
    ap.add_argument("--view", choices=["chase", "top"], default="chase")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    args = ap.parse_args()
    CRUISE_KMH, SLOW_KMH = args.cruise, args.slow
    args.tag = args.mode + ("_noyield" if args.no_yield else "") + ("_noslow" if args.no_slowdown else "")

    client = carla.Client(args.host, args.port)
    client.set_timeout(30.0)
    world = client.get_world()
    cmap = world.get_map()
    if not is_yongam(cmap):
        sys.exit("용암동 맵이 아닙니다. 먼저 python load_map.py 를 실행하세요.")

    original = world.get_settings()
    original_weather = world.get_weather()
    if args.weather != "keep":                   # 해를 높이고 구름을 끼워 눈부심을 줄임 (끝나면 원래대로)
        w = world.get_weather()
        w.cloudiness, w.sun_altitude_angle = {"clear": (10.0, 70.0), "cloudy": (80.0, 60.0),
                                              "dim": (95.0, 25.0)}[args.weather]
        w.fog_density, w.precipitation, w.precipitation_deposits, w.wetness = 0.0, 0.0, 0.0, 0.0
        world.set_weather(w)
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05          # 20 Hz 고정 -> 같은 조건이면 같은 결과
    world.apply_settings(settings)

    out_dir = os.path.join(HERE, "results")
    os.makedirs(out_dir, exist_ok=True)
    summary_path = os.path.join(out_dir, "summary.csv")
    if os.path.exists(summary_path):             # 예전 형식이면 옆으로 옮겨 둠
        with open(summary_path, newline="") as f:
            header = f.readline().strip()
        if header != ",".join(SUMMARY_FIELDS):
            os.rename(summary_path, os.path.join(out_dir, "summary_old_%s.csv" % time.strftime("%Y%m%d_%H%M%S")))
    new_file = not os.path.exists(summary_path)
    hud = None
    try:
        if not args.no_hud:
            try:
                hud = Hud(cmap, args)
            except ImportError as e:
                sys.exit("판단 화면에 필요한 패키지가 없습니다 (%s).\n"
                         "pip install pygame \"numpy<2\" 로 설치하거나 --no-hud 로 실행하세요." % e)
        with open(summary_path, "a", newline="") as sf:
            sw = csv.DictWriter(sf, fieldnames=SUMMARY_FIELDS)
            if new_file:
                sw.writeheader()
            for i in range(args.runs):
                if hud is not None and hud.quit:
                    break
                print("== run %d/%d  (%s, seed %d, 어린이 %.1f m/s)"
                      % (i + 1, args.runs, args.tag, args.seed + i, args.child_speed))
                r = run_once(client, world, cmap, args, i, out_dir, hud)
                r["stamp"] = time.strftime("%Y-%m-%d %H:%M:%S")
                sw.writerow(r)
                sf.flush()
                print("   결과: %s | %.1f s | B %s | 정지선 대기 %.1f s | 최소 간격: 어린이 %s, M %s, B %s"
                      % (r["outcome"], r["time_s"], "%d차로" % r["b_lane"] if r["b_lane"] else "없음",
                         r["wait_at_stop_line_s"], *["-" if r[k] is None else "%.2f m" % r[k]
                                                     for k in ("min_gap_child_m", "min_gap_M_m", "min_gap_B_m")]))
        if hud is not None and not hud.quit:
            hud.banner = (hud.T("끝 - ESC 를 누르면 닫힘", "done - press ESC to close"), (210, 210, 215))
            hud.wait_close(15.0)
    finally:
        world.apply_settings(original)
        if args.weather != "keep":
            world.set_weather(original_weather)
        if hud is not None:
            pg.quit()
    print("요약:", summary_path)


if __name__ == "__main__":
    main()
