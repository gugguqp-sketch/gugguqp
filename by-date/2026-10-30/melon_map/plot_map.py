#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
맵 평면도 그리기 (CARLA 없이 .xodr + scenario_points.json 만으로)

    python3 plot_map.py                       ->  map_topview.png
    python3 plot_map.py --out my.png

make_map.py 에서 위치/폭을 바꾼 뒤 다시 돌리면 그림도 같이 갱신됩니다.
필요 패키지: matplotlib (CARLA venv 에 이미 설치됨)
"""
import argparse
import json
import math
import os
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use("Agg")
import matplotlib.patheffects as pe
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Polygon

HERE = os.path.dirname(os.path.abspath(__file__))

# 색: 배우(차량·보행자)는 범주형 팔레트, 지도는 무채색
C_A, C_B, C_M, C_CHILD = "#2a78d6", "#eb6834", "#1baf7a", "#b8222f"
C_PARK = "#52514e"
INK, INK2 = "#0b0b0b", "#52514e"
BG, ROAD, WALK, CURB = "#fcfcfb", "#d9dbdf", "#efede6", "#8d8b85"
LINE_Y, LINE_W = "#c98500", "#ffffff"


def setup_font():
    names = {f.name for f in font_manager.fontManager.ttflist}
    for name in ("Noto Sans CJK KR", "NanumGothic", "Noto Sans KR", "Malgun Gothic", "AppleGothic"):
        if name in names:
            plt.rcParams["font.family"] = name
            break
    plt.rcParams["axes.unicode_minus"] = False


# ---------------------------------------------------------------------------
# OpenDRIVE 읽기 (선/원호, 폭 다항식만 사용하는 이 맵 전용의 간단한 평가기)
# ---------------------------------------------------------------------------
class Road:
    def __init__(self, el):
        self.id = int(el.get("id"))
        self.length = float(el.get("length"))
        self.junction = int(el.get("junction"))
        self.geoms = []
        for g in el.find("planView").findall("geometry"):
            k = float(g[0].get("curvature")) if g[0].tag == "arc" else 0.0
            self.geoms.append((float(g.get("s")), float(g.get("x")), float(g.get("y")),
                               float(g.get("hdg")), float(g.get("length")), g[0].tag, k))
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
                    self.marks[lid] = (rm.get("type"), rm.get("color"))
        self.objects = [ob for ob in el.iter("object")]

    def ref(self, s):
        s = min(max(s, 0.0), self.length)
        g = self.geoms[0]
        for gg in self.geoms:
            if gg[0] <= s + 1e-12:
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
        """lid 차로의 바깥 경계 t (lid=0 이면 0)."""
        sign = 1 if lid > 0 else -1
        return sign * sum(self.width(sign * k, s) for k in range(1, abs(lid) + 1))

    def xy(self, s, t):
        x, y, h = self.ref(s)
        return x - t * math.sin(h), y + t * math.cos(h)

    def samples(self, step=0.5):
        n = max(2, int(math.ceil(self.length / step)) + 1)
        return [self.length * i / (n - 1) for i in range(n)]

    def lane_polygon(self, lid):
        inner = lid - (1 if lid > 0 else -1)
        ss = self.samples()
        a = [self.xy(s, self.border(inner, s)) for s in ss]
        b = [self.xy(s, self.border(lid, s)) for s in reversed(ss)]
        return a + b

    def lane_center(self, lid, s_from, s_to, step=0.5):
        n = max(2, int(abs(s_to - s_from) / step) + 1)
        pts = []
        for i in range(n):
            s = s_from + (s_to - s_from) * i / (n - 1)
            inner = lid - (1 if lid > 0 else -1)
            pts.append(self.xy(s, 0.5 * (self.border(inner, s) + self.border(lid, s))))
        return pts


def load(xodr):
    root = ET.parse(xodr).getroot()
    return {r.id: r for r in (Road(e) for e in root.findall("road"))}


# ---------------------------------------------------------------------------
# 그리기 도구
# ---------------------------------------------------------------------------
def halo(txt, w=3):
    txt.set_path_effects([pe.withStroke(linewidth=w, foreground=BG)])
    return txt


def label(ax, x, y, s, color=INK, size=9, ha="center", va="center", weight="normal", plain=False, **kw):
    txt = ax.text(x, y, s, color=color, fontsize=size, ha=ha, va=va, weight=weight, zorder=20, **kw)
    return txt if plain else halo(txt)


def box(ax, x, y, h, length, width, color, alpha=0.95, z=12, ec=INK):
    c, s = math.cos(h), math.sin(h)
    pts = []
    for u, v in ((length / 2, width / 2), (-length / 2, width / 2), (-length / 2, -width / 2), (length / 2, -width / 2)):
        pts.append((x + u * c - v * s, y + u * s + v * c))
    ax.add_patch(Polygon(pts, closed=True, fc=color, ec=ec, lw=0.6, alpha=alpha, zorder=z))
    # 앞쪽 표시
    fx, fy = x + (length / 2 - 0.6) * c, y + (length / 2 - 0.6) * s
    ax.plot([fx - width * 0.35 * s, fx + width * 0.35 * s], [fy + width * 0.35 * c, fy - width * 0.35 * c],
            color="white", lw=1.0, zorder=z + 1)


def path(ax, pts, color, lw=2.2, ls="-", z=10, arrow=True, alpha=1.0):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=color, lw=lw, ls=ls, zorder=z, solid_capstyle="round", alpha=alpha)
    if arrow and len(pts) > 3:
        ax.annotate("", xy=pts[-1], xytext=pts[-4], zorder=z,
                    arrowprops=dict(arrowstyle="-|>", color=color, lw=lw, mutation_scale=14, alpha=alpha))


def dim(ax, p0, p1, text, off=(0, 0), color=INK2, size=8.5):
    ax.annotate("", xy=p1, xytext=p0, zorder=15,
                arrowprops=dict(arrowstyle="<->", color=color, lw=0.9, shrinkA=0, shrinkB=0))
    label(ax, (p0[0] + p1[0]) / 2 + off[0], (p0[1] + p1[1]) / 2 + off[1], text, color=color, size=size)


def draw_map(ax, roads, detail=True):
    # 보도 -> 차도 순서로 칠하기
    for kind, color in (("sidewalk", WALK), ("driving", ROAD)):
        for r in roads.values():
            for lid, (ltype, _) in r.lanes.items():
                if ltype == kind:
                    ax.add_patch(Polygon(r.lane_polygon(lid), closed=True, fc=color, ec=color, lw=0.4, zorder=1))
    # 연석선 (차도-보도 경계)
    for r in roads.values():
        for lid, (ltype, _) in r.lanes.items():
            if ltype == "sidewalk":
                inner = lid - (1 if lid > 0 else -1)
                pts = [r.xy(s, r.border(inner, s)) for s in r.samples()]
                xs, ys = zip(*pts)
                ax.plot(xs, ys, color=CURB, lw=0.8, zorder=2)
    if not detail:
        return
    # 차선 (접근로만)
    for r in roads.values():
        if r.junction != -1:
            continue
        ss = r.samples(1.0)
        for lid, (mtype, color) in r.marks.items():
            if mtype in (None, "none") or (lid != 0 and r.lanes[lid][0] != "driving"):
                continue
            t = r.border(lid, 0.0) if lid != 0 else 0.0
            if lid == 0:          # 중앙선 황색 복선
                for off in (-0.12, 0.12):
                    xs, ys = zip(*[r.xy(s, off) for s in ss])
                    ax.plot(xs, ys, color=LINE_Y, lw=0.9, zorder=3)
            elif mtype == "broken":
                xs, ys = zip(*[r.xy(s, t) for s in ss])
                ax.plot(xs, ys, color=LINE_W, lw=1.2, ls=(0, (3, 5)), zorder=3)
            elif abs(t) > 0 and r.lanes.get(lid + (1 if lid > 0 else -1), ("",))[0] != "sidewalk":
                xs, ys = zip(*[r.xy(s, t) for s in ss])
                ax.plot(xs, ys, color=LINE_W, lw=1.0, zorder=3)
        # 횡단보도 (얼룩말 무늬)
        for ob in r.objects:
            if ob.get("type") != "crosswalk":
                continue
            s_c, wcw = float(ob.get("s")), float(ob.get("width"))
            half = float(ob.get("length")) / 2.0
            t = -half + 0.25
            while t + 0.45 <= half - 0.1:
                p = [r.xy(s_c - wcw / 2, t), r.xy(s_c + wcw / 2, t), r.xy(s_c + wcw / 2, t + 0.45),
                     r.xy(s_c - wcw / 2, t + 0.45)]
                ax.add_patch(Polygon(p, closed=True, fc="white", ec="#b9b8b2", lw=0.4, zorder=4))
                t += 0.9


def stop_lines(ax, roads, pts_json):
    s = pts_json["stop_line_s"]
    for rid in (1, 2, 3, 4):
        r = roads[rid]
        inbound = [lid for lid, (lt, _) in r.lanes.items() if lid > 0 and lt == "driving"]
        t1 = r.border(max(inbound), s)
        a, b = r.xy(s, 0.15), r.xy(s, t1)
        ax.plot([a[0], b[0]], [a[1], b[1]], color="white", lw=2.6, zorder=4, solid_capstyle="butt")


def m_path():
    """M: 남측 1차로 -> 중앙선 넘어 반대 차로로 추월 -> 교차로 직진 -> 북측 차로 복귀."""
    def sstep(u):
        u = min(max(u, 0.0), 1.0)
        return u * u * (3 - 2 * u)
    pts = []
    y = -92.5
    while y <= 42.5:
        if y < -40:
            x = 1.75 - 3.5 * sstep((y + 54) / 14.0)
        else:
            x = -1.75 + 3.5 * sstep((y + 8) / 14.0)
        pts.append((x, y))
        y += 0.5
    return pts


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--xodr", default=os.path.join(HERE, "melon_intersection.xodr"))
    ap.add_argument("--points", default=os.path.join(HERE, "scenario_points.json"))
    ap.add_argument("--out", default=os.path.join(HERE, "map_topview.png"))
    args = ap.parse_args()
    setup_font()
    roads = load(args.xodr)
    J = json.load(open(args.points, encoding="utf-8"))
    P = {k: v for k, v in J["points"].items()}
    R = J["roads"]

    def xy(name):
        return P[name]["xodr"]["x"], P[name]["xodr"]["y"]

    def hdg(name):
        return math.radians(P[name]["xodr"]["hdg_deg"])

    S, N, W = roads[R["south"]], roads[R["north"]], roads[R["west"]]
    turnA, turnB = roads[R["A_left_turn"]], roads[R["B_right_turn_wide"]]
    pathA = S.lane_center(1, P["A_spawn"]["s"], 0) + turnA.lane_center(-1, 0, turnA.length) + \
        W.lane_center(-1, 0, P["A_goal"]["s"])
    pathB = N.lane_center(1, P["B_spawn"]["s"], 0) + turnB.lane_center(-1, 0, turnB.length) + \
        W.lane_center(-1, 0, P["B_exit"]["s"])
    pathM = m_path()

    fig = plt.figure(figsize=(16, 12.2), facecolor=BG)
    gs = fig.add_gridspec(2, 3, height_ratios=[1.55, 1.0], width_ratios=[1.32, 1.0, 0.82],
                          left=0.035, right=0.985, top=0.94, bottom=0.04, wspace=0.12, hspace=0.14)
    ax0 = fig.add_subplot(gs[0, 0])
    ax1 = fig.add_subplot(gs[0, 1])
    axt = fig.add_subplot(gs[0, 2])
    ax2 = fig.add_subplot(gs[1, :])
    for ax in (ax0, ax1, ax2):
        ax.set_facecolor(BG)
        ax.set_aspect("equal")
        ax.tick_params(labelsize=7.5, colors=INK2)
        for sp in ax.spines.values():
            sp.set_color("#c3c2b7")
        ax.grid(color="#e9e8e3", lw=0.6, zorder=0)
    fig.suptitle("melon_intersection — 비신호 십자 교차로 시나리오 맵 (OpenDRIVE 좌표, 위쪽 = 북)",
                 fontsize=15, color=INK, weight="bold", x=0.035, ha="left")

    # ---------------- (a) 전체 맵 ----------------
    draw_map(ax0, roads, detail=False)
    path(ax0, pathA, C_A, lw=1.8)
    path(ax0, pathB, C_B, lw=1.8)
    path(ax0, pathM, C_M, lw=1.6)
    for name, c, L, Wd in (("A_spawn", C_A, 4.8, 1.9), ("M_spawn", C_M, 2.2, 0.8), ("B_spawn", C_B, 4.8, 1.9)):
        box(ax0, *xy(name), hdg(name), L, Wd, c)
    box(ax0, *xy("P1"), hdg("P1"), 4.8, 2.0, C_PARK)
    box(ax0, *xy("P2"), hdg("P2"), 5.9, 2.0, C_PARK)
    ax0.plot(*xy("child"), "o", color=C_CHILD, ms=5, zorder=14)
    label(ax0, 9, -72.5, "A 출발", C_A, 9, ha="left", weight="bold")
    label(ax0, 9, -92.5, "M 출발 (A 뒤 20 m)", INK, 9, ha="left")
    label(ax0, -9, 62.5, "B 출발", C_B, 9, ha="right", weight="bold")
    label(ax0, -60.2, 15.5, "P1 · P2 · 어린이", INK, 9)
    label(ax0, -129.25, -7.5, "A 목표", C_A, 9)
    ax0.plot(*xy("A_goal"), marker="*", color=C_A, ms=10, zorder=14)
    for (x, y, t, ha, rot) in ((-85, -15.5, "서측 접근로  road 4 · 150 m\n편도 2차로 3.25 m + 보도 3.0 m", "center", 0),
                               (50, -15.5, "동측  road 2 · 80 m", "center", 0),
                               (12, 85, "북측  road 3 · 100 m\n편도 1차로 3.5 m\n+ 보도 2.5 m", "left", 0),
                               (-12, -118, "남측  road 1 · 120 m", "right", 0)):
        label(ax0, x, y, t, INK2, 8.5, ha=ha, rotation=rot)
    label(ax0, 22, 20, "교차로 900\n(신호 없음)", INK2, 8.5, ha="left")
    ax0.set_xlim(-165, 95)
    ax0.set_ylim(-138, 118)
    ax0.set_title("(a) 전체 맵과 이동 경로", fontsize=11.5, color=INK, loc="left")

    # ---------------- (b) 교차로 확대: ① ----------------
    draw_map(ax1, roads)
    stop_lines(ax1, roads, J)
    path(ax1, pathA, C_A)
    path(ax1, pathB, C_B)
    path(ax1, pathM, C_M, lw=2.0)
    a_s = P["A_stop_line"]["s"] + 2.4
    ax_, ay_ = S.xy(a_s, P["A_spawn"]["t"])
    box(ax1, ax_, ay_, math.pi / 2, 4.8, 1.9, C_A)
    bx, by, bh = turnB.ref(turnB.length * 0.45)
    bt = -0.5 * turnB.width(-1, turnB.length * 0.45)
    box(ax1, bx - bt * math.sin(bh), by + bt * math.cos(bh), bh, 4.8, 1.9, C_B)
    mx, my = -1.75, -24.0
    box(ax1, mx, my, math.pi / 2, 2.2, 0.8, C_M)
    label(ax1, 4.2, -20.9, "A 대기\n(정지선)", C_A, 9, ha="left", weight="bold")
    label(ax1, -4.0, -27.5, "M 중앙선 넘어 추월", INK, 8.5, ha="right")
    label(ax1, -9.5, 15.5, "B 우회전\n(P1 때문에 1차로로)", C_B, 9, ha="right", weight="bold")
    label(ax1, -16.5, -2.6, "A 좌회전 → 서측 1차로", C_A, 8.5, ha="center")
    label(ax1, 6.5, 24.5, "M 직진", INK, 8.5, ha="left")
    label(ax1, 15.5, -36, "횡단보도 4 m\n정지선 = 1 m 앞", INK2, 8, ha="center")
    label(ax1, -20, -36, "연결로 102 (A)\n108 (B) · 101 (M)", INK2, 8, ha="center")
    ax1.set_xlim(-30, 24)
    ax1.set_ylim(-42, 30)
    ax1.set_title("(b) ① 교차로: B 에 양보 → M 먼저 보냄 → 좌회전", fontsize=11.5, color=INK, loc="left")

    # ---------------- 설명 ----------------
    axt.axis("off")
    lines = [
        ("시나리오 흐름", INK, 12, "bold"),
        ("① A 남측 정지선 대기: 우회전하는 B 에 양보", INK, 9.5, "normal"),
        ("    (도로교통법 26조 4항, 좌회전차 양보)", INK2, 8.5, "normal"),
        ("    뒤에서 M 이 중앙선 넘어 추월 → 먼저 보냄", INK, 9.5, "normal"),
        ("→ A 좌회전, 서측 1차로 진입", INK, 9.5, "normal"),
        ("④ 2차로 불법 정차 P1 옆 통과", INK, 9.5, "normal"),
        ("    (횡단보도 8 m 앞, 32조 6호 위반 위치)", INK2, 8.5, "normal"),
        ("⑤ 직진 중 정차 승합차 P2 앞에서 어린이 돌발", INK, 9.5, "normal"),
        ("", INK, 6, "normal"),
        ("맵 요약", INK, 12, "bold"),
        ("· 남북: 편도 1차로 3.5 m, 보도 2.5 m (30 km/h)", INK, 9, "normal"),
        ("· 동서: 편도 2차로 3.25 m, 보도 3.0 m (50 km/h)", INK, 9, "normal"),
        ("· 신호·정지 표지 없음, 횡단보도 4곳 (폭 4 m)", INK, 9, "normal"),
        ("· 연석 회전반경 약 5.8 m, 교차로 id 900", INK, 9, "normal"),
        ("· 연결로 16개 (id 101–116), 보도 모서리 포함", INK, 9, "normal"),
        ("· CARLA 좌표는 y 부호 반대 (y_carla = -y)", INK2, 8.5, "normal"),
    ]
    y = 0.98
    for text, color, size, weight in lines:
        axt.text(0.0, y, text, color=color, fontsize=size, weight=weight, va="top", transform=axt.transAxes)
        y -= 0.049 if size > 7 else 0.028
    leg = [(C_A, "A 자율주행차 (우리 차)"), (C_B, "B 수동 운전차"), (C_M, "M 추월 오토바이"),
           (C_PARK, "P1·P2 정차 차량"), (C_CHILD, "C 어린이 / 충돌 지점")]
    y -= 0.02
    for c, t in leg:
        axt.add_patch(plt.Rectangle((0.0, y - 0.022), 0.06, 0.026, fc=c, ec=INK, lw=0.5,
                                    transform=axt.transAxes, clip_on=False))
        axt.text(0.09, y - 0.009, t, color=INK, fontsize=9, va="center", transform=axt.transAxes)
        y -= 0.042

    # ---------------- (c) 서측 접근로: ④ ⑤ ----------------
    draw_map(ax2, roads)
    stop_lines(ax2, roads, J)
    trig = J["child_trigger"]["examples"][0]
    trig_s = trig["A_30kmh_trigger_s_on_west_road"]
    a_c = trig_s - 2.4
    path(ax2, W.lane_center(-1, 0, 70), C_A, lw=2.0, alpha=0.9)
    box(ax2, *W.xy(a_c, -1.625), math.pi, 4.8, 1.9, C_A)
    box(ax2, *xy("P1"), math.pi, 4.8, 2.0, C_PARK)
    box(ax2, *xy("P2"), math.pi, 5.9, 2.0, C_PARK)
    cx, cy = xy("child")
    kx, ky = xy("conflict_point")
    ax2.plot(cx, cy, "o", color=C_CHILD, ms=8, mec=INK, mew=0.6, zorder=16)
    ax2.annotate("", xy=(kx, ky - 1.0), xytext=(cx, cy - 0.4), zorder=15,
                 arrowprops=dict(arrowstyle="-|>", color=C_CHILD, lw=1.8, ls="--", mutation_scale=13))
    ax2.plot(kx, ky, marker="X", color=C_CHILD, ms=10, mec="white", mew=0.8, zorder=16)
    # 시야 가림
    fx, fy = W.xy(trig_s, -1.625)
    ax2.plot([fx, cx], [fy, cy], color=INK2, lw=0.9, ls=(0, (2, 2)), zorder=11)
    label(ax2, -52.5, 2.6, "A 시야선 → P2 에 가려 어린이 안 보임", INK2, 8.5)
    # 트리거 선
    t0, t1 = W.xy(trig_s, 0.0), W.xy(trig_s, -3.25)
    ax2.plot([t0[0], t1[0]], [t0[1], t1[1]], color=C_CHILD, lw=1.6, ls="--", zorder=13)
    label(ax2, t0[0], -1.4, "트리거: A 앞범퍼 s=%.1f m\n(30 km/h, 어린이 %.1f m/s, TTC %.1f s)"
          % (trig_s, trig["child_speed_mps"], trig["ttc_s"]), C_CHILD, 8.5, va="top")
    # 라벨
    label(ax2, -24.65, 5.25, "P1", "white", 9, weight="bold", plain=True)
    label(ax2, -60.2, 5.25, "P2", "white", 9, weight="bold", plain=True)
    label(ax2, -24.65, 8.0, "P1 불법 정차", INK, 8.5)
    label(ax2, -59.0, 8.0, "P2 정차 승합차", INK, 8.5)
    label(ax2, cx - 1.0, cy, "어린이 C\n(보도, P2 앞)", C_CHILD, 9, ha="right", weight="bold")
    label(ax2, kx - 1.0, ky - 1.9, "충돌 지점", C_CHILD, 8.5, ha="right")
    ax_c = W.xy(a_c, -1.625)
    label(ax2, ax_c[0] + 0.4, ax_c[1], "A", "white", 9, weight="bold", plain=True)
    # 치수
    cw_w = 9.25 + J["crosswalk_s_range"][1]
    p1_rear = 9.25 + P["P1"]["s"] - 2.4
    p1_front = 9.25 + P["P1"]["s"] + 2.4
    p2_rear = 9.25 + P["P2"]["s"] - 2.95
    dim(ax2, (-cw_w, 11.0), (-p1_rear, 11.0), "8 m", off=(0, 1.0))
    dim(ax2, (-p1_front, 11.0), (-p2_rear, 11.0), "%.0f m" % (p2_rear - p1_front), off=(0, 1.0))
    ax2.plot([-cw_w, -cw_w], [6.6, 11.6], color=INK2, lw=0.6, zorder=14)
    ax2.plot([-p1_rear, -p1_rear], [6.4, 11.6], color=INK2, lw=0.6, zorder=14)
    ax2.plot([-p1_front, -p1_front], [6.4, 11.6], color=INK2, lw=0.6, zorder=14)
    ax2.plot([-p2_rear, -p2_rear], [6.4, 11.6], color=INK2, lw=0.6, zorder=14)
    for t, txt in ((-1.625, "차로 -1 · 서쪽 방향"), (-4.875, "차로 -2 · 서쪽 방향"), (-8.0, "보도 -3"),
                   (1.625, "차로 +1 · 동쪽 방향"), (4.875, "차로 +2 · 동쪽 방향"), (8.0, "보도 +3")):
        x, y = W.xy(83.5, t)
        label(ax2, x, y, txt, INK2, 8, ha="left")
    label(ax2, -12.25, -11.0, "횡단보도", INK2, 8)
    ax2.set_xlim(-94, 2)
    ax2.set_ylim(-12.5, 13.5)
    ax2.set_title("(c) ④·⑤ 서측 접근로: P1 옆 통과 → P2 앞 어린이 돌발", fontsize=11.5, color=INK, loc="left")

    fig.savefig(args.out, dpi=150, facecolor=BG)
    print("saved", args.out)


if __name__ == "__main__":
    main()
