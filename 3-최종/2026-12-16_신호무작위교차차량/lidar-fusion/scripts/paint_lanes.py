"""도색 반사 차선 인식: LiDAR 노면 점의 반사 강도로 실제 차선 도색을 찾는다.

두 부분을 일부러 나눈다.
1. PaintReflectivity (시뮬레이터 쪽 센서 모델): CARLA 0.9.15 ray_cast LiDAR는 재질 반사율을 계산하지 않아
   반사 강도가 거리만 반영한다. 화면에 그린 도색과 같은 정의(load_map.Painter)로 도색 위치를 알고,
   노면 점마다 반사 강도를 만든다. 도료 > 아스팔트, 거리·입사각 감쇠, 잡음, 마모를 넣는다.
2. PaintLaneDetector (인식 쪽): x, y, z, 반사 강도와 자기 위치만 받는다. 도색 위치·지도 차선은 모른다.
   거리별 적응 문턱 → 밝은 노면 점 누적 → 횡방향 봉우리 → 직선 맞춤 → 내 차로 좌우 경계·중심.
"""
from collections import deque
import json
import math
from pathlib import Path
import random
import sys

try:
    import numpy as np
except ImportError:
    np = None

ROOT = Path(__file__).resolve().parents[1]
REFLECTIVITY = dict(asphalt=.08, white=.55, yellow=.45)   # 유리알 도료는 아스팔트보다 수 배 밝다


class PaintReflectivity:
    """시뮬레이터 쪽: 도색 띠 정의로 노면 점의 반사 강도를 만든다. 인식 코드는 이 클래스를 쓰지 않는다."""

    def __init__(self, xodr_text, clear_ranges=None, seed=7, wear=.12, noise=.08):
        sys.path.insert(0, str(ROOT / 'maps/yongam-v1'))
        import load_map
        bands = []

        class Recorder(load_map.Painter):
            def __init__(self, world, life_time=0., clear_ranges=None):
                self.clear_ranges, self.calls, self.width = clear_ranges or {}, 0, 0.

            def polyline(self, pts, color):
                bands.append((color, [(x, -y) for x, y in pts], self.width))   # xodr → CARLA

            def band(self, road, s0, s1, t, width, color):
                spans = [(s0, s1)]
                for lo, hi in self.clear_ranges.get(str(road.id), []):
                    spans = [part for a, b in spans for part in ((a, min(b, lo)), (max(a, hi), b)) if part[1] > part[0]]
                for a, b in spans:
                    self.width = width
                    self.polyline([road.xy(s, t) for s in road.stations(a, b)], color)

            def cross_band(self, road, s0, s1, t0, t1, color):
                self.width = s1 - s0
                self.polyline([road.xy((s0 + s1) / 2, t0), road.xy((s0 + s1) / 2, t1)], color)

        saved = load_map.Painter, getattr(load_map, 'WHITE', None), getattr(load_map, 'YELLOW', None)
        load_map.Painter, load_map.WHITE, load_map.YELLOW = Recorder, 'white', 'yellow'
        try:
            load_map.paint_markings(None, xodr_text, clear_ranges=clear_ranges)
        finally:
            load_map.Painter, load_map.WHITE, load_map.YELLOW = saved
        self.segments, self.grid = [], {}
        for color, pts, width in bands:
            for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
                k = len(self.segments)
                self.segments.append((x0, y0, x1, y1, width / 2, color))
                # 선분의 실제 도색 폭까지 포함한 격자만 검사한다.
                pad = width / 2 + 1e-8
                for gx in range(math.floor(min(x0, x1) - pad), math.floor(max(x0, x1) + pad) + 1):
                    for gy in range(math.floor(min(y0, y1) - pad), math.floor(max(y0, y1) + pad) + 1):
                        self.grid.setdefault((gx, gy), []).append(k)
        self.random = random.Random(seed)
        self.wear, self.noise = wear, noise

    def material(self, x, y):
        for k in self.grid.get((math.floor(x), math.floor(y)), ()):
            x0, y0, x1, y1, half, color = self.segments[k]
            dx, dy = x1 - x0, y1 - y0
            length2 = dx * dx + dy * dy
            t = 0. if length2 < 1e-9 else max(0., min(1., ((x - x0) * dx + (y - y0) * dy) / length2))
            if math.hypot(x - x0 - t * dx, y - y0 - t * dy) <= half:
                return color
        return 'asphalt'

    def measure(self, points, sensor):
        """노면 높이 점(z < 0.1 m)에 반사 강도를 붙인다: (x, y, z, 강도)."""
        sx, sy, sz = sensor
        result = []
        for x, y, z in points:
            if z >= .1:
                continue
            kind = self.material(x, y)
            if kind != 'asphalt' and self.random.random() < self.wear:
                kind = 'asphalt'                                   # 닳은 도색
            rho = REFLECTIVITY[kind] * (1. + .25 * (self.random.random() - .5) if kind == 'asphalt' else 1.)
            r = math.dist((x, y, z), (sx, sy, sz))
            incidence = max(.05, (sz - z) / max(r, .1))            # 평평한 노면에서 cos(입사각)
            factor = incidence ** (.3 if kind != 'asphalt' else .6)   # 재귀반사 도료는 입사각 영향이 작다
            intensity = rho * factor * math.exp(-.004 * r) * (1. + self.random.gauss(0., self.noise))
            result.append((x, y, z, max(0., intensity)))
        return result


class PaintLaneDetector:
    """인식 쪽: 밝은 노면 점으로 차선 경계를 찾는다. 입력은 (x, y, z, 강도), 센서 위치, 자기 위치뿐."""

    def __init__(self, memory_s=1., window=(-6., 22.), lateral=7., width_prior=3.25):
        self.candidates = deque()
        self.memory_s, self.window, self.lateral, self.width_prior = memory_s, window, lateral, width_prior
        self.result = dict(status='none')
        self.smooth = None
        self.frames = 0
        self.detected_frames = 0

    def update(self, t, points, sensor, ego):
        self.frames += 1
        sx, sy = sensor[0], sensor[1]
        bins = {}
        for p in points:
            bins.setdefault(int(math.hypot(p[0] - sx, p[1] - sy)), []).append(p[3])
        medians = {k: sorted(v)[len(v) // 2] for k, v in bins.items() if len(v) >= 8}
        for p in points:
            m = medians.get(int(math.hypot(p[0] - sx, p[1] - sy)))
            if m is not None and p[3] > max(2.5 * m, m + .06):
                self.candidates.append((t, p[0], p[1]))
        while self.candidates and t - self.candidates[0][0] > self.memory_s:
            self.candidates.popleft()
        self.result = self._fit(ego)
        if self.result['status'] in ('both', 'one'):
            self.detected_frames += 1
        return self.result

    def _fit(self, ego):
        yaw = math.radians(ego['yaw'])
        hx, hy = math.cos(yaw), math.sin(yaw)
        local = []
        for _, x, y in self.candidates:
            dx, dy = x - ego['x'], y - ego['y']
            a, l = dx * hx + dy * hy, dx * hy - dy * hx          # 앞, 왼쪽
            if self.window[0] <= a <= self.window[1] and abs(l) <= self.lateral:
                local.append((a, l))
        shown = [self._world(ego, a, l) for a, l in local[::max(1, len(local) // 500)]]
        if len(local) < 12:
            return dict(status='none', points=shown, boundaries=[])
        low, step = -self.lateral, .1
        hist = [0] * int(2 * self.lateral / step + 1)
        for _, l in local:
            hist[min(len(hist) - 1, int((l - low) / step))] += 1
        dens = [sum(hist[i + k] * w for k, w in ((-2, .25), (-1, .6), (0, 1.), (1, .6), (2, .25)) if 0 <= i + k < len(hist))
                for i in range(len(hist))]
        peaks = sorted(((d, low + (i + .5) * step) for i, d in enumerate(dens)
                        if d >= 6 and (i == 0 or dens[i - 1] <= d) and (i + 1 == len(dens) or dens[i + 1] < d)), reverse=True)
        chosen = []
        for _, l0 in peaks:
            if all(abs(l0 - c) >= .25 for c in chosen):
                chosen.append(l0)
        # 횡단보도는 밝은 점과 후보가 많다. 후보 선택만 일괄 계산하고
        # 회귀에 쓰는 원래 점과 덧셈 순서는 보존한다.
        dense = np is not None and len(local) * len(chosen) >= 1800
        if dense:
            ahead, side = np.asarray(local, dtype=np.float64).T
        lines = []
        for l0 in chosen:
            if dense:
                band = [local[i] for i in np.flatnonzero(np.abs(side - l0) <= .2).tolist()]
            else:
                band = [(a, l) for a, l in local if abs(l - l0) <= .2]
            for _ in range(2):
                if len(band) < 10:
                    break
                n = len(band)
                ma, ml = sum(a for a, _ in band) / n, sum(l for _, l in band) / n
                var = sum((a - ma) ** 2 for a, _ in band)
                slope = 0. if var < 1e-6 else sum((a - ma) * (l - ml) for a, l in band) / var
                slope = max(-.15, min(.15, slope))
                if dense:
                    mask = np.abs(side - (ml + slope * (ahead - ma))) <= .15
                    band = [local[i] for i in np.flatnonzero(mask).tolist()]
                else:
                    band = [(a, l) for a, l in local if abs(l - (ml + slope * (a - ma))) <= .15]
            if len(band) < 10:
                continue
            along = sorted(a for a, _ in band)
            if along[-1] - along[0] < 6.:                          # 횡단보도 줄무늬(4 m) 제외
                continue
            gaps = max(b - a for a, b in zip(along, along[1:]))
            n = len(band)
            ma, ml = sum(a for a, _ in band) / n, sum(l for _, l in band) / n
            var = sum((a - ma) ** 2 for a, _ in band)
            slope = 0. if var < 1e-6 else max(-.15, min(.15, sum((a - ma) * (l - ml) for a, l in band) / var))
            offset = ml - slope * ma                               # a = 0에서의 횡위치
            lines.append(dict(offset=offset, slope=slope, a0=along[0], a1=along[-1], points=n,
                              dashed=gaps > 2.5))
        lines.sort(key=lambda line: line['offset'])
        # 0.25~0.45 m 간격의 두 줄은 이중 중앙선 한 개로 묶는다.
        merged = []
        for line in lines:
            if merged and line['offset'] - merged[-1]['offset'] < .45:
                prev = merged.pop()
                line = dict(line, offset=(line['offset'] + prev['offset']) / 2, slope=(line['slope'] + prev['slope']) / 2,
                            a0=min(line['a0'], prev['a0']), a1=max(line['a1'], prev['a1']), double=True, dashed=False)
            merged.append(line)
        at = 5.
        left = [m for m in merged if m['offset'] + m['slope'] * at > .4]
        right = [m for m in merged if m['offset'] + m['slope'] * at < -.4]
        boundaries = [dict(p=[self._world(ego, m['a0'], m['offset'] + m['slope'] * m['a0']),
                              self._world(ego, m['a1'], m['offset'] + m['slope'] * m['a1'])],
                           kind='center' if m.get('double') else 'dashed' if m['dashed'] else 'solid',
                           points=m['points']) for m in merged]
        if not left and not right:
            return dict(status='none', points=shown, boundaries=boundaries)
        near_left = min(left, key=lambda m: m['offset'] + m['slope'] * at) if left else None
        near_right = max(right, key=lambda m: m['offset'] + m['slope'] * at) if right else None
        if near_left and near_right:
            c0 = (near_left['offset'] + near_right['offset']) / 2
            c1 = (near_left['slope'] + near_right['slope']) / 2
            width = (near_left['offset'] - near_right['offset']) + (near_left['slope'] - near_right['slope']) * at
            status = 'both'
            if not 2.6 <= width <= 4.2:
                return dict(status='none', points=shown, boundaries=boundaries)
        else:
            side = near_left or near_right
            sign = -1 if near_left else 1
            c0, c1, width, status = side['offset'] + sign * self.width_prior / 2, side['slope'], None, 'one'
        if self.smooth is None:
            self.smooth = [c0, c1]
        else:
            self.smooth = [.7 * self.smooth[0] + .3 * c0, .7 * self.smooth[1] + .3 * c1]
        c0, c1 = self.smooth
        return dict(status=status, points=shown, boundaries=boundaries, width_m=None if width is None else round(width, 2),
                    offset_m=round(-c0, 3), pose=dict(x=ego['x'], y=ego['y'], yaw=ego['yaw']), c0=c0, c1=c1,
                    center=[self._world(ego, a, c0 + c1 * a) for a in (0., 18.)],
                    left=None if not near_left else near_left['offset'], right=None if not near_right else near_right['offset'])

    @staticmethod
    def _world(ego, a, l):
        yaw = math.radians(ego['yaw'])
        hx, hy = math.cos(yaw), math.sin(yaw)
        return [round(ego['x'] + a * hx + l * hy, 2), round(ego['y'] + a * hy - l * hx, 2)]

    def view(self):
        return {k: v for k, v in self.result.items() if k not in ('pose', 'c0', 'c1')}


def paint_override(keeper, detection, max_shift=1., reach=(0., 18.)):
    """주행 연결: 도색으로 찾은 내 차로 중심을 경로 보정 목표로 쓴다(흐름 차선 목표보다 우선)."""
    if detection.get('status') not in ('both', 'one'):
        return 0
    pose = detection['pose']
    yaw = math.radians(pose['yaw'])
    hx, hy = math.cos(yaw), math.sin(yaw)
    used = 0
    for i, p in enumerate(keeper.base):
        dx, dy = p['x'] - pose['x'], p['y'] - pose['y']
        a = dx * hx + dy * hy
        if not reach[0] <= a <= reach[1]:
            continue
        ryaw = math.radians(p['yaw'])
        dot = math.cos(ryaw) * hx + math.sin(ryaw) * hy
        if dot < math.cos(math.radians(10.)):
            continue
        l = dx * hy - dy * hx
        shift = detection['c0'] + detection['c1'] * a - l
        if abs(shift) > max_shift:
            continue
        keeper.target[i], keeper.kind[i] = shift, 'paint'
        used += 1
    return used
