"""흐름 차선(Flow Lanes): 다른 차량이 LiDAR에 남긴 이동 흔적을 쌓아 차로를 추론한다.

이 시연 맵의 차선 도색은 CARLA 화면에만 그린 디버그 선이라 LiDAR 반사점이 없다. 노면도 완전히
평평하고, ray_cast LiDAR의 반사 강도는 거리만 반영한다(exp(-a·d)). 그래서 도색을 찾지 않는다.
도로를 실제로 지나간 차들의 궤적을 방향과 함께 쌓아(퇴적) 차로 중심·진행 방향·중앙선을 추론한다.

입력: LiDAR 추적 후보(상자·속도)와 자기 차량 위치(시뮬레이터 자기 상태)뿐이다.
쓰지 않는 것: 지도 차선, 카메라, actor ID·종류, 정답 위치. 기본은 표시·경고만 하고, LaneFollow를 켜면
직선 구간에서 차로 안 좌우 위치를 정하는 데만 쓴다(갈 길은 지도 경로가 정한다).
사전지식: 우측통행, 국내 도시부 차로 폭(3.0~3.5 m의 가운데 값 3.25 m), 승용차 폭 1.8 m.
지도 정답 비교는 LaneTruth(평가 전용)에서만 하고, 그 결과를 추론에 되돌려 쓰지 않는다.

처리 순서
1. 같이 움직이는 조각 상자를 한 물체로 묶고(공동 운명), 보이는 면 쪽 치우침을 보정한다.
2. 1.2초 이상 한 방향으로 꾸준히 움직인 물체의 이동 구간만 방향과 함께 쌓는다(퇴적).
3. 쌓인 흔적의 진행 방향 봉우리 → 도로 축, 횡방향 밀도 봉우리 → 차로 중심.
4. 반대 방향 흐름 사이 → 중앙선. 한쪽만 보이면 우측통행 규칙으로 추정, 위치가 둘 이상이면 후보로 남긴다.
5. 두 도로 띠가 겹치는 곳 → 흐름 교차 구역. 지금 움직이는 물체가 반대 방향 차로·중앙선 위에 있으면 경고한다.
"""
import argparse
from collections import deque
from itertools import combinations
import json
import math
from pathlib import Path
from statistics import median

LANE_WIDTH_PRIOR_M = 3.25
CAR_WIDTH_M = 1.8
HEAT_CELL_M = 1.
PIECE_M = .5
COS25 = math.cos(math.radians(25.))


def left_of(hx, hy):
    """CARLA 평면(x 동쪽, y 남쪽)에서 진행 방향의 왼쪽 단위 벡터."""
    return hy, -hx


def heading_deg(hx, hy):
    return math.degrees(math.atan2(hy, hx)) % 360.


def angle_gap(a, b):
    return abs((a - b + 180.) % 360. - 180.)


def measure(track, sensor_xy):
    """추적 상자를 진행 방향 좌표로 잰다. 먼 면이 덜 보인 차는 중심을 보이지 않는 쪽으로 옮긴다.

    LiDAR는 센서를 향한 면만 맞힌다. 실제 기록에서 가까운 면은 안정적이었지만 먼 면은 약 0.2 m
    짧게 잡혀 상자 중심이 센서 쪽으로 치우쳤다. 그래서 승용차로 볼 수 있는 상자(옆면 길이 2.5 m
    이상이거나 폭이 1.2 m 이상 보임)는 가까운 면에서 승용차 폭의 절반만큼 반대쪽을 중심으로 본다.
    폭이 좁게만 보이는 오토바이 크기 상자는 보정하지 않는다.
    """
    vx, vy = track.get('vx') or 0., track.get('vy') or 0.
    speed = math.hypot(vx, vy)
    if speed < 1e-6:
        return None
    hx, hy = vx / speed, vy / speed
    lo, hi = track['lo'], track['hi']
    corners = ((lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1]))
    along = [x * hx + y * hy for x, y in corners]
    side = [x * hy - y * hx for x, y in corners]
    a0, a1, s0, s1 = min(along), max(along), min(side), max(side)
    length, width = a1 - a0, s1 - s0
    sensor = sensor_xy[0] * hy - sensor_xy[1] * hx
    center, corrected = (s0 + s1) / 2, 0.
    if width < CAR_WIDTH_M and (length >= 2.5 or width >= 1.2):
        if sensor < s0:
            corrected = s0 + CAR_WIDTH_M / 2 - center
        elif sensor > s1:
            corrected = s1 - CAR_WIDTH_M / 2 - center
    center += corrected
    a = (a0 + a1) / 2
    return dict(x=a * hx + center * hy, y=a * hy - center * hx, hx=hx, hy=hy, speed=speed,
                length=length, width=width, corrected_m=corrected)


def common_fate(tracks, gap_m=1.2, speed_gap_m_s=1.5):
    """가까이서 같은 속도로 움직이는 조각 상자를 한 물체로 묶는다(공동 운명 원리).

    눈 필터를 켠 실측에서 차 한 대가 여러 조각으로 잡혀 폭 0.55 m 미만 조각이 40%를 넘었다.
    """
    items = []
    for track in tracks:
        if (not track.get('observed') or (track.get('age_s') or 0.) > .15 or not track.get('velocity_confirmed')
                or track.get('hits', 0) < 3 or math.hypot(track.get('vx') or 0., track.get('vy') or 0.) < 1.5):
            continue
        items.append(track)
    parent = list(range(len(items)))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i, j in combinations(range(len(items)), 2):
        a, b = items[i], items[j]
        dx = max(0., a['lo'][0] - b['hi'][0], b['lo'][0] - a['hi'][0])
        dy = max(0., a['lo'][1] - b['hi'][1], b['lo'][1] - a['hi'][1])
        if math.hypot(dx, dy) <= gap_m and math.hypot(a['vx'] - b['vx'], a['vy'] - b['vy']) <= speed_gap_m_s:
            parent[root(i)] = root(j)
    groups = {}
    for i, track in enumerate(items):
        groups.setdefault(root(i), []).append(track)
    merged = []
    for members in groups.values():
        lo = [min(m['lo'][k] for m in members) for k in range(3)]
        hi = [max(m['hi'][k] for m in members) for k in range(3)]
        if len(members) > 1 and max(hi[0] - lo[0], hi[1] - lo[1]) > 7.5:
            parts = [[m] for m in members]
        else:
            parts = [members]
        for part in parts:
            weights = [max(.05, (m['hi'][0] - m['lo'][0]) * (m['hi'][1] - m['lo'][1])) + .1 for m in part]
            total = sum(weights)
            merged.append(dict(id=min(m['id'] for m in part), parts=len(part),
                               lo=[min(m['lo'][k] for m in part) for k in range(3)],
                               hi=[max(m['hi'][k] for m in part) for k in range(3)],
                               vx=sum(w * m['vx'] for w, m in zip(weights, part)) / total,
                               vy=sum(w * m['vy'] for w, m in zip(weights, part)) / total,
                               hits=max(m.get('hits', 0) for m in part)))
    return merged


def steady(history, now, hx, hy):
    """1.2초 동안 한 방향으로 꾸준히 이동한 후보만 차로 증거로 쓴다(벽 끝·잡음 상자 제외)."""
    recent = [p for p in history if now - p[0] <= 1.2]
    if len(recent) < 4:
        return False
    dx, dy = recent[-1][1] - recent[0][1], recent[-1][2] - recent[0][2]
    net, elapsed = math.hypot(dx, dy), recent[-1][0] - recent[0][0]
    if net < 1. or elapsed < .25 or net / elapsed < 1.2:
        return False
    walked = sum(math.dist(p[1:3], q[1:3]) for p, q in zip(recent, recent[1:]))
    if walked <= 0. or net / walked < .7:
        return False
    return (dx * hx + dy * hy) / net >= math.cos(math.radians(35.))


def along_segments(values, gap=6., minimum=3.):
    if not values:
        return []
    segments, start, prev = [], values[0], values[0]
    for v in values[1:]:
        if v - prev > gap:
            if prev - start >= minimum:
                segments.append((start, prev))
            start = v
        prev = v
    if prev - start >= minimum:
        segments.append((start, prev))
    return segments


def merge_intervals(intervals):
    merged = []
    for a0, a1 in sorted(intervals):
        if merged and a0 <= merged[-1][1] + 1.:
            merged[-1] = (merged[-1][0], max(merged[-1][1], a1))
        else:
            merged.append((a0, a1))
    return merged


def subtract(intervals, cut):
    result = []
    for a0, a1 in intervals:
        if cut[1] <= a0 or cut[0] >= a1:
            result.append((a0, a1))
            continue
        if cut[0] - a0 >= 1.:
            result.append((a0, cut[0]))
        if a1 - cut[1] >= 1.:
            result.append((cut[1], a1))
    return result


def lateral_peaks(points, bin_m=.1, sigma=.2):
    """(횡위치, 종위치, 길이, 후보 ID) 흔적에서 횡방향 밀도 봉우리를 찾는다."""
    low = min(p[0] for p in points) - .8
    count = int((max(p[0] for p in points) + .8 - low) / bin_m) + 1
    hist = [0.] * count
    for l, _, w, _ in points:
        hist[min(count - 1, int((l - low) / bin_m))] += w
    radius = int(3 * sigma / bin_m)
    kernel = [math.exp(-.5 * (k * bin_m / sigma) ** 2) for k in range(-radius, radius + 1)]
    density = [sum(hist[i + k] * kernel[k + radius] for k in range(-radius, radius + 1) if 0 <= i + k < count)
               for i in range(count)]
    top = max(density)
    candidates = []
    for i, d in enumerate(density):
        if d < .3 * top or (i and density[i - 1] > d) or (i + 1 < count and density[i + 1] >= d):
            continue
        candidates.append((d, low + (i + .5) * bin_m))
    chosen = []
    for _, l in sorted(candidates, reverse=True):
        if all(abs(l - c) >= 1.6 for c in chosen):
            chosen.append(l)
    peaks = []
    for l0 in chosen:
        band = [p for p in points if abs(p[0] - l0) <= .9]
        support = sum(p[2] for p in band)
        core = [p for p in band if abs(p[0] - l0) <= .6]
        # 차로 하나를 세우려면 흔적 5 m 이상, 차 한 대뿐이면 10 m 이상이 필요하다.
        if support < (10. if len({p[3] for p in band}) < 2 else 5.) or not core:
            continue
        segments = along_segments(sorted(p[1] for p in band))
        if not segments:
            continue
        peaks.append(dict(l=sum(p[0] * p[2] for p in core) / sum(p[2] for p in core),
                          support=support, ids={p[3] for p in band}, segments=segments))
    return peaks


def point_in_polygon(x, y, polygon):
    inside = False
    for (x0, y0), (x1, y1) in zip(polygon, polygon[1:] + polygon[:1]):
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            inside = not inside
    return inside


class FlowLanes:
    """LiDAR 추적 후보의 이동 흔적 → 방향 흐름 → 도로 축 → 차로·중앙선·교차 구역."""

    def __init__(self, *, lane_width_prior=LANE_WIDTH_PRIOR_M, min_speed=2., visible_face=True,
                 extract_period_s=1., log_path=None):
        self.width_prior = lane_width_prior
        self.min_speed = min_speed
        self.visible_face = visible_face
        self.extract_period_s = extract_period_s
        self.samples = []          # (t, x, y, ux, uy, 길이, 후보 ID, 방위각)
        self.heat = {}             # 1 m 칸 → [길이, 길이·ux, 길이·uy]
        self.state = {}            # 흐름 물체 ID → 최근 위치·속도·마지막 퇴적 지점
        self.next_id = 0
        self.current = []
        self.last_t = None
        self.last_extract = -math.inf
        self.geometry = dict(groups=[], junctions=[], conflicts=[])
        self.payload_cache = None
        self.counters = dict(updates=0, candidates=0, sized_moving=0, steady=0, deposits=0, corrected=0, merged=0)
        self.first_lane_s = None
        self.memory = None
        self.log = Path(log_path).open('w', encoding='utf-8') if log_path else None

    # ------------------------------------------------------------------ 입력
    def preload(self, run):
        """흔적 기억: 이전 주행에서 저장한 LiDAR 추적 입력을 다시 쌓아 출발부터 차로를 쓴다.

        이전 주행의 흔적도 LiDAR 추적 후보에서 나온 것이며 지도 차선은 쓰지 않는다. 이번 주행의 기록과
        섞이지 않도록 기억을 쌓는 동안에는 입력 기록 파일에 쓰지 않는다.
        """
        source = Path(run) / 'flow-lanes-input.jsonl'
        log, self.log = self.log, None
        try:
            for line in source.open(encoding='utf-8'):
                row = json.loads(line)
                if row['t'] < 0:
                    continue
                tracks = [dict(id=r[0], lo=r[1:4], hi=r[4:7], vx=r[7], vy=r[8], hits=r[9], observed=bool(r[10]),
                               age_s=r[11], velocity_confirmed=bool(r[12])) for r in row['tracks']]
                self.observe(row['t'], tracks, row['sensor'])
        finally:
            self.log = log
        self.state, self.current = {}, []
        self.memory = dict(source=Path(run).name, samples=len(self.samples),
                           path_m=round(sum(s[5] for s in self.samples), 1),
                           objects=len({s[6] for s in self.samples}))
        self.counters = dict.fromkeys(self.counters, 0)
        return self.memory

    def observe(self, t, tracks, sensor_xy):
        if self.last_t is not None and t <= self.last_t + 1e-6:
            return False
        self.last_t = t
        self.counters['updates'] += 1
        if self.log:
            rows = [[tr['id'], *[round(v, 3) for v in tr['lo'][:3]], *[round(v, 3) for v in tr['hi'][:3]],
                     round(tr.get('vx') or 0., 3), round(tr.get('vy') or 0., 3), tr.get('hits', 0),
                     int(bool(tr.get('observed'))), round(tr.get('age_s') or 0., 3), int(bool(tr.get('velocity_confirmed')))]
                    for tr in tracks]
            self.log.write(json.dumps(dict(t=round(t, 4), sensor=[round(sensor_xy[0], 3), round(sensor_xy[1], 3)],
                                           tracks=rows), separators=(',', ':')) + '\n')
        current, candidates = [], []
        for track in common_fate(tracks):
            m = measure(track, sensor_xy)
            if m is None:
                continue
            if not self.visible_face and m['corrected_m']:
                m['x'] -= m['corrected_m'] * m['hy']
                m['y'] += m['corrected_m'] * m['hx']
                m['corrected_m'] = 0.
            self.counters['candidates'] += 1
            sized = m['width'] >= .55 and m['length'] >= 1.2 and max(m['length'], m['width']) <= 7.5
            moving = m['speed'] >= self.min_speed
            current.append(dict(m, id=track['id'], parts=track['parts'], sized=sized, moving=moving))
            if sized and moving and track['hits'] >= 4:
                candidates.append(current[-1])
        self.current = current
        self._follow(t, candidates)
        return True

    def _follow(self, t, candidates):
        """추적 ID가 조각마다 바뀌어도 흔적이 이어지도록 예측 위치로 흐름 물체를 잇는다."""
        pairs = []
        for fid, obj in self.state.items():
            dt = t - obj['t']
            px, py = obj['x'] + obj['vx'] * dt, obj['y'] + obj['vy'] * dt
            gate = 1.5 + .5 * math.hypot(obj['vx'], obj['vy']) * dt
            for k, c in enumerate(candidates):
                distance = math.hypot(c['x'] - px, c['y'] - py)
                if distance <= gate and c['hx'] * obj['vx'] + c['hy'] * obj['vy'] > 0.:
                    pairs.append((distance, fid, k))
        assigned, used = {}, set()
        for _, fid, k in sorted(pairs):
            if k not in assigned and fid not in used:
                assigned[k] = fid
                used.add(fid)
        for k, c in enumerate(candidates):
            fid = assigned.get(k)
            if fid is None:
                self.next_id += 1
                fid = self.next_id
                self.state[fid] = dict(history=deque(maxlen=16), anchor=None)
            obj = self.state[fid]
            obj.update(t=t, x=c['x'], y=c['y'], vx=c['speed'] * c['hx'], vy=c['speed'] * c['hy'])
            obj['history'].append((t, c['x'], c['y']))
            self.counters['sized_moving'] += 1
            if not steady(obj['history'], t, c['hx'], c['hy']):
                obj['anchor'] = None
                continue
            self.counters['steady'] += 1
            if c['corrected_m']:
                self.counters['corrected'] += 1
            if c['parts'] > 1:
                self.counters['merged'] += 1
            anchor, obj['anchor'] = obj['anchor'], (t, c['x'], c['y'])
            if anchor is not None and t - anchor[0] <= .6:
                self._deposit(anchor[1:], (c['x'], c['y']), fid, t, (c['hx'], c['hy']))
        self.state = {fid: obj for fid, obj in self.state.items() if t - obj['t'] <= .6}

    def _deposit(self, p0, p1, track_id, t, heading):
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        length = math.hypot(dx, dy)
        if length < .05 or length > 4.:
            return
        ux, uy = dx / length, dy / length
        # 멈추는 차의 상자가 뒤로 흔들린 조각(실측 0.05~0.26 m)은 흐름으로 쌓지 않는다.
        if ux * heading[0] + uy * heading[1] < math.cos(math.radians(45.)):
            return
        degree = heading_deg(ux, uy)
        pieces = max(1, math.ceil(length / PIECE_M))
        w = length / pieces
        for k in range(pieces):
            f = (k + .5) / pieces
            x, y = p0[0] + dx * f, p0[1] + dy * f
            self.samples.append((t, x, y, ux, uy, w, track_id, degree))
            cell = self.heat.setdefault((math.floor(x / HEAT_CELL_M), math.floor(y / HEAT_CELL_M)), [0., 0., 0.])
            cell[0] += w
            cell[1] += w * ux
            cell[2] += w * uy
        self.counters['deposits'] += 1

    # ------------------------------------------------------------------ 추론
    def _families(self):
        hist = [0.] * 36
        for s in self.samples:
            hist[int(s[7] // 10.) % 36] += s[5]
        smooth = [sum(hist[(b + k) % 36] * c for k, c in zip(range(-2, 3), (1, 2, 3, 2, 1))) / 9. for b in range(36)]
        peaks = []
        for b in range(36):
            v = smooth[b]
            if v <= 0. or v <= smooth[(b - 1) % 36] or v < smooth[(b + 1) % 36]:
                continue
            mass = sum(hist[(b + k) % 36] for k in range(-2, 3))
            if mass >= 6.:
                peaks.append((mass, b * 10. + 5.))
        families = []
        for _, center in sorted(peaks, reverse=True):
            if any(angle_gap(center, f['deg']) < 40. for f in families):
                continue
            members = [s for s in self.samples if angle_gap(s[7], center) <= 25.]
            sx, sy = sum(s[5] * s[3] for s in members), sum(s[5] * s[4] for s in members)
            norm = math.hypot(sx, sy)
            if norm < 1e-6:
                continue
            hx, hy = sx / norm, sy / norm
            degree = heading_deg(hx, hy)
            members = [s for s in self.samples if angle_gap(s[7], degree) <= 25.]
            mass, ids = sum(s[5] for s in members), {s[6] for s in members}
            # 차 한 대가 차로를 바꾸며 비스듬히 지난 짧은 흔적(실측 약 8 m)은 도로 방향으로 보지 않는다.
            if len(ids) < 2 and mass < 10.:
                continue
            families.append(dict(deg=degree, hx=hx, hy=hy, samples=members, mass=mass, ids=ids))
        return families

    def extract(self, now=None):
        families = self._families()
        groups = []
        for family in sorted(families, key=lambda f: -f['mass']):
            axis = family['deg'] % 180.
            for group in groups:
                if abs((axis - group['axis'] + 90.) % 180. - 90.) <= 15.:
                    group['families'].append(family)
                    break
            else:
                groups.append(dict(axis=axis, hx=family['hx'], hy=family['hy'], families=[family]))
        conflicts = []
        for group in groups:
            hx, hy = group['hx'], group['hy']
            candidates = []
            for family in group['families']:
                sign = 1 if family['hx'] * hx + family['hy'] * hy > 0 else -1
                points = [(s[1] * hy - s[2] * hx, s[1] * hx + s[2] * hy, s[5], s[6]) for s in family['samples']]
                for peak in lateral_peaks(points):
                    candidates.append(dict(peak, dir=sign, kind='observed'))
            # 같은 횡위치에 반대 방향 흔적이 겹치면, 더 많은 차량이 지나간 쪽을 차로로 본다.
            kept = []
            for lane in sorted(candidates, key=lambda c: (-len(c['ids']), -c['support'])):
                rival = next((k for k in kept if k['dir'] != lane['dir'] and abs(k['l'] - lane['l']) < .5 * self.width_prior), None)
                if rival is not None:
                    conflicts.append(dict(lane, group=group, against=rival))
                else:
                    kept.append(lane)
            group.update(self._layout(kept))
            group['span'] = merge_intervals([seg for lane in kept for seg in lane['segments']])
        junctions = []
        for g1, g2 in combinations(groups, 2):
            if abs((g1['axis'] - g2['axis'] + 90.) % 180. - 90.) < 30. or not g1['lanes'] or not g2['lanes']:
                continue
            corners = [self._solve(g1, l1, g2, l2) for l1, l2 in (
                (g1['corridor'][0], g2['corridor'][0]), (g1['corridor'][1], g2['corridor'][0]),
                (g1['corridor'][1], g2['corridor'][1]), (g1['corridor'][0], g2['corridor'][1]))]
            cx, cy = sum(p[0] for p in corners) / 4, sum(p[1] for p in corners) / 4
            if all(any(a0 - 8. <= cx * g['hx'] + cy * g['hy'] <= a1 + 8. for a0, a1 in g['span']) for g in (g1, g2)):
                junctions.append(dict(corners=corners, groups=(g1, g2)))
        self.geometry = dict(groups=groups, junctions=junctions, conflicts=conflicts)
        if self.first_lane_s is None and any(l['kind'] == 'observed' for g in groups for l in g['lanes']):
            self.first_lane_s = now
        self.payload_cache = None
        return self.geometry

    def _layout(self, kept):
        width_prior = self.width_prior
        ordered = sorted(kept, key=lambda lane: lane['l'])
        gaps = []
        for a, b in zip(ordered, ordered[1:]):
            gap = b['l'] - a['l']
            k = max(1, round(gap / width_prior))
            if abs(gap / k - width_prior) <= .6:
                gaps.append(gap / k)
        width = min(3.9, max(2.7, median(gaps))) if gaps else width_prior
        lanes = [dict(lane) for lane in kept]
        positive = sorted(lane['l'] for lane in kept if lane['dir'] > 0)
        negative = sorted(lane['l'] for lane in kept if lane['dir'] < 0)
        centers, layout = [], 'single'

        def fill_between(a, b, direction):
            gap = b - a
            k = max(1, round(gap / width))
            for j in range(1, k):
                lanes.append(dict(l=a + j * gap / k, dir=direction, kind='inferred' if direction else 'unobserved',
                                  ids=set(), support=0., segments=[]))

        for side in (positive, negative):
            for a, b in zip(side, side[1:]):
                fill_between(a, b, 1 if side is positive else -1)
        if positive and negative:
            inner_p, inner_n = positive[-1], negative[0]
            gap = inner_n - inner_p
            if gap < .5 * width:
                layout = 'conflict'
            else:
                k = max(1, round(gap / width))
                step = gap / k
                # 우측통행: 기준 방향 차로는 중앙선 오른쪽(작은 횡위치), 반대 방향은 왼쪽.
                options = []
                for j in range(k):
                    imbalance = abs((len(positive) + j) - (len(negative) + k - 1 - j))
                    options.append((imbalance, j))
                best = min(o[0] for o in options)
                chosen = [j for imbalance, j in options if imbalance == best]
                status = 'certain' if k == 1 else 'likely' if len(chosen) == 1 else 'candidate'
                layout = 'two-way'
                for j in chosen:
                    centers.append(dict(l=inner_p + (j + .5) * step, status=status))
                for i in range(1, k):
                    direction = 0
                    if len(chosen) == 1:
                        direction = 1 if i <= chosen[0] else -1
                    lanes.append(dict(l=inner_p + i * step, dir=direction,
                                      kind='inferred' if direction else 'unobserved', ids=set(), support=0., segments=[]))
        elif positive:
            centers.append(dict(l=positive[-1] + width / 2, status='rule'))
            lanes.append(dict(l=positive[-1] + width, dir=-1, kind='inferred', ids=set(), support=0., segments=[]))
        elif negative:
            centers.append(dict(l=negative[0] - width / 2, status='rule'))
            lanes.append(dict(l=negative[0] - width, dir=1, kind='inferred', ids=set(), support=0., segments=[]))
        lanes.sort(key=lambda lane: lane['l'])
        center_values = [c['l'] for c in centers]
        dividers = []
        for a, b in zip(lanes, lanes[1:]):
            boundary = (a['l'] + b['l']) / 2
            if any(abs(boundary - c) < .3 for c in center_values):
                continue
            sure = a['kind'] == b['kind'] == 'observed' and a['dir'] == b['dir']
            dividers.append(dict(l=boundary, kind='divider' if sure else 'uncertain'))
        corridor = (lanes[0]['l'] - width / 2, lanes[-1]['l'] + width / 2) if lanes else (0., 0.)
        return dict(width=width, lanes=lanes, centers=centers, dividers=dividers, corridor=corridor, layout=layout)

    @staticmethod
    def _solve(g1, l1, g2, l2):
        # 두 도로 좌표계의 왼쪽 축 성분이 각각 l1, l2인 점.
        ax, ay = left_of(g1['hx'], g1['hy'])
        bx, by = left_of(g2['hx'], g2['hy'])
        det = ax * by - ay * bx
        return ((l1 * by - ay * l2) / det, (ax * l2 - l1 * bx) / det)

    def _clip(self, group, l, intervals):
        """교차 구역(두 도로 띠가 겹치는 곳) 안쪽은 차선을 그리지 않는다."""
        hx, hy = group['hx'], group['hy']
        lx, ly = left_of(hx, hy)
        for junction in self.geometry['junctions']:
            other = junction['groups'][1] if junction['groups'][0] is group else junction['groups'][0] \
                if junction['groups'][1] is group else None
            if other is None:
                continue
            ox, oy = left_of(other['hx'], other['hy'])
            alpha, beta = hx * ox + hy * oy, l * (lx * ox + ly * oy)
            if abs(alpha) < 1e-6:
                continue
            c0, c1 = sorted(((other['corridor'][0] - beta) / alpha, (other['corridor'][1] - beta) / alpha))
            intervals = subtract(intervals, (c0, c1))
        return intervals

    @staticmethod
    def _world(group, l, a):
        hx, hy = group['hx'], group['hy']
        # 평가가 cm 미만 오차를 0으로 뭉개지 않도록 mm 단위로 보낸다.
        return [round(a * hx + l * hy, 3), round(a * hy - l * hx, 3)]

    # ------------------------------------------------------------------ 출력
    def view(self, now, ego=None):
        if now - self.last_extract >= self.extract_period_s:
            self.last_extract = now
            self.extract(now)
        if self.payload_cache is None:
            self.payload_cache = self._geometry_payload(now)
        payload = dict(self.payload_cache)
        payload['alerts'] = self.alerts()
        payload['ego'] = self.ego_lane(ego) if ego else None
        return payload

    def _geometry_payload(self, now):
        lanes, centers, dividers, conflicts = [], [], [], []
        stats = dict(vehicles=len({s[6] for s in self.samples}), path_m=round(sum(s[5] for s in self.samples), 1),
                     roads=sum(1 for g in self.geometry['groups'] if g['lanes']), lanes_observed=0, lanes_inferred=0,
                     lanes_unobserved=0,
                     centers_certain=0, centers_rule=0, centers_candidate=0, widths=[])
        for group in self.geometry['groups']:
            stats['widths'].append(round(group['width'], 2))
            span = group['span']
            for lane in group['lanes']:
                stats['lanes_' + lane['kind']] += 1
                own = lane['segments'] or span
                for a0, a1 in self._clip(group, lane['l'], own):
                    degree = None
                    if lane['dir']:
                        degree = round(heading_deg(group['hx'] * lane['dir'], group['hy'] * lane['dir']))
                    lanes.append(dict(p=[self._world(group, lane['l'], a0), self._world(group, lane['l'], a1)],
                                      deg=degree, kind=lane['kind'], width=round(group['width'], 2),
                                      vehicles=len(lane['ids']), support_m=round(lane['support'], 1)))
            for center in group['centers']:
                key = 'centers_' + ('candidate' if center['status'] == 'candidate' else
                                    'rule' if center['status'] == 'rule' else 'certain')
                stats[key] += 1
                for a0, a1 in self._clip(group, center['l'], span):
                    centers.append(dict(p=[self._world(group, center['l'], a0), self._world(group, center['l'], a1)],
                                        status=center['status']))
            for divider in group['dividers']:
                for a0, a1 in self._clip(group, divider['l'], span):
                    dividers.append(dict(p=[self._world(group, divider['l'], a0), self._world(group, divider['l'], a1)],
                                         kind=divider['kind']))
        for conflict in self.geometry['conflicts']:
            group = conflict['group']
            for a0, a1 in self._clip(group, conflict['l'], conflict['segments']):
                conflicts.append(dict(p=[self._world(group, conflict['l'], a0), self._world(group, conflict['l'], a1)],
                                      width=round(group['width'], 2), vehicles=len(conflict['ids']),
                                      deg=round(heading_deg(group['hx'] * conflict['dir'], group['hy'] * conflict['dir']))))
        heat = []
        for (ix, iy), (w, sx, sy) in self.heat.items():
            if w >= .2:
                heat.append([round((ix + .5) * HEAT_CELL_M, 1), round((iy + .5) * HEAT_CELL_M, 1), round(w, 2),
                             round(heading_deg(sx, sy)), round(math.hypot(sx, sy) / w, 2)])
        heat.sort(key=lambda cell: -cell[2])
        return dict(schema=1, method='flow-lanes', updated_s=round(now, 2), heat=heat[:1500], heat_cell_m=HEAT_CELL_M,
                    lanes=lanes, centers=centers, dividers=dividers, conflicts=conflicts,
                    junctions=[[[round(x, 2), round(y, 2)] for x, y in j['corners']] for j in self.geometry['junctions']],
                    stats=stats, first_lane_s=self.first_lane_s, memory=self.memory,
                    sources=dict(input='LiDAR 추적 후보 위치·속도 + 자기 차량 위치', unused='지도 차선·카메라·물체 종류·정답 위치',
                                 prior='우측통행 · 차로 폭 사전값 %.2f m · 승용차 폭 %.1f m' % (self.width_prior, CAR_WIDTH_M)))

    def _locate(self, x, y, hx, hy):
        for group in self.geometry['groups']:
            dot = hx * group['hx'] + hy * group['hy']
            if abs(dot) < COS25 or not group['lanes']:
                continue
            a = x * group['hx'] + y * group['hy']
            if not any(a0 - 3. <= a <= a1 + 3. for a0, a1 in group['span']):
                continue
            if any(point_in_polygon(x, y, j['corners']) for j in self.geometry['junctions'] if group in j['groups']):
                return group, None, 1 if dot > 0 else -1, True
            return group, x * group['hy'] - y * group['hx'], 1 if dot > 0 else -1, False
        return None, None, 0, False

    def alerts(self):
        found = []
        for c in self.current:
            if not (c['sized'] and c['moving']):
                continue
            group, l, sign, in_junction = self._locate(c['x'], c['y'], c['hx'], c['hy'])
            if group is None or in_junction:
                continue
            half = group['width'] / 2
            lane = next((lane for lane in group['lanes'] if lane['kind'] == 'observed' and abs(l - lane['l']) <= half
                         and (len(lane['ids']) >= 2 or lane['support'] >= 15.)), None)
            if lane is not None and lane['dir'] * sign < 0:
                found.append(dict(id=c['id'], kind='wrong_way', x=round(c['x'], 2), y=round(c['y'], 2),
                                  text='역방향 차로 주행', lane_vehicles=len(lane['ids'])))
                continue
            for center in group['centers']:
                if center['status'] != 'candidate' and abs(l - center['l']) < .6:
                    found.append(dict(id=c['id'], kind='center_line', x=round(c['x'], 2), y=round(c['y'], 2),
                                      text='중앙선 위 주행'))
                    break
        return found

    def ego_lane(self, ego):
        yaw = math.radians(ego.get('yaw') or 0.)
        group, l, sign, in_junction = self._locate(ego['x'], ego['y'], math.cos(yaw), math.sin(yaw))
        if group is None:
            return dict(status='none')
        if in_junction:
            return dict(status='junction')
        lane = min(group['lanes'], key=lambda lane: abs(l - lane['l']))
        if abs(l - lane['l']) > group['width'] / 2 + .3:
            return dict(status='outside')
        return dict(status=lane['kind'], offset_m=round((l - lane['l']) * sign, 2),
                    direction_ok=lane['dir'] in (0, sign), vehicles=len(lane['ids']), width_m=round(group['width'], 2))

    def summary(self):
        payload = self._geometry_payload(self.last_t or 0.)
        result = dict(stats=payload['stats'], counters=dict(self.counters), first_lane_s=self.first_lane_s, memory=self.memory,
                      lanes=[{k: lane[k] for k in ('p', 'deg', 'kind', 'vehicles', 'support_m')} for lane in payload['lanes']],
                      centers=payload['centers'], conflicts=payload['conflicts'], junctions=payload['junctions'])
        if self.log:
            self.log.close()
            self.log = None
        return result


def offset_route(route, meters):
    """시험용 지도 위치 오차: 경로 전체를 진행 방향 왼쪽(+)으로 meters만큼 옮긴 사본."""
    shifted = []
    for p in route:
        yaw = math.radians(p['yaw'])
        shifted.append(dict(p, x=p['x'] + meters * math.sin(yaw), y=p['y'] - meters * math.cos(yaw)))
    return shifted


def retarget(follower, route):
    """RouteFollower의 뒤 차축 경로를 바뀐 경로로 다시 만든다(점 순서·개수는 그대로)."""
    points, arc = [], [0.]
    for p in route:
        a = math.radians(p['yaw'])
        q = (p['x'] + follower.rear_x * math.cos(a), p['y'] + follower.rear_x * math.sin(a))
        if points:
            d = math.dist(q, points[-1])
            if d < 1e-8:
                continue
            arc.append(arc[-1] + d)
        points.append(q)
    follower.points, follower.arc = points, arc


class LaneFollow:
    """흐름 차선을 주행에 연결한다: 지도 경로는 갈 길(좌회전 등)만, 차로 안 좌우 위치는 흐름 차선이 정한다.

    흐름 차선이 없는 곳, 교차 구역 안, 회전 중인 경로, 지도와 1 m 넘게 어긋나는 곳은 지도 경로를
    그대로 쓴다. 보정이 시작·끝나는 곳은 5 m에 걸쳐 이어 붙이고, 보정량은 초당 0.4 m 이하로 바꾼다.
    """

    def __init__(self, base_route, *, max_shift_m=1., rate_m_s=.4, ramp_m=5., smooth_m=2.):
        self.base = [dict(p) for p in base_route]
        self.max_shift, self.rate, self.ramp, self.smooth = max_shift_m, rate_m_s, ramp_m, smooth_m
        n = len(self.base)
        self.target, self.applied, self.kind = [0.] * n, [0.] * n, [None] * n
        self.arc = [0.]
        for a, b in zip(self.base, self.base[1:]):
            self.arc.append(self.arc[-1] + math.hypot(b['x'] - a['x'], b['y'] - a['y']))
        self.disagreements = 0

    def plan(self, lanes):
        raw, kind = [None] * len(self.base), [None] * len(self.base)
        for i, p in enumerate(self.base):
            yaw = math.radians(p['yaw'])
            hx, hy = math.cos(yaw), math.sin(yaw)
            group, l, sign, in_junction = lanes._locate(p['x'], p['y'], hx, hy)
            # 회전이 시작된 경로 점(도로 축과 10° 넘게 틀어짐)은 지도 경로를 그대로 쓴다.
            if group is None or in_junction or abs(hx * group['hx'] + hy * group['hy']) < math.cos(math.radians(10.)):
                continue
            lane = min(group['lanes'], key=lambda lane: abs(l - lane['l']))
            if abs(l - lane['l']) > group['width'] / 2:
                continue
            shift = (lane['l'] - l) * sign      # 경로 진행 방향 왼쪽이 +
            if abs(shift) > self.max_shift:
                kind[i] = 'disagree'
                continue
            raw[i], kind[i] = shift, lane['kind']
        self.disagreements = sum(k == 'disagree' for k in kind)
        # 보정이 없는 점까지의 경로 거리: 보정 구간 양 끝을 ramp_m에 걸쳐 0으로 잇는다.
        far = [math.inf] * len(raw)
        last = None
        for i in range(len(raw)):
            if raw[i] is None:
                last = self.arc[i]
            far[i] = math.inf if last is None else self.arc[i] - last
        last = None
        for i in reversed(range(len(raw))):
            if raw[i] is None:
                last = self.arc[i]
            if last is not None:
                far[i] = min(far[i], last - self.arc[i])
        for i in range(len(raw)):
            if raw[i] is None:
                self.target[i] = 0.
                continue
            window = [raw[j] for j in range(len(raw)) if raw[j] is not None and abs(self.arc[j] - self.arc[i]) <= self.smooth]
            self.target[i] = sum(window) / len(window) * min(1., far[i] / self.ramp)
        self.kind = kind

    def step(self, dt):
        limit = self.rate * dt
        for i, (target, applied) in enumerate(zip(self.target, self.applied)):
            self.applied[i] = applied + max(-limit, min(limit, target - applied))

    def apply(self, route):
        for p, base, shift in zip(route, self.base, self.applied):
            yaw = math.radians(base['yaw'])
            p['x'], p['y'] = base['x'] + shift * math.sin(yaw), base['y'] - shift * math.cos(yaw)

    def at(self, index):
        i = max(0, min(len(self.base) - 1, index))
        return dict(kind=self.kind[i], shift_m=round(self.applied[i], 3), target_m=round(self.target[i], 3),
                    active=self.kind[i] not in (None, 'disagree') and abs(self.applied[i]) + abs(self.target[i]) > 0.)

    def map_route(self, index):
        return [[round(p['x'], 2), round(p['y'], 2)] for p in self.base[max(0, index - 12):index + 160:3]]


class LaneTruth:
    """평가 전용: CARLA 지도의 차로 중심과 중앙선. 흐름 차선 추론에는 넘기지 않는다."""

    def __init__(self, lanes, centers):
        self.lanes = [tuple(p) for p in lanes]       # (x, y, hx, hy, 폭, road_id, lane_id)
        self.centers = [tuple(p) for p in centers]   # (x, y, hx, hy)
        self.cache = {}

    @classmethod
    def from_map(cls, road_map, roi, step=1.):
        import carla
        lanes, centers = [], []
        for wp in road_map.generate_waypoints(step):
            if wp.lane_type != carla.LaneType.Driving or wp.is_junction:
                continue
            location = wp.transform.location
            if not (roi[0] < location.x < roi[1] and roi[2] < location.y < roi[3]):
                continue
            yaw = math.radians(wp.transform.rotation.yaw)
            hx, hy = math.cos(yaw), math.sin(yaw)
            lanes.append((location.x, location.y, hx, hy, wp.lane_width, wp.road_id, wp.lane_id))
            if abs(wp.lane_id) == 1:
                lx, ly = left_of(hx, hy)
                centers.append((location.x + lx * wp.lane_width / 2, location.y + ly * wp.lane_width / 2, hx, hy))
        return cls(lanes, centers)

    def outline(self):
        """모니터 겹쳐보기용 지도 차로 중심선·중앙선의 양 끝점(평가 표시 전용)."""
        def ends(points):
            hx, hy = points[0][2], points[0][3]
            ordered = sorted(points, key=lambda p: p[0] * hx + p[1] * hy)
            return [[round(ordered[0][0], 2), round(ordered[0][1], 2)], [round(ordered[-1][0], 2), round(ordered[-1][1], 2)]]
        lanes, centers = {}, {}
        for p in self.lanes:
            lanes.setdefault((p[5], p[6]), []).append(p)
        for p in self.centers:
            # 이 맵의 도로는 남북·동서 직선이라 중앙선을 x 또는 y 값으로 묶는다(표시 전용 단순화).
            centers.setdefault(('x', round(p[0], 1)) if abs(p[3]) > abs(p[2]) else ('y', round(p[1], 1)), []).append(p)
        return dict(lanes=[ends(v) for v in lanes.values() if len(v) >= 2],
                    centers=[ends(v) for v in centers.values() if len(v) >= 2])

    def save(self, path):
        Path(path).write_text(json.dumps(dict(source='CARLA 지도 차로(평가 전용)', lanes=self.lanes, centers=self.centers)),
                              encoding='utf-8')

    @classmethod
    def load(cls, path):
        value = json.loads(Path(path).read_text(encoding='utf-8'))
        return cls(value['lanes'], value['centers'])

    @staticmethod
    def _grid(points):
        grid = {}
        for p in points:
            grid.setdefault((math.floor(p[0] / 2.), math.floor(p[1] / 2.)), []).append(p)
        return grid

    def _errors(self, grid, segment, direction):
        (x0, y0), (x1, y1) = segment
        length = math.hypot(x1 - x0, y1 - y0)
        if length < .5:
            return []
        hx, hy = (x1 - x0) / length, (y1 - y0) / length
        errors = []
        for k in range(int(length) + 1):
            px, py = x0 + hx * min(k, length), y0 + hy * min(k, length)
            best = None
            gx, gy = math.floor(px / 2.), math.floor(py / 2.)
            for i in (-1, 0, 1):
                for j in (-1, 0, 1):
                    for r in grid.get((gx + i, gy + j), ()):
                        dot = r[2] * hx + r[3] * hy
                        if (direction is None and abs(dot) < .9) or (direction is not None and dot * direction < .9):
                            continue
                        dx, dy = px - r[0], py - r[1]
                        if abs(dx * r[2] + dy * r[3]) > .75:
                            continue
                        lateral = abs(dx * r[3] - dy * r[2])
                        best = lateral if best is None else min(best, lateral)
            if best is not None:
                errors.append(best)
        return errors

    def lateral_error(self, x, y, yaw_deg):
        """자기 차량 중심이 같은 방향 지도 차로 중심에서 벗어난 거리(왼쪽 +). 교차로 안이면 None."""
        grid = self.cache.setdefault('lanes', self._grid(self.lanes))
        hx, hy = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
        best = None
        gx, gy = math.floor(x / 2.), math.floor(y / 2.)
        for i in (-1, 0, 1):
            for j in (-1, 0, 1):
                for r in grid.get((gx + i, gy + j), ()):
                    if r[2] * hx + r[3] * hy < .9:
                        continue
                    dx, dy = x - r[0], y - r[1]
                    if abs(dx * r[2] + dy * r[3]) > .75:
                        continue
                    lateral = dx * r[3] - dy * r[2]   # 지도 차로 진행 방향 왼쪽이 +
                    if best is None or abs(lateral) < abs(best):
                        best = lateral
        return best

    def evaluate(self, payload):
        lane_grid = self.cache.setdefault('lanes', self._grid(self.lanes))
        center_grid = self.cache.setdefault('centers', self._grid(self.centers))
        lane_rows, observed_errors = [], []
        for lane in payload['lanes']:
            if lane['deg'] is None:
                continue
            (x0, y0), (x1, y1) = lane['p']
            hx, hy = math.cos(math.radians(lane['deg'])), math.sin(math.radians(lane['deg']))
            # 그리기 순서와 진행 방향이 반대일 수 있으므로 방향 일치는 진행 방위각으로 본다.
            direction = 1 if (x1 - x0) * hx + (y1 - y0) * hy >= 0 else -1
            same = self._errors(lane_grid, lane['p'], direction)
            opposite = self._errors(lane_grid, lane['p'], -direction) if not same else []
            row = dict(kind=lane['kind'], vehicles=lane['vehicles'], points=len(same),
                       error_m=round(median(same), 3) if same else None,
                       wrong_direction=bool(not same and opposite and median(opposite) < .8))
            lane_rows.append(row)
            if lane['kind'] == 'observed':
                observed_errors.extend(same)
        center_rows = []
        for center in payload['centers']:
            errors = self._errors(center_grid, center['p'], None)
            center_rows.append(dict(status=center['status'], points=len(errors),
                                    error_m=round(median(errors), 3) if errors else None))
        covered, total, by_lane = 0, 0, {}
        observed = [lane for lane in payload['lanes'] if lane['kind'] == 'observed' and lane['deg'] is not None]
        for x, y, hx, hy, _, road, lane_id in self.lanes:
            total += 1
            hit = False
            for lane in observed:
                (x0, y0), (x1, y1) = lane['p']
                length = math.hypot(x1 - x0, y1 - y0)
                if length < .5:
                    continue
                ux, uy = (x1 - x0) / length, (y1 - y0) / length
                lx, ly = math.cos(math.radians(lane['deg'])), math.sin(math.radians(lane['deg']))
                if lx * hx + ly * hy < .9:
                    continue
                t = (x - x0) * ux + (y - y0) * uy
                if -1. <= t <= length + 1. and abs((x - x0) * uy - (y - y0) * ux) <= .9:
                    hit = True
                    break
            covered += hit
            entry = by_lane.setdefault((road, lane_id), [0, 0])
            entry[0] += hit
            entry[1] += 1
        center_known = [row['error_m'] for row in center_rows if row['status'] != 'candidate' and row['error_m'] is not None]
        return dict(scope='CARLA 지도 차로와 비교(평가 전용, 추론에는 미사용)',
                    lane_center_error_m=round(median(observed_errors), 3) if observed_errors else None,
                    lane_center_error_p90_m=round(sorted(observed_errors)[int(.9 * (len(observed_errors) - 1))], 3)
                    if observed_errors else None,
                    center_line_error_m=round(median(center_known), 3) if center_known else None,
                    candidates=[row for row in center_rows if row['status'] == 'candidate'],
                    wrong_direction_lanes=sum(row['wrong_direction'] for row in lane_rows),
                    coverage=round(covered / total, 3) if total else None,
                    map_lanes=len(by_lane), map_lanes_found=sum(1 for hit, n in by_lane.values() if hit / n >= .3),
                    lanes=lane_rows, centers=center_rows)


def replay(run, *, visible_face=True, until=None):
    """저장한 입력(flow-lanes-input.jsonl 또는 telemetry.jsonl)을 다시 넣어 같은 계산을 재현한다."""
    run = Path(run)
    lanes = FlowLanes(visible_face=visible_face)
    source = run / 'flow-lanes-input.jsonl'
    if source.is_file():
        start = None
        for line in source.open(encoding='utf-8'):
            row = json.loads(line)
            if row['t'] < 0:
                continue
            start = row['t'] if start is None else start
            if until is not None and row['t'] - start > until:
                break
            tracks = [dict(id=r[0], lo=r[1:4], hi=r[4:7], vx=r[7], vy=r[8], hits=r[9], observed=bool(r[10]),
                           age_s=r[11], velocity_confirmed=bool(r[12])) for r in row['tracks']]
            lanes.observe(row['t'], tracks, row['sensor'])
            lanes.view(row['t'] - start)
    else:
        for line in (run / 'telemetry.jsonl').open(encoding='utf-8'):
            row = json.loads(line)
            if until is not None and row['sim_s'] > until:
                break
            lanes.observe(row['sim_s'], row['tracks'], (row['ego']['x'], row['ego']['y']))
            lanes.view(row['sim_s'])
    lanes.extract(lanes.last_t)
    return lanes


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--replay', type=Path, required=True, help='results/<회차> 폴더')
    parser.add_argument('--truth', type=Path, help='평가용 지도 차로 JSON (기본: 회차 폴더의 flow-lanes-truth.json)')
    parser.add_argument('--no-visible-face', action='store_true', help='보이는 면 보정 끄기(비교용)')
    parser.add_argument('--until', type=float, help='이 시각(초)까지만 재생')
    args = parser.parse_args()
    estimator = replay(args.replay, visible_face=not args.no_visible_face, until=args.until)
    payload = estimator.view(estimator.last_t or 0.)
    report = dict(stats=payload['stats'], counters=estimator.counters, first_lane_s=estimator.first_lane_s)
    truth_path = args.truth or args.replay / 'flow-lanes-truth.json'
    if truth_path.is_file():
        report['evaluation'] = LaneTruth.load(truth_path).evaluate(payload)
    print(json.dumps(report, ensure_ascii=False, indent=1))
