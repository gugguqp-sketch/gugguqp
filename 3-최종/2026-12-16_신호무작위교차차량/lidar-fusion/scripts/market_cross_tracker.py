"""마트 T자 교차로 교차 차량 LiDAR 인식·보류 (12/16 보완, 선택 옵션 MARKET_CROSS_TRACK=1).

기존 TrafficFlow(yongam_journey.py)는 감시 구역의 점을 한 덩어리로 보고 폭 0.8~6.2 m·전후 3.2 m일 때만 속도를 계산했다.
그래서 교차 차량이 두 대 이상 함께 있거나(양 차로·같은 차로 연속) 6.2 m보다 긴 차(버스)면 판단을 건너뛰었고,
정지선을 지난 뒤에는 감시를 멈췄다.

여기서는
 1) 교차 도로와 교차로 안의 LiDAR 점(노면 위 0.3~2.3 m)을 0.5 m 격자로 묶어 물체별로 나누고,
 2) 물체마다 위치·속도를 추적해(앞뒤 끝·중심 세 값의 최소제곱 기울기 중앙값),
 3) 우리 직진 경로 띠(차폭 + 여유)에 지금 있거나 3초 안에 들어올 물체가 있으면 보류한다.
 4) 정지선을 지난 뒤에도 교차로에 들어서기 전까지 같은 판단으로 양보 정지한다(호출 쪽에서 yield_x 사용).

입력은 LiDAR 점(센서 변환 포함)과 지도 정보(정지선 위치, 교차로 범위, 교차 도로 차로 범위)뿐이다.
교차 차량의 계획·ID·속도·신호 상태는 받지 않는다.
"""
from collections import deque
import csv
import math

import numpy as np

CELL = .5                 # 격자 크기(m)
Z_BAND = (.3, 2.3)        # 노면 위 높이 범위(m). 연석·노면 반사와 신호등·간판 제외
MIN_POINTS = 4            # 물체로 보는 최소 점 수
T_ENTER = 3.0             # 이 시간 안에 우리 경로 띠에 들어올 물체가 있으면 보류(s)
MOVING = 1.0              # 이동으로 보는 속도(m/s)
HOLD_KEEP = .6            # 마지막 보류 근거 뒤 유지 시간(s)
TRACK_TTL = .45           # 이 시간 동안 안 보이면 추적 종료(s)
NEAR_PATH = 2.5           # 속도를 아직 모르는 새 물체가 경로 띠에 이만큼 가까우면 보류(m)


class Track:
    def __init__(self, tid, now, obs):
        self.id = tid
        self.hist = deque(maxlen=10)
        self.hits = 0
        self.first = now
        self.v = (0., 0.)
        self.v_ok = False
        self.add(now, obs)

    def add(self, now, obs):
        self.hist.append((now, obs))
        self.hits += 1
        self.last = now
        self.obs = obs
        self._estimate()

    def _estimate(self):
        recent = [(t, o) for t, o in self.hist if self.last - t <= .8]
        if len(recent) < 3 or recent[-1][0] - recent[0][0] < .25:
            self.v_ok = False
            return
        ts = np.array([t for t, _ in recent])
        ts = ts - ts.mean()
        denom = float((ts * ts).sum())
        if denom <= 0:
            self.v_ok = False
            return

        def slope(values):
            values = np.asarray(values, dtype=float)
            return float((ts * (values - values.mean())).sum() / denom)
        # 차의 보이는 면이 바뀌어도 흔들리지 않도록 양 끝과 중심 세 값의 기울기 중앙값을 쓴다.
        vx = float(np.median([slope([o['x0'] for _, o in recent]), slope([o['x1'] for _, o in recent]),
                              slope([o['cx'] for _, o in recent])]))
        vy = float(np.median([slope([o['y0'] for _, o in recent]), slope([o['y1'] for _, o in recent]),
                              slope([o['cy'] for _, o in recent])]))
        self.v = (vx, vy)
        self.v_ok = True

    def predicted(self, now):
        dt = now - self.last
        vx, vy = self.v if self.v_ok else (0., 0.)
        o = self.obs
        return dict(x0=o['x0']+vx*dt, x1=o['x1']+vx*dt, y0=o['y0']+vy*dt, y1=o['y1']+vy*dt,
                    cx=o['cx']+vx*dt, cy=o['cy']+vy*dt)


class CrossTracker:
    """교차 차량을 물체별로 추적해 우리 직진 경로와의 충돌 가능성으로만 보류한다. 녹색을 스스로 결정하지 않는다."""

    def __init__(self, stop, ego_half_width, *, junction=(-131.0, -116.3), lanes=(-130.3, -122.9),
                 path_margin=.6, output=None):
        self.stop_x, self.y0 = stop.x, stop.y
        self.half = ego_half_width + path_margin           # 우리 경로 띠 반폭
        self.band = (self.y0 - self.half, self.y0 + self.half)
        self.junction = junction                            # 교차로 x 범위(지도)
        self.lanes = lanes                                  # 교차 도로 두 차로 x 범위(지도)
        self.yield_x = junction[1] + .3                     # 정지선을 지난 뒤 양보 정지할 수 있는 마지막 위치(앞범퍼 x)
        self.frames = deque(maxlen=2)
        self.scans = deque(maxlen=2)                        # 호출 쪽 호환(눈 모드 전환 시 비움)
        self.tracks = {}
        self.next_id = 1
        self.last_update = -math.inf
        self.last_hold = -math.inf
        self.hold_reason = None
        self.hold_ids = []
        self.cleared = False
        self.observed = 0
        self.current = dict(estimate='unknown', motion=None)
        self.points_display = []
        self.stats = dict(updates=0, hold_updates=0, max_objects=0, max_moving=0, yield_stops=0)
        self.log = None
        if output is not None:
            self._file = (output / 'cross_tracks.csv').open('w', newline='')
            self.log = csv.writer(self._file)
            self.log.writerow(['time_s', 'id', 'x0', 'x1', 'y0', 'y1', 'points', 'hits', 'vx', 'vy', 'v_ok', 'reason'])

    # ---------------------------------------------------------------- 점 입력
    def _region(self, pts):
        x, y = pts[:, 0], pts[:, 1]
        dy = np.abs(y - self.y0)
        junction = (self.junction[0] - .5 < x) & (x < self.junction[1] + .5) & (dy < 16.)
        arms = (self.lanes[0] < x) & (x < self.lanes[1]) & (dy < 34.)
        return pts[junction | arms]

    def feed(self, now, packet, ground, ego_transform=None, ego_box=None):
        if packet is None:
            return
        if hasattr(packet, 'snow_world'):
            data = np.asarray(packet.snow_world, dtype=float)
            if data.size == 0:
                pts = np.zeros((0, 3))
            else:
                pts = data.reshape(len(data), -1)[:, :3].copy()
                pts[:, 2] -= ground
        else:
            from yongam_lidar_follow import world_points_array
            listed = world_points_array(packet.transform, packet.raw_data,
                                        (self.junction[0]-1, self.junction[1]+1, self.y0-35, self.y0+35), ground, Z_BAND)
            pts = np.asarray(listed, dtype=float).reshape(-1, 3)
            pts[:, 2] -= ground
        pts = pts[(Z_BAND[0] < pts[:, 2]) & (pts[:, 2] < Z_BAND[1])]
        pts = self._region(pts)
        if ego_transform is not None and ego_box is not None and len(pts):
            # 우리 차 차체 점 제외(자기 위치는 차량 상태로 안다)
            loc, yaw = ego_transform.location, math.radians(ego_transform.rotation.yaw)
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy = pts[:, 0] - loc.x, pts[:, 1] - loc.y
            u, v = dx*c + dy*s - ego_box.location.x, -dx*s + dy*c
            pts = pts[~((np.abs(u) < ego_box.extent.x + .4) & (np.abs(v) < ego_box.extent.y + .4))]
        if self.frames and now - self.frames[-1][0] > .08:
            self.frames.clear()
        self.frames.append((now, pts))
        if len(self.frames) == 2 and now - self.last_update >= .095:
            # 연속한 두 틱(반 바퀴씩)을 합쳐 한 바퀴(0.1 s)로 판단한다.
            self.update(now, np.vstack([p for _, p in self.frames]))

    # ---------------------------------------------------------------- 물체 분리
    @staticmethod
    def clusters(pts):
        if len(pts) == 0:
            return []
        keys = np.floor(pts[:, :2] / CELL).astype(np.int64)
        cells = {}
        for index, key in enumerate(map(tuple, keys)):
            cells.setdefault(key, []).append(index)
        parent = {k: k for k in cells}

        def find(k):
            while parent[k] != k:
                parent[k] = parent[parent[k]]
                k = parent[k]
            return k
        for (i, j) in cells:
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    other = (i+di, j+dj)
                    if other in cells:
                        a, b = find((i, j)), find(other)
                        if a != b:
                            parent[a] = b
        groups = {}
        for k, idx in cells.items():
            groups.setdefault(find(k), []).extend(idx)
        # 멀리 있는 차는 점 간격이 넓어 조각나므로, 같은 차로(x 겹침)에서 앞뒤 1.2 m 안의 조각은 하나로 합친다.
        boxes = []
        for idx in groups.values():
            p = pts[idx]
            boxes.append([p[:, 0].min(), p[:, 0].max(), p[:, 1].min(), p[:, 1].max(), list(idx)])
        merged = True
        while merged and len(boxes) > 1:
            merged = False
            for a in range(len(boxes)):
                for b in range(a+1, len(boxes)):
                    A, B = boxes[a], boxes[b]
                    gx = max(0., B[0]-A[1], A[0]-B[1])
                    gy = max(0., B[2]-A[3], A[2]-B[3])
                    if gx < .3 and gy < 1.2 and max(A[1], B[1]) - min(A[0], B[0]) < 2.6:
                        boxes[a] = [min(A[0], B[0]), max(A[1], B[1]), min(A[2], B[2]), max(A[3], B[3]), A[4]+B[4]]
                        del boxes[b]
                        merged = True
                        break
                if merged:
                    break
        out = []
        for *_, idx in boxes:
            p = pts[idx]
            n = len(p)
            x0, y0 = p[:, 0].min(), p[:, 1].min()
            x1, y1 = p[:, 0].max(), p[:, 1].max()
            zspan = p[:, 2].max() - p[:, 2].min()
            size = max(x1-x0, y1-y0)
            if n < MIN_POINTS or (zspan < .2 and n < 8) or (size < .45 and n < 12):
                continue      # 눈 잔여점·가는 기둥 제외
            out.append(dict(x0=float(x0), x1=float(x1), y0=float(y0), y1=float(y1),
                            cx=float((x0+x1)/2), cy=float((y0+y1)/2), n=n, points=p))
        return out

    # ---------------------------------------------------------------- 추적
    def update(self, now, pts):
        self.last_update = now
        self.stats['updates'] += 1
        found = self.clusters(pts)
        pairs = []
        for ti, track in self.tracks.items():
            pr = track.predicted(now)
            for ci, o in enumerate(found):
                gx = max(0., o['x0'] - pr['x1'], pr['x0'] - o['x1'])
                gy = max(0., o['y0'] - pr['y1'], pr['y0'] - o['y1'])
                if gx < 1.0 and gy < 1.5:
                    pairs.append((abs(o['cx']-pr['cx'])*1.5 + abs(o['cy']-pr['cy']) + gx + gy, ti, ci))
        used_t, used_c = set(), set()
        for _, ti, ci in sorted(pairs):
            if ti in used_t or ci in used_c:
                continue
            used_t.add(ti)
            used_c.add(ci)
            self.tracks[ti].add(now, found[ci])
        for ci, o in enumerate(found):
            if ci not in used_c:
                self.tracks[self.next_id] = Track(self.next_id, now, o)
                self.next_id += 1
        for ti in [ti for ti, t in self.tracks.items() if now - t.last > TRACK_TTL]:
            del self.tracks[ti]
        self._assess(now)

    def _assess(self, now):
        reasons = {}
        jx0, jx1 = self.junction[0] - .5, self.junction[1] + .5
        b0, b1 = self.band
        for track in self.tracks.values():
            if track.last != now:
                continue
            o = track.obs
            in_area = o['x0'] < jx1 and o['x1'] > jx0
            if not in_area:
                continue
            overlap = o['y0'] < b1 and o['y1'] > b0
            vx, vy = track.v
            if overlap and track.hits >= 2:
                reasons[track.id] = '경로 위'
                continue
            if o['y1'] <= b0:
                gap, toward = b0 - o['y1'], vy
            elif o['y0'] >= b1:
                gap, toward = o['y0'] - b1, -vy
            else:
                gap, toward = 0., 0.
            if track.v_ok:
                if toward >= MOVING and gap / toward < T_ENTER:
                    reasons[track.id] = f'{gap/toward:.1f}초 뒤 경로 진입'
            elif track.hits >= 2 and gap < NEAR_PATH and o['n'] >= 8:
                reasons[track.id] = '경로 가까이 새 물체'
        moving = [t for t in self.tracks.values() if t.last == now and t.v_ok and math.hypot(*t.v) >= MOVING]
        self.stats['max_objects'] = max(self.stats['max_objects'], sum(t.last == now for t in self.tracks.values()))
        self.stats['max_moving'] = max(self.stats['max_moving'], len(moving))
        self.hold_ids = sorted(reasons)
        if reasons:
            self.last_hold = now
            self.hold_reason = '; '.join(f'#{k} {v}' for k, v in sorted(reasons.items()))
            self.stats['hold_updates'] += 1
            self.observed += 1
            lead = self.tracks[min(reasons, key=lambda k: abs(self.tracks[k].obs['cy'] - self.y0))]
            self.current = dict(estimate='red', motion=[round(lead.obs['cx'], 3), round(lead.obs['cy'], 3),
                                                        round(math.hypot(*lead.v), 1) if lead.v_ok else 0.])
        else:
            self.current = dict(estimate='unknown', motion=None)
        if self.log is not None:
            for t in self.tracks.values():
                if t.last == now:
                    o = t.obs
                    self.log.writerow([round(now, 3), t.id, round(o['x0'], 2), round(o['x1'], 2), round(o['y0'], 2),
                                       round(o['y1'], 2), o['n'], t.hits, round(t.v[0], 2), round(t.v[1], 2),
                                       int(t.v_ok), reasons.get(t.id, '')])
        # 모니터 표시용 점(물체 점은 간추리지 않고 보이게)
        shown = []
        for t in self.tracks.values():
            if t.last == now:
                p = t.obs['points']
                stride = max(1, math.ceil(len(p) / 60))
                shown.extend((round(float(x), 2), round(float(y), 2), round(float(z), 2)) for x, y, z in p[::stride, :3])
        self.points_display = shown[:260]

    def hold(self, now):
        return now - self.last_hold < HOLD_KEEP

    # ---------------------------------------------------------------- 표시
    def display(self, now):
        objects = []
        for t in self.tracks.values():
            if now - t.last > .3 or t.hits < 2:
                continue
            o = t.obs
            speed = math.hypot(*t.v) if t.v_ok else None
            objects.append(dict(id=t.id, box=[round(o['x0'], 2), round(o['y0'], 2), round(o['x1'], 2), round(o['y1'], 2)],
                                v=[round(t.v[0], 2), round(t.v[1], 2)] if t.v_ok else None,
                                speed=None if speed is None else round(speed, 1),
                                moving=bool(speed is not None and speed >= MOVING), hold=t.id in self.hold_ids,
                                points=o['n']))
        return dict(cross_objects=objects, cross_band=[self.junction[0], self.band[0], self.junction[1], self.band[1]],
                    cross_reason=self.hold_reason if self.hold(now) else None)

    def close(self):
        if self.log is not None:
            self._file.close()
            self.log = None

    def report(self):
        return dict(self.stats, method='격자 분리 + 물체별 추적, 경로 띠 진입 3초 예측', yield_x=self.yield_x,
                    band_y=[round(b, 3) for b in self.band])
