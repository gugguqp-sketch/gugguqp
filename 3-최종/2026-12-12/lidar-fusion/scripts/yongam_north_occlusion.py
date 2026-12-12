"""북쪽 접근 차로의 가림을 일반 LiDAR 반사점으로 추정한다."""
import math


class NorthOcclusion:
    def __init__(self, probes, *, max_age=.2):
        self.probes = probes
        self.max_age = max_age
        self.samples = []
        self.approaching_ids = set()
        self.passage_confirmed = False
        self.crossing_observations = []
        self.approach_blocked = False
        self.approach_box = None
        self.last_approach_s = -math.inf

    def ingest(self, timestamp, origin, points):
        evidence = []
        for px, py in self.probes:
            dx, dy = px - origin.x, py - origin.y
            distance = math.hypot(dx, dy)
            if distance < 1:
                evidence.append(None)
                continue
            hit, clear = False, False
            for x, y, z in points:
                rx, ry = x - origin.x, y - origin.y
                along = (rx * dx + ry * dy) / distance
                if along < 4 or abs(rx * dy - ry * dx) > .38 * distance:
                    continue
                if along < distance - 2 and z > origin.z - .40:
                    hit = True
                if along >= distance:
                    clear = True
            evidence.append('blocked' if hit else 'clear' if clear else None)
        self.samples.append((timestamp, evidence))
        self.samples = [(t, row) for t, row in self.samples if timestamp - t <= self.max_age]

    def states(self, now):
        rows = [row for ts, row in self.samples if 0 <= now - ts <= self.max_age]
        result = []
        for i, _ in enumerate(self.probes):
            recent = [row[i] for row in rows]
            result.append('blocked' if 'blocked' in recent else 'clear' if 'clear' in recent else 'unknown')
        return result

    def blocked_approach(self, now):
        states = self.states(now)
        if 'blocked' in states:
            self.approach_blocked = True
        elif states and all(state == 'clear' for state in states):
            self.approach_blocked = False
        return self.approach_blocked

    def watch_crossing(self, now, window, tracks):
        """맞은편에서 접근하던 후보가 교차 범위를 지난 모습을 LiDAR로 확인한다."""
        approaching, passed = set(), set()
        boxes = []
        edge = window['y_max'] + 1.
        for track in tracks:
            if not track.get('observed') or track.get('age_s', 0.) > .2:
                continue
            lo, hi = track['lo'], track['hi']
            if hi[0] < -4.4 or lo[0] > .45 or hi[0] - lo[0] < .12 or hi[2] - lo[2] < .3:
                continue
            if (.24 <= hi[0] - lo[0] <= 2.8 and .25 <= hi[1] - lo[1] <= 4.8
                    and window['y_min'] - 18. <= lo[1] <= edge + 15.):
                boxes.append((track['id'], lo, hi))
            if not track.get('velocity_confirmed') or track['vy'] < 2. or track['hits'] < 3:
                continue
            if lo[1] > edge:
                passed.add(track['id'])
            elif hi[1] >= window['y_min'] - 25.:
                approaching.add(track['id'])
        if approaching:
            self.approaching_ids = approaching
            self.passage_confirmed = False
        observed_pass = bool(self.approaching_ids & passed)
        self.approaching_ids.difference_update(passed)
        moving_in, moving_out = self._match_positions(now, edge, boxes)
        candidates = [box for box in boxes if box[0] in approaching or box[0] in moving_in]
        self.approach_box = None
        if candidates:
            track_id, lo, hi = max(candidates, key=lambda box: box[2][1])
            self.approach_box = dict(id=track_id, lo=lo, hi=hi)
            self.last_approach_s = now
        if moving_in or self.approaching_ids:
            self.passage_confirmed = False
        elif observed_pass or moving_out:
            self.passage_confirmed = True
            self.last_approach_s = -math.inf

    def _match_positions(self, now, edge, boxes):
        # 빠른 이륜차의 추적 ID가 바뀌어도, 3번 이상 이어진 실측 위치로 통과를 확인한다.
        history = [row for row in self.crossing_observations if now - row[0] <= .26]
        current = []
        moving_in, moving_out = set(), False
        for track_id, lo, hi in boxes:
            x, y = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2
            if any(abs(x - px) <= .18 and abs(y - py) <= .22 for _, px, py, _, _ in history):
                continue
            best_count, incoming = 1, hi[1] <= edge
            for stamp, px, py, count, came_from_north in history:
                dt = now - stamp
                if (dt >= .045 and max(.35, 4. * dt) <= y - py <= 26. * dt
                        and abs(x - px) <= .25 + 5. * dt and count >= best_count):
                    best_count = count + 1
                    incoming |= came_from_north
            current.append((now, x, y, best_count, incoming))
            if best_count >= 3 and incoming:
                if lo[1] <= edge:
                    moving_in.add(track_id)
                else:
                    moving_out = True
        self.crossing_observations = history + current
        return moving_in, moving_out

    def needs_caution(self, now, *, require_motion):
        """수동 교차로에서는 가림과 실제 접근을 구분한다."""
        return not self.passage_confirmed and (not require_motion or 0. <= now - self.last_approach_s <= .22)

    def crossing_limit(self, speed, distance):
        # 교차 범위에 닿기 전에 목표 저속에 도달할 수 있도록 여유 거리에서부터 감속한다.
        approach = math.sqrt(.90**2 + 2 * .80 * max(0., distance - 1.))
        return min(speed, approach, self.crossing_safety_limit(speed, distance))

    def crossing_safety_limit(self, speed, distance):
        return min(speed, max(.90, self.limit(speed, distance)))

    @staticmethod
    def approach_brake(speed, target, previous_brake, dt):
        # 차량 물리에서 저속의 작은 제동 명령도 순간 정지를 만들 수 있어 관성으로 감속한다.
        low_speed_limit = max(0., .24 * (speed - 2.1))
        return min(.12, low_speed_limit, max(0., .25 * (speed - target)), previous_brake + .33 * dt)

    @staticmethod
    def limit(speed, distance):
        # 0.20초 반응 시간, 2.5 m/s² 감속 모델, 0.7 m 여유.
        if distance is None:
            return speed
        room = max(0., distance - .7)
        cap = math.sqrt((2.5 * .20)**2 + 2 * 2.5 * room) - 2.5 * .20
        return min(speed, cap)
