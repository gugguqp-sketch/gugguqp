"""12/15 늦은 출발: 좌회전 중 맞은편에서 빠른 물체가 다가올 때 '설 것인가, 빠져나갈 것인가'를 고른다.

지금 서면 서 있는 차체가 맞은편 물체가 지나갈 띠에 걸리는 경우에만 쓴다.
그때 가속해서 차체 전체가 띠를 벗어나는 시각이 물체 도착보다 여유 있게 빠르면 서지 않고 빠져나간다.
둘 다 안 되면 원래 판단(정지)을 그대로 둔다.

가정(용암 교차로 남북 도로 전용): 맞은편 물체는 +y 방향으로 달리고, 지나가는 띠는 지도상 맞은편 차로(x -3.4~-0.6)와
물체의 현재 가로 범위를 합친 것이다(트럭을 추월하던 오토바이가 차로로 돌아올 수 있으므로).
입력은 LiDAR 추적 후보와 내 차 상태·경로뿐이다(정답 위치를 쓰지 않는다).
"""
import math

from yongam_routes import rectangle

OPP_LANE = (-3.4, -0.6)
# 맞은편 물체가 교차 지점에서 실제로 달리는 차로 몫(차로 중심 -1.645 ± 0.45 m). 서 있을 차체가 여기에 걸리지 않으면 선다.
OPP_CORE = (-2.1, -1.2)
HALF = (2.4, 1.08)


class ClearThrough:
    def __init__(self, *, go_speed=7.0, accel=3.0, margin_s=.3, speed_factor=1.2, min_speed=5.):
        self.go_speed, self.accel, self.margin_s = go_speed, accel, margin_s
        self.speed_factor, self.min_speed = speed_factor, min_speed
        self.active_since = None
        self.band = None
        self.events = []
        self.keep_speed = go_speed

    def _threats(self, ego, tracks):
        out = []
        for t in tracks:
            vx, vy = t.get('vx', 0.), t.get('vy', 0.)
            if not t.get('velocity_confirmed') or not t.get('observed', True) or vy < self.min_speed:
                continue
            if t['hi'][1] > ego['y']:      # 이미 내 차 기준선보다 북쪽(지나간 뒤)
                continue
            out.append(t)
        return out

    @staticmethod
    def _path(route, index, ego):
        pts, dist, last = [], 0., (ego['x'], ego['y'])
        for p in route[max(0, index):]:
            dist += math.dist(last, (p['x'], p['y']))
            last = (p['x'], p['y'])
            pts.append((dist, p))
            if dist > 25.:
                break
        return pts

    @staticmethod
    def _at(path, s, ego):
        if s <= 0. or not path:
            return ego
        for d, p in path:
            if d >= s:
                return p
        return path[-1][1]

    def _conflict(self, body_at, band, threat, horizon=4.):
        """body_at(t) → 차체 꼭짓점. 물체 앞끝이 차체 남쪽 끝에 닿는 동안 차체가 띠 안에 있으면 충돌로 본다."""
        lo_x, hi_x = band
        vy = threat['vy']
        steps = int(horizon / .05)
        for k in range(steps + 1):
            t = k * .05
            xs, ys = zip(*body_at(t))
            if max(xs) < lo_x or min(xs) > hi_x:
                continue
            front = threat['hi'][1] + self.speed_factor * vy * (t + self.margin_s)
            rear = threat['lo'][1] + vy * max(0., t - self.margin_s)
            if front >= min(ys) - .4 and rear <= max(ys) + .4:
                return t
        return None

    def _moving_body(self, path, ego, v0, v_max, accel):
        def body(t):
            t_up = max(0., (v_max - v0) / accel) if v_max > v0 else 0.
            if t <= t_up:
                s = v0 * t + .5 * accel * t * t
            else:
                s = v0 * t_up + .5 * accel * t_up * t_up + v_max * (t - t_up)
            return rectangle(self._at(path, s, ego), HALF, margin=.1)
        return body

    def update(self, now, ego, tracks, route, index, stop_requested, plan_speed):
        """None: 원래 판단 유지, 0.0: 정지, 그 밖의 값: 빠져나가는 목표 속도(m/s)."""
        if self.active_since is not None:
            xs = [x for x, _ in rectangle(ego, HALF)]
            if max(xs) < self.band[0] - .2 or now - self.active_since > 5.:
                self.events.append(dict(sim_s=round(now, 2), kind='cleared'))
                self.active_since = None
                return None
            return self.keep_speed
        threats = self._threats(ego, tracks)
        if not threats:
            return None
        path = self._path(route, index, ego)
        v = ego['speed']
        stop_pose = self._at(path, v * v / (2 * 4.) + .1, ego)
        for threat in threats:
            band = (min(OPP_LANE[0], threat['lo'][0]) - .2, max(OPP_LANE[1], threat['hi'][0]) + .2)
            # 1) 원래 계획 속도로 계속 가면 겹치는가
            keep = self._conflict(self._moving_body(path, ego, v, max(v, plan_speed), 1.5), band, threat)
            if keep is None and not stop_requested:
                continue
            # 2) 서도 안전한가: 서 있을 차체가 맞은편 차로 몫에 아직 안 걸리면 선다(기존 판단과 같음).
            stop_xs = [x for x, _ in rectangle(stop_pose, HALF)]
            committed = min(stop_xs) < OPP_CORE[1] and max(stop_xs) > OPP_CORE[0]
            stop_hit = self._conflict(lambda t: rectangle(stop_pose, HALF, margin=.1), band, threat) if committed else None
            # 3) 이미 걸리면 계획대로 가기 / 가속해 빠져나가기 중 안전한 쪽
            go_hit = None if stop_hit is None else self._conflict(
                self._moving_body(path, ego, v, self.go_speed, self.accel), band, threat)
            event = dict(sim_s=round(now, 2), track=threat['id'], keep_hit_s=None if keep is None else round(keep, 2),
                         stop_hit_s=None if stop_hit is None else round(stop_hit, 2),
                         go_hit_s=None if go_hit is None else round(go_hit, 2), band=[round(b, 2) for b in band])
            if keep is None and stop_hit is not None:
                # 정지 요청이 있었지만 서면 길을 막고, 계획대로 가면 먼저 빠져나간다.
                event['kind'] = 'keep'
                self.events.append(event)
                self.active_since, self.band = now, band
                self.keep_speed = max(v, plan_speed)
                return self.keep_speed
            if stop_hit is None:
                event['kind'] = 'stop'
                self.events.append(event)
                return 0.
            if go_hit is None:
                event['kind'] = 'go'
                self.events.append(event)
                self.active_since, self.band = now, band
                self.keep_speed = self.go_speed
                return self.go_speed
            event['kind'] = 'both_hit'
            self.events.append(event)
            return 0.
        return None
