"""가짜 이동 억제: '오래 머문 자리'인지로 정지 물체의 가짜 속도를 걸러낸다.

기존 추적기는 상자 가장자리 변화로 속도를 잰다. 자기 차가 움직이면 벽면처럼 정지한 물체는 보이는
구간이 벽을 따라 미끄러져 속도가 붙는다(실측: 이동 보고의 61%가 가짜, 그중 96%가 두께 0의 벽면).
벽이 보이는 칸은 대부분 1.5초 넘게 계속 점이 있던 칸이고, 움직이는 차가 덮은 칸은 방금 생긴 칸이다.
속도가 붙은 후보의 칸 중 '오래 머문 칸' 비율이 높으면 속도를 0으로 바꾼다. 후보 자체는 지우지 않으므로
장애물로는 그대로 쓰인다. 정답 위치는 쓰지 않는다.
"""
import math

from yongam_lidar_follow import WestLidar


class RobustLidar(WestLidar):
    def __init__(self, *args, cell=.4, dwell_s=1.5, gap_s=.4, static_share=.7, **kwargs):
        super().__init__(*args, **kwargs)
        self.cell, self.dwell_s, self.gap_s, self.static_share = cell, dwell_s, gap_s, static_share
        self.last_seen, self.streak = {}, {}
        self.suppressed = self.checked = 0

    def ingest_points(self, timestamp, points):
        updated = super().ingest_points(timestamp, points)
        if not updated:
            return updated
        c = self.cell
        cells = {}
        for _, pts in self.window:
            for p in pts:
                cells.setdefault((math.floor(p[0] / c), math.floor(p[1] / c)), []).append(p)
        for key in cells:
            # 0.4초 안의 깜빡임(듬성듬성한 점)은 같은 머묾으로 본다.
            if timestamp - self.last_seen.get(key, -math.inf) > self.gap_s:
                self.streak[key] = timestamp
            self.last_seen[key] = timestamp
        if len(self.last_seen) > 50000:
            old = [k for k, t in self.last_seen.items() if timestamp - t > 5.]
            for k in old:
                self.last_seen.pop(k, None)
                self.streak.pop(k, None)

        def dwelled(key):
            return any(timestamp - self.streak.get((key[0] + i, key[1] + j), timestamp) >= self.dwell_s
                       and timestamp - self.last_seen.get((key[0] + i, key[1] + j), -math.inf) <= self.gap_s
                       for i in (-1, 0, 1) for j in (-1, 0, 1))

        for track in self.tracks:
            speed = math.hypot(track['vx'], track['vy'])
            if not track['observed'] or speed < .5:
                continue
            lo, hi = track['lo'], track['hi']
            # 규칙 2: 두께 15 cm 미만의 면이 자기 길이 방향으로 미끄러지면 벽면으로 본다(실측 가짜의 96%).
            dx, dy = hi[0] - lo[0], hi[1] - lo[1]
            if min(dx, dy) < .15:
                along = abs(track['vx']) if dx > dy else abs(track['vy'])
                # 길이 50 cm 미만의 얇은 조각(기둥·모서리 끝)은 방향과 관계없이 정지로 본다.
                if max(dx, dy) < .5 or along / speed > math.cos(math.radians(25.)):
                    track['vx'] = track['vy'] = 0.
                    track['static_gate'] = 'surface'
                    self.suppressed += 1
                    continue
            mine = [key for key in cells if lo[0] - c <= (key[0] + .5) * c <= hi[0] + c
                    and lo[1] - c <= (key[1] + .5) * c <= hi[1] + c]
            if len(mine) < 2:
                continue
            self.checked += 1
            if sum(dwelled(key) for key in mine) / len(mine) >= self.static_share:
                track['vx'] = track['vy'] = 0.
                track['static_gate'] = True
                self.suppressed += 1
        return updated


def StaticGate(tracker):
    """평가 스크립트용: 같은 설정의 추적기를 RobustLidar로 바꾼다."""
    robust = RobustLidar.__new__(RobustLidar)
    robust.__dict__.update(tracker.__dict__)
    robust.cell, robust.dwell_s, robust.gap_s, robust.static_share = .4, 1.5, .4, .7
    robust.last_seen, robust.streak = {}, {}
    robust.suppressed = robust.checked = 0
    return robust
