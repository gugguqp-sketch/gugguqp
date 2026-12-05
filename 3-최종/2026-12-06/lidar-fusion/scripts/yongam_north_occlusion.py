"""북쪽 접근 차로의 가림을 일반 LiDAR 반사점으로 추정한다."""
import math


class NorthOcclusion:
    def __init__(self, probes, *, max_age=.2):
        self.probes = probes
        self.max_age = max_age
        self.samples = []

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

    @staticmethod
    def limit(speed, distance):
        # 0.20초 반응 시간, 2.5 m/s² 감속 모델, 0.7 m 여유.
        if distance is None:
            return speed
        room = max(0., distance - .7)
        cap = math.sqrt((2.5 * .20)**2 + 2 * 2.5 * room) - 2.5 * .20
        return min(speed, cap)
