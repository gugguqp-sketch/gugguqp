"""직선 저속 시험에서 LiDAR 점으로 노면과 가로봉 높이를 추정한다."""

from dataclasses import dataclass
import math
from statistics import linear_regression, median, quantiles


@dataclass
class ClearanceObservation:
    road_z: float | None
    beam_z: float | None
    beam_distance: float | None
    beam_points: int
    profile: list
    road_grade: float = 0.0


def observe(points, sensor_z, nose_m, half_width, inclined=False):
    """점의 열은 센서 앞 거리, 옆 거리, 월드 높이다."""
    corridor = [(x, y, z) for x, y, z in points
                if nose_m + 0.3 <= x <= 22.0 and abs(y) <= half_width]
    # 노면 높이는 차체 바깥에서 아래로 향한 회신으로 계산한다.
    floor = [(x, z) for x, _, z in corridor if z < sensor_z - 0.8]
    if len(floor) < 18:
        return ClearanceObservation(None, None, None, 0, [])
    if inclined:
        bins = {}
        for x, z in floor:
            bins.setdefault(int(x), []).append((z, x))
        anchors = []
        for group in bins.values():
            if len(group) >= 6:
                group.sort()
                z, x = group[2]
                anchors.append((x, z))
        if len(anchors) < 4:
            return ClearanceObservation(None, None, None, 0, [])
        # The lower end of the ramp becomes flat. Fit the near stretch of road,
        # using the same LiDAR returns used for the height measurement.
        near = sorted(anchors)[:9]
        slope, intercept = linear_regression(*zip(*near))
        errors = [abs(slope*x + intercept - z) for x, z in near]
        if abs(slope) > .20 or median(errors) > .08:
            return ClearanceObservation(None, None, None, 0, [])
    else:
        heights = sorted(z for _, z in floor)
        cutoff = heights[len(heights) // 4] + .03
        slope, intercept = 0.0, median(z for z in heights if z <= cutoff)
    relative = [(x, y, z-intercept-slope*x) for x, y, z in corridor]
    profile = [(x, z) for x, _, z in relative if -.20 <= z <= 4.4]
    hits = [point for point in relative if .65 <= point[2] <= 3.0]
    if len(hits) < 12:
        return ClearanceObservation(intercept, None, None, 0, profile, slope)
    # 가로봉 후보는 진행 방향으로 얇고 차로를 가로지르는 점 묶음이다.
    for cell in sorted({math.floor(x / 0.2) for x, _, _ in hits}):
        distance = cell * 0.2
        cluster = [(x,y,z) for x,y,z in hits if distance <= x <= distance + 0.48]
        if len(cluster) < 12:
            continue
        lateral = [y for _, y, _ in cluster]
        if max(lateral) - min(lateral) < 0.8:
            continue
        sections = quantiles([z for _, _, z in cluster], n=20, method='inclusive')
        low, high = sections[0], sections[-1]
        if high - low > 0.55:
            continue
        beam_distance = quantiles([x for x, _, _ in cluster], n=10, method='inclusive')[0]
        under_beam = intercept + slope*beam_distance
        return ClearanceObservation(under_beam, under_beam + low, beam_distance,
                                    len(cluster), profile, slope)
    return ClearanceObservation(intercept, None, None, 0, profile, slope)


def gate_opening(points, sensor, gate_x, floor_z):
    """통과 높이의 좌우 네 구역에 대한 광선 통과와 봉 반사를 센다."""
    sx, sy, sz = sensor
    blocked = 0
    sections = [0, 0, 0, 0]
    for x, y, z in points:
        if abs(x-gate_x) <= .38 and abs(y) <= 1.03 and .52 <= z-floor_z <= 1.70:
            blocked += 1
        if x <= gate_x + .7 or gate_x <= sx:
            continue
        t = (gate_x - sx) / (x - sx)
        y_cross, z_cross = sy + t*(y-sy), sz + t*(z-sz) - floor_z
        if abs(y_cross) > .96 or not .91 <= z_cross <= 1.63:
            continue
        slot = (2 if y_cross >= 0 else 0) + (1 if z_cross >= 1.25 else 0)
        sections[slot] += 1
    return blocked, sections
