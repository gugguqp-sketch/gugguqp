"""일반 LiDAR의 물체 후보 추출. 차량 정답 위치/ID를 입력받지 않는다.

평탄한 도로·수평으로 고정된 센서의 초기 검증용이다.
후보는 차량 분류 결과가 아니며 이동 중 자세 보정은 아직 지원하지 않는다.
"""
import math
import struct


def candidates(raw_packets, sensor_height=2.2, cell=.8, min_points=3):
    """센서 좌표 점군에서 지면·자차 주변을 제외하고 이웃 격자를 묶는다."""
    buckets = {}
    for raw in raw_packets:
        if len(raw) % 16:
            raise ValueError('점군 바이트 수가 16의 배수가 아님')
        for x, y, z, intensity in struct.iter_unpack('<ffff', raw):
            if not all(math.isfinite(v) for v in (x, y, z, intensity)):
                continue
            radius = math.hypot(x, y)
            height = z + sensor_height
            if not (3 < radius <= 45 and .3 <= height <= 2.5):
                continue
            key = (math.floor(x/cell), math.floor(y/cell))
            buckets.setdefault(key, []).append((x, y, z))
    groups = []
    remaining = set(buckets)
    while remaining:
        start = min(remaining)
        remaining.remove(start)
        pending = [start]
        points = []
        while pending:
            key = pending.pop()
            points.extend(buckets[key])
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    neighbor = (key[0]+dx, key[1]+dy)
                    if neighbor in remaining:
                        remaining.remove(neighbor)
                        pending.append(neighbor)
        if len(points) < min_points:
            continue
        lo = [min(p[i] for p in points) for i in range(3)]
        hi = [max(p[i] for p in points) for i in range(3)]
        center = [sum(p[i] for p in points)/len(points) for i in range(3)]
        groups.append(dict(point_count=len(points), centroid_m=center,
                           bounds_min_m=lo, bounds_max_m=hi,
                           nearest_return_m=min(math.hypot(p[0], p[1]) for p in points)))
    return sorted(groups, key=lambda g:g['nearest_return_m'])
