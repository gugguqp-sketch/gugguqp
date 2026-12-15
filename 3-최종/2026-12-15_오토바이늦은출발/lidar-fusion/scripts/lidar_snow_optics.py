"""CARLA의 맑은 날 반환 광선에 적용하는 단일 반환 강설 근사 모델."""
import math
import random

# (배경 눈의 편도 소광계수 /m, 뚜렷한 눈 입자와의 광선 교차율 /m).
# 센서 보정값 또는 강설량(mm/h) 변환값이 아닌 실험 조건이다.
PROFILES = {'clear': (0., 0.), 'light': (.008, .015), 'moderate': (.018, .035),
            'heavy': (.035, .065)}
MIN_SIGNAL = .055
MIN_RANGE_M = 1.
BEAM_DIVERGENCE_RAD = .0015
# 필터가 가정하는 대표 소광계수. 시험 강도를 바꿔도 같은 값을 사용한다.
FILTER_EXTINCTION = .012


def optical_scan(clean, labels, profile, seed):
    """실제 반환이 있던 각 광선에서 표면, 눈, 미수신 중 하나를 선택한다."""
    extinction, rate = PROFILES[profile]
    if len(clean) != len(labels):
        raise ValueError('광선과 채점 라벨 수가 다릅니다')
    points, truth = [], []
    stats = dict(reference_rays=len(clean), surface_returns=0, snow_returns=0,
                 no_returns=0, input_surface_signal=0., attenuated_surface_signal=0.)
    rng = random.Random(seed)
    for point, label in zip(clean, labels):
        x, y, z, intensity = point
        distance = math.hypot(x, y, z)
        surface = intensity * math.exp(-2 * extinction * distance)
        snow = 0.
        hit = MIN_RANGE_M + rng.expovariate(rate) if rate else math.inf
        if hit < distance:
            diameter = rng.uniform(.0008, .005)
            beam = .003 + BEAM_DIVERGENCE_RAD * hit
            coverage = min(1., (diameter / beam)**2)
            surface *= 1. - coverage
            # 보정된 상대 강도 단위. 근거리 눈 반사는 수광 중첩을 제한한다.
            snow = min(1., rng.uniform(.45, .95) * coverage * (8 / max(2., hit))**2)
            snow *= math.exp(-2 * extinction * hit)
        stats['input_surface_signal'] += intensity
        stats['attenuated_surface_signal'] += surface
        if max(surface, snow) < MIN_SIGNAL and rate:
            stats['no_returns'] += 1
            continue
        if snow > surface:
            ratio = hit / distance
            points.append((x * ratio, y * ratio, z * ratio, snow))
            truth.append('snow')
            stats['snow_returns'] += 1
        else:
            points.append((x, y, z, surface))
            truth.append(label)
            stats['surface_returns'] += 1
    return points, truth, stats


def reject_isolated_near_returns(points, keep):
    """가까운 강한 반사도 이웃 방향의 광선에 비슷한 깊이가 있어야 표면으로 인정한다."""
    # 단위 방향 벡터와 거리로 색인한다. 방위각의 ±π 경계에서도 연결된다.
    cells = {}
    step = .032
    for i, (x, y, z, _) in enumerate(points):
        if not keep[i]:
            continue
        distance = math.hypot(x, y, z)
        if not 0 < distance <= 8.3:
            continue
        direction = (x / distance, y / distance, z / distance)
        key = tuple(math.floor(v / step) for v in direction)
        cells.setdefault(key, []).append((i, distance, direction))
    for key, group in cells.items():
        nearby = [point for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)
                  for point in cells.get((key[0]+a, key[1]+b, key[2]+c), ())]
        for i, distance, direction in group:
            if distance <= 8.:
                keep[i] = any(i != j and abs(distance-r) <= .05 + .026*distance
                              and math.dist(direction, other) <= step for j, r, other in nearby)
    return keep


def optical_filter(points, method):
    from yongam_snow_lidar_trial import filter_mask
    keep = filter_mask(points, method, FILTER_EXTINCTION)
    return reject_isolated_near_returns(points, keep) if method == 'hybrid' else keep
