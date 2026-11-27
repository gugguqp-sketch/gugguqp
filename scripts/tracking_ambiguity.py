
import math


def is_ambiguous(candidate_distances, margin_m=0.25):
    """
    물체 추적 후보들의 연결이 모호한지 판단한다.
    """

    if margin_m < 0:
        raise ValueError("margin_m은 0 이상이어야 합니다.")

    if any(not math.isfinite(d) or d < 0 for d in candidate_distances):
        raise ValueError("거리는 유한한 0 이상의 값이어야 합니다.")

    if len(candidate_distances) < 2:
        return False

    distances = sorted(candidate_distances)

    difference = distances[1] - distances[0]

    return difference <= margin_m
