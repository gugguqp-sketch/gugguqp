"""거리별 반경 안에서 다른 LiDAR 점이 충분히 있는지 배치로 확인한다."""
import math

WADS_SURFACE = (.50, .035, .012, 5)
# CARLA 32채널의 수직 각도와 섹터 단위 수신에는 별도 반경을 쓴다.
CARLA_SURFACE = (.70, .075, .024, 3)


def surface_mask(points, profile=WADS_SURFACE, *, workers=1):
    import numpy as np
    from scipy.spatial import cKDTree

    if not len(points):
        return np.empty(0, dtype=bool)
    cap, base, slope, minimum = profile
    xyz = np.ascontiguousarray(np.asarray(points, dtype=np.float64)[:, :3])
    ranges = np.sqrt(np.einsum('ij,ij->i', xyz, xyz))
    radii = np.minimum(cap, base + slope * ranges)
    tree = cKDTree(xyz)
    # 자기 점을 포함한 (최소 이웃 수 + 1)번째까지의 거리만 계산한다.
    distances, _ = tree.query(xyz, k=[minimum + 1], workers=workers)
    return distances[:, 0] <= radii


def indexed_radius_mask(points, queries, excluded, *, cap, base, slope, minimum):
    """기존 강도 필터와 같은 반경·이웃 조건을 공간 인덱스로 찾는다."""
    import numpy as np
    from scipy.spatial import cKDTree

    kept = [i for i in range(len(points)) if i not in excluded]
    if len(kept) <= minimum:
        return dict.fromkeys(queries, False)
    xyz = np.asarray(points, dtype=np.float64)[:, :3]
    tree = cKDTree(xyz[kept])
    # 하이브리드 필터는 약해서 제외된 점을 질의하지 않는다. 질의점 자신을 한 개 더 센다.
    _, neighbors = tree.query(xyz[queries], k=[minimum+1], workers=1)
    result = {}
    for index, neighbor in zip(queries, neighbors[:, 0]):
        point = points[index][:3]
        other = points[kept[neighbor]][:3]
        result[index] = math.dist(point, other) <= min(cap, base + slope * math.hypot(*point))
    return result
