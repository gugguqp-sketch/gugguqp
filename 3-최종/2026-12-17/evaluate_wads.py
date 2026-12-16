"""WADS 원본 ZIP에서 같은 번호의 실측 점군과 정답을 짝지어 눈 필터를 채점한다."""
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path, PurePosixPath
import struct
import time
import zipfile

from lidar_snow_optics import optical_filter
from lidar_neighbor_filter import surface_mask
from yongam_snow_lidar_trial import radius_mask


SURFACE_PROFILES = {
    # (최대 반경 m, 기본 반경 m, 거리 1 m당 증가량)
    'surface': (.62, .055, .017),
    'compact_surface': (.50, .035, .012),
}


def score(scan, labels, scale, method='optical'):
    if not scan or len(scan) % 16 or len(scan) != 4 * len(labels):
        raise ValueError('점군과 정답 라벨의 길이가 일치하지 않습니다')
    start = time.perf_counter()
    if method == 'compact_fast':
        import numpy as np

        raw = np.frombuffer(scan, dtype='<f4').reshape(-1, 4).astype(np.float64)
        xyz = raw[:, :3]
        distances = np.einsum('ij,ij->i', xyz, xyz)
        valid = np.isfinite(raw).all(axis=1) & (distances > 2.5**2) & (distances <= 45.**2)
        points = raw[valid]
        if np.any((points[:, 3] < 0) | (points[:, 3] > scale)):
            raise ValueError(f'강도가 지정 범위 0~{scale} 밖입니다')
        keep = surface_mask(points, workers=5)
    else:
        points, truth = [], []
        for point, (label,) in zip(struct.iter_unpack('<ffff', scan), struct.iter_unpack('<I', labels)):
            if all(map(math.isfinite, point)) and 2.5 < math.hypot(*point[:3]) <= 45.:
                if not 0 <= point[3] <= scale:
                    raise ValueError(f'강도 {point[3]}가 지정 범위 0~{scale} 밖입니다')
                points.append((*point[:3], point[3] / scale))
                truth.append(label & 65535)
        start = time.perf_counter()
        if method in SURFACE_PROFILES:
            limit, intercept, slope = SURFACE_PROFILES[method]
            keep = radius_mask(points, range(len(points)), limit=limit,
                               intercept=intercept, slope=slope, minimum=5).values()
        else:
            keep = optical_filter(points, 'hybrid')
    elapsed = time.perf_counter() - start
    counts = Counter(total=len(scan)//16, scored=len(points))
    if method == 'compact_fast':
        truth = np.frombuffer(labels, dtype='<u4')[valid] & 65535
        categories = dict(snow=truth == 110, known_scene=~np.isin(truth, (0, 1, 110)),
                          car=np.isin(truth, (10, 252)), pedestrian=np.isin(truth, (30, 254)))
        for name, matches in categories.items():
            counts[name] = int(np.count_nonzero(matches))
            counts[name + '_kept'] = int(np.count_nonzero(keep & matches))
        return counts, elapsed
    for label, kept in zip(truth, keep):
        for name, matches in [('snow', label == 110), ('known_scene', label not in (0, 1, 110)),
                              ('car', label in (10, 252)), ('pedestrian', label in (30, 254))]:
            if matches:
                counts[name] += 1
                counts[name + '_kept'] += int(kept)
    return counts, elapsed


def run(archive, scale, frames, output, method='optical'):
    rows, total = [], Counter()
    with zipfile.ZipFile(archive) as src:
        names = set(src.namelist())
        scans = sorted(PurePosixPath(n) for n in names if '/velodyne/' in '/'+n and n.endswith('.bin') and '__MACOSX' not in n)
        if not scans:
            raise ValueError('velodyne/*.bin 파일이 없습니다')
        n = min(frames, len(scans))
        indices = [round(i*(len(scans)-1)/max(n-1, 1)) for i in range(n)]
        for i in indices:
            scan = scans[i]
            label = scan.parent.parent / 'labels' / scan.with_suffix('.label').name
            counts, elapsed = score(src.read(str(scan)), src.read(str(label)), scale, method)
            total.update(counts)
            rows.append(dict(frame=str(scan), seconds=round(elapsed, 4), **counts))
    rates = {}
    for name in ('snow', 'known_scene', 'car', 'pedestrian'):
        kept = total[name+'_kept']
        correct = total[name]-kept if name == 'snow' else kept
        rates[name] = dict(correct=correct, total=total[name],
                           percent=round(correct*100/total[name], 2) if total[name] else None)
    report = dict(archive=archive.name, sha256=hashlib.sha256(archive.read_bytes()).hexdigest(),
                  method=method, available_frames=len(scans), frames=n, intensity_divisor=scale, range_m='(2.5, 45]',
                  counts=dict(total), rates=rates)
    output.mkdir(parents=True, exist_ok=False)
    (output/'summary.json').write_text(json.dumps(report, indent=2))
    with (output/'frames.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader()
        writer.writerows(rows)
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('archive', type=Path)
    ap.add_argument('--intensity-divisor', type=float, required=True)
    ap.add_argument('--method', choices=('optical', *SURFACE_PROFILES, 'compact_fast'), default='optical')
    ap.add_argument('--frames', type=int, default=12)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    if args.frames < 1 or not 0 < args.intensity_divisor < math.inf:
        ap.error('프레임 수와 강도 환산값은 양수여야 합니다')
    run(args.archive, args.intensity_divisor, args.frames, args.output, args.method)
