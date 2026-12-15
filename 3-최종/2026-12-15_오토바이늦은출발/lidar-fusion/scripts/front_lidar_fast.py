"""12/15 프레임 드랍 대응: 전방 장거리 LiDAR 전용 점군 처리.

주 LiDAR와 같은 합성 눈 모형(빔의 15%를 눈 반사로 바꾸고, 나머지의 8%를 약하게)과 같은 하이브리드 필터
(세기 + 이웃 반경, 직전 두 회전의 표면 지지)를 쓴다. 다른 점은 두 가지다.
1. 눈 합성을 점마다 도는 파이썬 반복 대신 배열 연산으로 계산한다. 분포는 같고 난수 순서만 다르다.
   (주 LiDAR는 기존 결과 재현을 위해 원래 순서를 그대로 쓴다.)
2. 전방 점은 추적에만 쓰므로 추적 높이대(0.55~2.3 m) 점만 내보낸다. 눈 합성은 모든 빔에 하고,
   필터(세기 + 이웃 반경)는 그 높이대 ±0.3 m 점에 적용한다. 노면 빔에서 생긴 공중의 눈 반사도 높이대에
   들어오면 그대로 필터를 거치므로 눈 시험은 줄지 않는다. 노면·가림·도색·시야 확인은 주 LiDAR 점만 쓴다.
3. 필터를 거친 점은 15 cm 격자마다 한 점만 남긴다. 가까운 트럭·건물 면의 촘촘한 점만 줄고,
   먼 오토바이(40~60 m, 점 간격 13~20 cm)는 거의 그대로다. 추적기 입력이 두 배로 늘어 생기던 지연을 줄인다.
"""
from collections import deque
from itertools import product
import json
import os
from pathlib import Path
from queue import Empty, SimpleQueue
import struct
import subprocess
import sys
import threading
import time

import numpy as np
from scipy.spatial import cKDTree

from yongam_snow_lidar_trial import (ATTENUATION, DEMO_FRACTION, LOW_INTENSITY, MIN_NEIGHBORS, RADIUS_CAP_M,
                                     VERY_WEAK_INTENSITY)
from yongam_snow_scene import ANCHOR_STRENGTH

# 작업 프로세스 입출력 형식: 패킷 = (프레임, 바이트 수, 센서→월드 3x4 행렬) + XYZI, 결과 = (프레임, 점 수, 통계 길이) + 통계 + XYZ
HEADER = struct.Struct('<qq12d')
RESULT = struct.Struct('<qqi')
NEIGHBORS = tuple(product((-1, 0, 1), repeat=2))


def read_exact(stream, size):
    chunks, left = [], size
    while left:
        chunk = stream.read(left)
        if not chunk:
            return b''
        chunks.append(chunk)
        left -= len(chunk)
    return b''.join(chunks)


def snow_packet_array(raw, mode, rng):
    """process_indexed_packet(adaptive 없음)과 같은 모형을 배열 연산으로 계산한다."""
    values = np.frombuffer(raw, dtype='<f4').reshape(-1, 4).astype(np.float64)
    ranges = np.sqrt(np.einsum('ij,ij->i', values[:, :3], values[:, :3]))
    clean = np.isfinite(values).all(axis=1) & (ranges > 2.5)
    values, ranges = values[clean], ranges[clean]
    n = len(values)
    k = round(n * DEMO_FRACTION)
    replaced = np.sort(rng.choice(n, k, replace=False)) if k else np.zeros(0, dtype=np.int64)
    is_snow = np.zeros(n, dtype=bool)
    is_snow[replaced] = True
    if k:
        distance = ranges[replaced]
        factor = rng.uniform(np.minimum(.9, 2.5 / distance), .93)
        bright = rng.random(k) < .18
        reflectance = np.where(bright, rng.uniform(.45, .85, k), rng.uniform(.05, .55, k))
        values[replaced, :3] *= factor[:, None]
        values[replaced, 3] = reflectance * np.exp(-ATTENUATION * distance * factor)
        ranges[replaced] *= factor
    rest = np.flatnonzero(~is_snow)
    weakened = rest[rng.random(rest.size) < .08]
    values[weakened, 3] *= rng.uniform(.12, .60, weakened.size)
    keep = np.ones(n, dtype=bool)
    if mode != 'raw':
        signal = values[:, 3] * np.exp(ATTENUATION * ranges)
        keep = signal >= LOW_INTENSITY
        if mode == 'hybrid':
            eligible = signal >= VERY_WEAK_INTENSITY
            uncertain = np.flatnonzero(eligible & ~keep)
            if uncertain.size and np.count_nonzero(eligible) > MIN_NEIGHBORS:
                xyz = values[:, :3]
                tree = cKDTree(xyz[eligible], balanced_tree=False, compact_nodes=False)
                distances, _ = tree.query(xyz[uncertain], k=[MIN_NEIGHBORS + 1])
                radii = np.minimum(RADIUS_CAP_M, .35 + .035 * ranges[uncertain])
                keep[uncertain] = distances[:, 0] <= radii
        elif mode != 'intensity_only':
            raise ValueError(f'지원하지 않는 점군 처리 방식: {mode}')
    raw = values.astype('<f4')
    removed_snow = k - int(np.count_nonzero(keep[replaced])) if k else 0
    counts = dict(snow_points=k, removed_snow_points=removed_snow,
                  removed_scene_points=n - int(np.count_nonzero(keep)) - removed_snow)
    return raw[keep].tobytes(), counts


class FrontCore:
    """전방 LiDAR 처리 본체(numpy만 씀). 작업 프로세스에서도, 주 프로세스에서도 돈다.

    눈 합성은 모든 빔에, 필터는 추적 높이대 ±0.3 m 점에만 적용하고, 추적 높이대(기본 0.55~2.3 m) 점만 내보낸다.
    노면 빔에서 생긴 공중의 눈 반사도 높이대에 들어오면 그대로 필터를 거친다. 이웃 반경 필터는 높이대 ±0.3 m 안의
    점끼리 본다(노면 점은 이웃으로 쓰지 않음). 표면 지지(직전 두 회전)는 SnowScanSupport.retain_indexed와 같은 규칙이다.
    """

    def __init__(self, mode, seed, roi, band=(.55, 2.3), voxel=.15, ground_z=0.):
        self.mode, self.roi, self.band, self.voxel, self.ground_z = mode, tuple(roi), tuple(band), voxel, ground_z
        self.rng = np.random.default_rng(seed)
        self.previous = {}
        self.stats = dict(packets=0, snow_points=0, snow_points_in_band=0, removed_snow_points=0, removed_scene_points=0,
                          voxel_dropped=0, discarded_without_sweep_support=0, out_points=0,
                          snow_ms=0., filter_ms=0., support_ms=0., processing_total_ms=0.)

    def _support(self, frame, data):
        phase = frame % 3
        prior = self.previous.setdefault(phase, deque(maxlen=2))
        height, along, across = np.floor(data[:, :3] / .24).astype(np.int64)[:, [2, 0, 1]].T
        stride = 1 << 16
        keys = (along * stride + across) * stride + height
        strong = data[:, 3] * np.exp(ATTENUATION * data[:, 4]) >= ANCHOR_STRENGTH
        keep = strong.copy()
        weak = np.flatnonzero(~strong)
        if len(prior) == 2 and weak.size and all(sweep.size for sweep in prior):
            offsets = [(dx * stride + dy) * stride for dx, dy in NEIGHBORS]
            query = keys[weak, None] + offsets
            supported = np.ones(weak.size, dtype=bool)
            for sweep in prior:
                index = np.searchsorted(sweep, query)
                hits = sweep[np.minimum(index, sweep.size - 1)] == query
                supported &= hits.any(axis=1)
            keep[weak] = supported
        prior.append(np.unique(keys[strong]))
        return keep

    def process(self, frame, matrix, raw):
        """matrix: 센서→월드 3x4. 반환: 추적 높이대 월드 좌표 N x 3(float32)."""
        start = time.perf_counter()
        stats, rng, mode, roi = self.stats, self.rng, self.mode, self.roi
        values = np.frombuffer(raw, dtype='<f4').reshape(-1, 4).astype(np.float64)
        ranges = np.sqrt(np.einsum('ij,ij->i', values[:, :3], values[:, :3]))
        clean = np.isfinite(values).all(axis=1) & (ranges > 2.5)
        values, ranges = values[clean], ranges[clean]
        n = len(values)
        # 1) 합성 눈(주 LiDAR와 같은 분포): 빔의 15%를 눈 반사로, 나머지의 8%를 약하게
        k = round(n * DEMO_FRACTION)
        replaced = rng.choice(n, k, replace=False) if k else np.zeros(0, dtype=np.int64)
        is_snow = np.zeros(n, dtype=bool)
        is_snow[replaced] = True
        if k:
            distance = ranges[replaced]
            factor = rng.uniform(np.minimum(.9, 2.5 / distance), .93)
            bright = rng.random(k) < .18
            reflectance = np.where(bright, rng.uniform(.45, .85, k), rng.uniform(.05, .55, k))
            values[replaced, :3] *= factor[:, None]
            values[replaced, 3] = reflectance * np.exp(-ATTENUATION * distance * factor)
            ranges[replaced] *= factor
        rest = np.flatnonzero(~is_snow)
        weakened = rest[rng.random(rest.size) < .08]
        values[weakened, 3] *= rng.uniform(.12, .60, weakened.size)
        t1 = time.perf_counter()
        # 2) 월드 좌표, 관심 구역, 추적 높이대 ±0.3 m
        m = np.asarray(matrix, dtype=np.float64).reshape(3, 4)
        x, y, z = values[:, 0], values[:, 1], values[:, 2]
        # 행렬 곱(@)은 OpenBLAS 스레드를 깨워 다른 코어를 점유할 수 있어 원소별 계산으로 한다(world_points_array와 같은 식).
        world = np.column_stack([m[r, 0] * x + m[r, 1] * y + m[r, 2] * z + m[r, 3] for r in range(3)])
        lo, hi = self.ground_z + self.band[0], self.ground_z + self.band[1]
        own = (np.abs(values[:, 0]) < 2.65) & (np.abs(values[:, 1]) < 1.3)
        near = ((roi[0] < world[:, 0]) & (world[:, 0] < roi[1]) & (roi[2] < world[:, 1]) & (world[:, 1] < roi[3])
                & (lo - .3 < world[:, 2]) & (world[:, 2] < hi + .3) & ~own)
        sub = np.flatnonzero(near)
        # 3) 같은 하이브리드 필터(세기 + 이웃 반경)
        keep = np.ones(sub.size, dtype=bool)
        if mode != 'raw' and sub.size:
            signal = values[sub, 3] * np.exp(ATTENUATION * ranges[sub])
            keep = signal >= LOW_INTENSITY
            if mode == 'hybrid':
                eligible = signal >= VERY_WEAK_INTENSITY
                uncertain = np.flatnonzero(eligible & ~keep)
                if uncertain.size and np.count_nonzero(eligible) > MIN_NEIGHBORS:
                    xyz = values[sub, :3]
                    tree = cKDTree(xyz[eligible], balanced_tree=False, compact_nodes=False)
                    distances, _ = tree.query(xyz[uncertain], k=[MIN_NEIGHBORS + 1])
                    radii = np.minimum(RADIUS_CAP_M, .35 + .035 * ranges[sub][uncertain])
                    keep[uncertain] = distances[:, 0] <= radii
        snow_sub = is_snow[sub]
        removed_snow = int(np.count_nonzero(snow_sub & ~keep))
        stats['packets'] += 1
        stats['snow_points'] += k
        stats['snow_points_in_band'] += int(np.count_nonzero(snow_sub))
        stats['removed_snow_points'] += removed_snow
        stats['removed_scene_points'] += int(np.count_nonzero(~keep)) - removed_snow
        final = sub[keep]
        final = final[(lo < world[final, 2]) & (world[final, 2] < hi)]
        if self.voxel and final.size:
            # 15 cm 격자마다 한 점: 가까운 면(트럭·건물)의 촘촘한 점만 줄고, 먼 오토바이 점(간격 13~20 cm)은 거의 그대로
            cells = np.floor(world[final] / self.voxel).astype(np.int64) + (1 << 20)
            keys = (cells[:, 0] << 42) | (cells[:, 1] << 21) | cells[:, 2]
            _, first = np.unique(keys, return_index=True)
            stats['voxel_dropped'] += int(final.size - first.size)
            final = final[np.sort(first)]
        t2 = time.perf_counter()
        # 4) 직전 두 회전의 표면 지지(약한 점)
        if mode == 'hybrid' and final.size:
            data = np.column_stack((world[final], values[final, 3], ranges[final]))
            supported = self._support(frame, data)
            stats['discarded_without_sweep_support'] += int(np.count_nonzero(~supported))
            final = final[supported]
        out = world[final].astype(np.float32)
        end = time.perf_counter()
        stats['out_points'] += len(out)
        stats['snow_ms'] += (t1 - start) * 1000
        stats['filter_ms'] += (t2 - t1) * 1000
        stats['support_ms'] += (end - t2) * 1000
        stats['processing_total_ms'] += (end - start) * 1000
        return out


class FastFrontSnow:
    """주 프로세스 쪽 창구. 기본은 작업 프로세스(front_lidar_worker.py)에서 처리해 주 LiDAR 처리와 동시에 돈다.

    CARLA 센서 콜백(on_packet)이 패킷을 받자마자 작업 프로세스로 넘기고, 주 루프는 result(frame)로 그 프레임 결과를 받는다.
    작업 프로세스를 띄울 수 없으면 같은 처리를 주 프로세스에서 한다.
    """

    def __init__(self, mode, seed, *, roi, band=(.55, 2.3), voxel=.15, parallel=True):
        self.cfg = dict(mode=mode, seed=seed, roi=list(roi), band=list(band), voxel=voxel)
        self.stats = dict(mode=mode, vectorized=True, output_band_m=list(band), voxel_m=voxel, parallel=False)
        self.inbox, self.results, self.stash = SimpleQueue(), SimpleQueue(), None
        self.proc, self.core = None, None
        if parallel:
            try:
                env = dict(os.environ, PYTHONPATH=str(Path(__file__).parent) + os.pathsep + os.environ.get('PYTHONPATH', ''),
                           OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', MKL_NUM_THREADS='1')
                self.proc = subprocess.Popen([sys.executable, '-B', str(Path(__file__).with_name('front_lidar_worker.py')),
                                              json.dumps(self.cfg)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=env)
                threading.Thread(target=self._writer, daemon=True).start()
                threading.Thread(target=self._reader, daemon=True).start()
                self.stats['parallel'] = True
            except OSError:
                self.proc = None
        if self.proc is None:
            self.core = FrontCore(**self.cfg)

    def on_packet(self, d):
        """CARLA 센서 스레드에서 부른다. 막히지 않게 큐에만 넣는다."""
        matrix = [v for row in d.transform.get_matrix()[:3] for v in row]
        self.inbox.put((d.frame, matrix, bytes(d.raw_data)))

    def _writer(self):
        while True:
            item = self.inbox.get()
            if item is None:
                break
            frame, matrix, raw = item
            try:
                self.proc.stdin.write(HEADER.pack(frame, len(raw), *matrix))
                self.proc.stdin.write(raw)
                self.proc.stdin.flush()
            except (BrokenPipeError, ValueError, OSError):
                break

    def _reader(self):
        stream = self.proc.stdout
        while True:
            head = read_exact(stream, RESULT.size)
            if not head:
                self.results.put(None)
                break
            frame, count, size = RESULT.unpack(head)
            stats = json.loads(read_exact(stream, size))
            points = np.frombuffer(read_exact(stream, count * 12), dtype='<f4').reshape(-1, 3)
            self.results.put((frame, points, stats))

    def result(self, frame, timeout=2.):
        """그 프레임의 전방 점(추적 높이대) 목록. 패킷이 빠진 프레임이면 빈 목록."""
        if self.proc is None:
            while True:
                f, matrix, raw = self.inbox.get(timeout=timeout)
                points = self.core.process(f, matrix, raw)   # 표면 지지 순서를 지키려고 지난 패킷도 처리
                if f >= frame:
                    self.stats.update(self.core.stats)
                    return [tuple(p) for p in points.tolist()] if f == frame else []
        while True:
            if self.stash is not None:
                item, self.stash = self.stash, None
            else:
                try:
                    item = self.results.get(timeout=timeout)
                except Empty:
                    raise RuntimeError('전방 LiDAR 결과가 2초 동안 오지 않았습니다')
            if item is None:
                raise RuntimeError('전방 LiDAR 작업 프로세스가 끝났습니다')
            f, points, stats = item
            self.stats.update(stats)
            if f < frame:
                continue
            if f > frame:
                self.stash = item
                return []
            return [tuple(p) for p in points.tolist()]

    def close(self):
        if self.proc is None:
            return
        self.inbox.put(None)
        try:
            self.proc.stdin.close()
        except OSError:
            pass
        try:
            self.proc.wait(timeout=2.)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        self.proc = None
