"""팀 시연의 LiDAR 입력, 방향별 최근 관측과 차량 판단을 한 번에 저장한다."""
import base64
import gzip
import json
import math

from forward_lidar_coverage import ForwardLidarCoverage


class FusionObservation:
    def __init__(self, out, route, scene, roadside_guard, record=True):
        self.coverage = ForwardLidarCoverage()
        self.roadside_guard = roadside_guard
        self.travel_m = 0.
        self.last_xy = None
        self.packets = []
        self.count = 0
        self.stream = gzip.open(out / 'space-replay.jsonl.gz', 'xt', compresslevel=1, encoding='utf-8') if record else None
        if self.stream is not None:
            self.write(dict(version=2, scene=scene, route=route))

    def write(self, row):
        self.stream.write(json.dumps(row, ensure_ascii=False, separators=(',', ':')) + '\n')

    def measure(self, frame, stamp, transform, raw):
        self.coverage.observe(stamp, self.travel_m, raw)
        if self.stream is not None:
            self.packets.append([frame, stamp, transform.get_matrix(), base64.b64encode(raw).decode('ascii')])
            self.count += 1

    def evaluate(self, stamp, ego):
        xy = (ego['x'], ego['y'])
        if self.last_xy is not None:
            self.travel_m += math.dist(self.last_xy, xy)
        self.last_xy = xy
        status = self.coverage.evaluate(stamp, self.travel_m)
        west_aligned = ego['x'] < -18. and -3.0 < ego['y'] < -.3 and abs(abs(ego['yaw']) - 180.) < 12.
        status['driving_guard'] = self.roadside_guard and west_aligned
        status['hold'] = status['driving_guard'] and not status['ready']
        return status

    def record(self, now, stamp, ego, index, walker, bike, walker_input, launch_request, stop, coverage, snow_mode):
        if self.stream is None:
            return
        self.write(dict(sim_s=now, stamp=stamp, ego=ego, index=index, walker_xy=walker, bike_xy=bike,
                        walker_input=walker_input, launch_request=launch_request, stop=stop,
                        inspection_m_s=0., coverage=coverage, mode=snow_mode, packets=self.packets))
        self.packets.clear()

    def close(self):
        stream, self.stream = self.stream, None
        self.packets.clear()
        if stream is not None:
            stream.close()
