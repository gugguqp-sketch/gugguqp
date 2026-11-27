"""평가 전용 가시성 표본과 수신 점 매칭. 제어 입력으로 쓰지 않는다."""
import json
import math
import queue
import struct

import carla


class SectionMeasurement:
    def __init__(self, world, motorcycle, lidar, out):
        self.world, self.motorcycle, self.lidar = world, motorcycle, lidar
        self.out = out
        self.queue = queue.Queue(maxsize=32)
        self.dropped = 0
        self.active = False
        self.frames = {}
        self.pending = {}
        self.observations = []

    def capture(self, measurement, raw):
        if not self.active:
            return
        try:
            self.queue.put_nowait((measurement.frame, measurement.transform, raw))
        except queue.Full:
            self.dropped += 1

    def tick(self, snapshot, now):
        self.active = True
        target = snapshot.find(self.motorcycle.id).get_transform()
        source = snapshot.find(self.lidar.id).get_transform().location
        box = self.motorcycle.bounding_box
        inverse = target.get_inverse_matrix()
        center = carla.Location(x=box.location.x, y=box.location.y, z=box.location.z)
        target.transform(center)
        visible = False
        in_range = source.distance(center) <= 45
        if in_range:
            for z_offset in (0., box.extent.z * .65, -box.extent.z * .65):
                sample = center + carla.Location(z=z_offset)
                v = sample - source
                pitch = math.degrees(math.atan2(v.z, math.hypot(v.x, v.y)))
                if not -35 <= pitch <= 5:
                    continue
                hits = self.world.cast_ray(source, sample)
                if hits:
                    hit = min(hits, key=lambda point: source.distance(point.location))
                    visible = all(
                        abs(value) <= extent + .05
                        for value, extent in zip(self.relative(inverse, hit.location, box), (box.extent.x, box.extent.y, box.extent.z))
                    )
                if visible:
                    break
        self.frames[snapshot.frame] = dict(sim_s=now, in_range=in_range, visible=visible, points=None)
        self.pending[snapshot.frame] = (inverse, center, box)
        self.drain()

    @staticmethod
    def relative(matrix, location, box):
        xyz = (location.x, location.y, location.z, 1.)
        return tuple(sum(a*b for a,b in zip(row, xyz))-offset
                     for row,offset in zip(matrix,(box.location.x,box.location.y,box.location.z)))

    def drain(self):
        while True:
            try:
                frame, sensor, raw = self.queue.get_nowait()
            except queue.Empty:
                break
            data = self.pending.pop(frame, None)
            if data is None:
                continue
            inverse, center, box = data
            local_x, local_y, local_z = self.relative(sensor.get_inverse_matrix(), center, carla.BoundingBox())
            radius = math.sqrt(box.extent.x**2 + box.extent.y**2 + box.extent.z**2) + .10
            extents = (box.extent.x,box.extent.y,box.extent.z)
            count = 0
            for x,y,z,_ in struct.iter_unpack('<ffff',raw):
                if abs(x-local_x)>radius or abs(y-local_y)>radius or abs(z-local_z)>radius:
                    continue
                point = sensor.transform(carla.Location(x=x,y=y,z=z))
                if all(abs(v)<=e+.05 for v,e in zip(self.relative(inverse,point,box),extents)):
                    count += 1
            self.frames[frame]['points'] = count

    def finish(self):
        self.active = False
        self.drain()
        rows = [dict(frame=frame,**row) for frame,row in self.frames.items()]
        (self.out/'section-observations.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2)+'\n')
        return dict(frames=len(rows), unmatched_frames=sum(r['points'] is None for r in rows),
                    capture_drops=self.dropped, scope='가시성: 차체 중심 높이 3개 광선 근사. 관측: 일반 LiDAR 점과 같은 프레임 오토바이 차체 상자 매칭. 혼잡 시 다른 점 혼입 가능.')
