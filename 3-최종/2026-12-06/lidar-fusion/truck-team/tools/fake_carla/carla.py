"""CARLA 없는 곳에서 트럭 시험 스크립트가 끝까지 도는지만 보는 가짜 carla 모듈(물리·센서는 아주 단순화).
판단 품질 검증용이 아님. 실행 흐름·이름 오류·기록 파일 생성 확인용."""
import math
import struct

_STATE = dict(world=None, opendrive='')


class Location:
    def __init__(self, x=0., y=0., z=0.):
        self.x, self.y, self.z = x, y, z

    def distance(self, o):
        return math.dist((self.x, self.y, self.z), (o.x, o.y, o.z))


class Rotation:
    def __init__(self, pitch=0., yaw=0., roll=0.):
        self.pitch, self.yaw, self.roll = pitch, yaw, roll


class Transform:
    def __init__(self, location=None, rotation=None):
        self.location = location or Location()
        self.rotation = rotation or Rotation()

    def get_matrix(self):
        c, s = math.cos(math.radians(self.rotation.yaw)), math.sin(math.radians(self.rotation.yaw))
        l = self.location
        return [[c, -s, 0, l.x], [s, c, 0, l.y], [0, 0, 1, l.z], [0, 0, 0, 1]]


class Vector3D:
    def __init__(self, x=0., y=0., z=0.):
        self.x, self.y, self.z = x, y, z

    def length(self):
        return math.sqrt(self.x ** 2 + self.y ** 2 + self.z ** 2)


class VehicleControl:
    def __init__(self, throttle=0., steer=0., brake=0., hand_brake=False, manual_gear_shift=False, gear=0):
        self.throttle, self.steer, self.brake, self.hand_brake = throttle, steer, brake, hand_brake
        self.manual_gear_shift, self.gear = manual_gear_shift, gear


class Color:
    def __init__(self, r=0, g=0, b=0, a=255):
        self.r, self.g, self.b, self.a = r, g, b, a


class _Debug:
    def __init__(self):
        self.calls = 0

    def draw_point(self, *a, **k):
        self.calls += 1

    def draw_line(self, *a, **k):
        self.calls += 1

    def draw_string(self, *a, **k):
        self.calls += 1


class _BB:
    def __init__(self, ex, ey, ez=1.):
        self.extent = Vector3D(ex, ey, ez)
        self.location = Vector3D(0, 0, ez)


class _BP:
    def __init__(self, id):
        self.id = id; self.attrs = {}

    def set_attribute(self, k, v):
        self.attrs[k] = v

    def has_attribute(self, k):
        return True


class _Lib:
    def find(self, id):
        return _BP(id)

    def filter(self, id):
        return [_BP(id)]


SIZES = {'vehicle.tesla.model3': (2.4, 1.05), 'vehicle.carlamotors.european_hgv': (5.3, 1.3),
         'vehicle.kawasaki.ninja': (1.1, 0.4)}


class Actor:
    _next = 100

    def __init__(self, world, bp, tr, parent=None):
        Actor._next += 1
        self.id, self.type_id, self.world, self.parent = Actor._next, bp.id, world, parent
        self.attrs = bp.attrs
        self.tr = Transform(Location(tr.location.x, tr.location.y, tr.location.z), Rotation(yaw=tr.rotation.yaw))
        ex, ey = SIZES.get(bp.id, (2.3, 1.0))
        self.bounding_box = _BB(ex, ey)
        self.v = 0.; self.control = VehicleControl(); self.physics = True
        self.cb = None; self.is_listening = False; self.alive = True

    def get_transform(self):
        if self.parent is not None:
            p = self.parent.tr
            return Transform(Location(p.location.x, p.location.y, p.location.z + 2.2), Rotation(yaw=p.rotation.yaw))
        return Transform(Location(self.tr.location.x, self.tr.location.y, self.tr.location.z), Rotation(yaw=self.tr.rotation.yaw))

    def get_location(self):
        return self.get_transform().location

    def get_velocity(self):
        y = math.radians(self.tr.rotation.yaw)
        return Vector3D(self.v * math.cos(y), self.v * math.sin(y), 0)

    def apply_control(self, c):
        self.control = c

    def get_control(self):
        return self.control

    def set_transform(self, t):
        self.tr = Transform(Location(t.location.x, t.location.y, t.location.z), Rotation(yaw=t.rotation.yaw))

    def set_simulate_physics(self, on):
        self.physics = on

    def get_physics_control(self):
        return None

    def listen(self, cb):
        self.cb = cb; self.is_listening = True

    def stop(self):
        self.is_listening = False

    def destroy(self):
        self.alive = False
        return True


class _Settings:
    def __init__(self):
        self.synchronous_mode = False; self.fixed_delta_seconds = None
        self.substepping = False; self.max_substep_delta_time = .01; self.max_substeps = 10


class _Snap:
    def __init__(self, frame, t):
        self.frame = frame

        class TS:
            pass
        self.timestamp = TS(); self.timestamp.elapsed_seconds = t


class _WP:
    def __init__(self, x, y, yaw=0., road=0, lane=0, s=0.):
        self.transform = Transform(Location(x, y, 0.), Rotation(yaw=yaw))
        self.road_id, self.lane_id, self.s = road, lane, s

    def previous(self, step):
        # 가짜 지도: 도로 3 차로 1(남쪽 진행)의 뒤쪽 = 북쪽으로 곧게 이어진다고 봄
        if self.road_id == 3 and self.lane_id == 1:
            return [_Map().get_waypoint_xodr(3, 1, self.s + step)]
        return []


def _fake_road_z(y):
    """FAKE_ELEV=1: 실제 지도처럼 북쪽 도로(도로 3) 높이(교차로 0 m → 84 m 지점 −3 m)."""
    import os
    if not os.environ.get('FAKE_ELEV'):
        return 0.
    s = -10.6 - y
    if s <= 0:
        return 0.
    if s >= 84.06:
        return -3.
    return -0.00136967809317 * s * s + 1.12645864068e-05 * s ** 3


class _Map:
    def get_waypoint(self, loc, project_to_road=True, lane_type=None):
        w = _WP(loc.x, loc.y)
        w.transform.location.z = _fake_road_z(loc.y)
        return w

    def to_opendrive(self):
        return _STATE['opendrive']

    def get_waypoint_xodr(self, road, lane, s):
        if road == 3:
            return _WP(-1.65 if lane > 0 else 1.65, -10.6 - s, 90. if lane > 0 else -90., road, lane, s)
        if road == 1:
            return _WP(1.65 if lane > 0 else -1.65, 10.6 + s, -90. if lane > 0 else 90., road, lane, s)
        if road == 2:      # 동쪽 도로: 차로 1·2 = 서쪽(교차로 방향) 진행
            return _WP(10.3 + s, -1.65 - 3.3 * (abs(lane) - 1) if lane > 0 else 1.65 + 3.3 * (abs(lane) - 1),
                       180. if lane > 0 else 0., road, lane, s)
        if road == 4:      # 서쪽 도로: 차로 1·2 = 동쪽(교차로 방향) 진행
            return _WP(-10.3 - s, 1.65 + 3.3 * (abs(lane) - 1) if lane > 0 else -1.65 - 3.3 * (abs(lane) - 1),
                       0. if lane > 0 else 180., road, lane, s)
        return _WP(0, 0)


class _Data:
    pass


class World:
    def __init__(self):
        self.settings = _Settings(); self.actors = []; self.t = 0.; self.frame = 0; self.lidar_phase = 0.
        self.debug = _Debug()

    def get_map(self):
        return _Map()

    def get_spectator(self):
        if not hasattr(self, '_spec'):
            self._spec = Actor(self, _BP('spectator'), Transform())
        return self._spec

    def get_actors(self):
        return [a for a in self.actors if a.alive]

    def get_settings(self):
        s = _Settings(); s.__dict__.update(self.settings.__dict__); return s

    def apply_settings(self, s):
        self.settings = s

    def get_blueprint_library(self):
        return _Lib()

    def try_spawn_actor(self, bp, tr, attach_to=None):
        a = Actor(self, bp, tr, attach_to); self.actors.append(a); return a

    spawn_actor = try_spawn_actor

    def get_snapshot(self):
        return _Snap(self.frame, self.t)

    def tick(self, timeout=None):
        dt = self.settings.fixed_delta_seconds or 1 / 30
        for a in self.actors:
            if a.alive and a.parent is None and a.physics and a.type_id.startswith('vehicle.'):
                moto = a.type_id in ('vehicle.kawasaki.ninja', 'vehicle.yamaha.yzf')
                c = a.control
                acc = (7. if moto else 4.) * c.throttle - 9. * c.brake
                a.v = max(0., a.v + acc * dt)
                yaw = math.radians(a.tr.rotation.yaw)
                rear, wb = (.7, 1.4) if moto else (1.4, 2.9)
                rx, ry = a.tr.location.x - rear * math.cos(yaw), a.tr.location.y - rear * math.sin(yaw)   # 뒤 차축 기준 자전거 모델
                rx += a.v * math.cos(yaw) * dt; ry += a.v * math.sin(yaw) * dt
                yaw += a.v * math.tan(c.steer * math.radians(40 if moto else 70)) / wb * dt
                a.tr.rotation.yaw = math.degrees(yaw)
                a.tr.location.x = rx + rear * math.cos(yaw); a.tr.location.y = ry + rear * math.sin(yaw)
        self.t += dt; self.frame += 1
        if self.t - self.lidar_phase >= .1 - 1e-9:
            self.lidar_phase = self.t
            for s in self.actors:
                if s.alive and s.type_id == 'sensor.lidar.ray_cast' and s.is_listening:
                    s.cb(self._scan(s))
        return self.frame

    def _scan(self, s):
        tr = s.get_transform(); rng = float(s.attrs.get('range', 45))
        pts = []
        for a in self.actors:
            if not a.alive or a.parent is not None or a is s.parent or not a.type_id.startswith('vehicle.') \
                    or a.tr.location.z < -50:
                continue
            ex, ey = a.bounding_box.extent.x, a.bounding_box.extent.y
            yaw = math.radians(a.tr.rotation.yaw); c, si = math.cos(yaw), math.sin(yaw)
            n = max(3, int(2 * ex / .25))
            for i in range(n + 1):
                for j in range(5):
                    lx, ly = -ex + 2 * ex * i / n, -ey + 2 * ey * j / 4
                    wx = a.tr.location.x + lx * c - ly * si; wy = a.tr.location.y + lx * si + ly * c
                    for wz in (.6, 1.2, 1.8) if 'ninja' not in a.type_id else (.6, 1.1):
                        pts.append((wx, wy, wz))
        # 방위각 1도 칸마다 가장 가까운 것만 남김(가림 흉내)
        best = {}
        for wx, wy, wz in pts:
            dx, dy = wx - tr.location.x, wy - tr.location.y
            r = math.hypot(dx, dy)
            if r > rng or r < 1:
                continue
            b = int(math.degrees(math.atan2(dy, dx)) // 1)
            if b not in best or r < best[b][0] - .3:
                best[b] = (r, [])
            if r <= best[b][0] + .3:
                best[b][1].append((wx, wy, wz))
        yaw = math.radians(tr.rotation.yaw); c, si = math.cos(yaw), math.sin(yaw)
        raw = b''
        for _, ps in best.values():
            for wx, wy, wz in ps:
                dx, dy, dz = wx - tr.location.x, wy - tr.location.y, wz - tr.location.z
                raw += struct.pack('<ffff', dx * c + dy * si, -dx * si + dy * c, dz, 1.)
        d = _Data(); d.timestamp = self.t; d.transform = tr; d.raw_data = raw; d.frame = self.frame
        return d


class Client:
    def __init__(self, host, port):
        if _STATE['world'] is None:
            _STATE['world'] = World()

    def set_timeout(self, t):
        pass

    def get_world(self):
        return _STATE['world']

    def get_server_version(self):
        return '0.9.15'
