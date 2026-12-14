"""마트 앞 신호등의 상향 LiDAR 배경판 검출과 카메라 점등 위치 판독."""

from collections import deque
import math
from statistics import median
from struct import iter_unpack

import carla

from yongam_market_frontage import PANEL_MESH, matte_texture
from yongam_parking_gate_scene import mesh_blueprint

CAMERA_FOV = 80
LENS_PITCH_M = .36
LENS_IN_FRONT_M = .32
SAMPLE_S = .10
MAX_AGE_S = .30
GREEN_SAMPLES = 3
STOP_MARGIN_M = 2.0


def install_backplate(world, owned, lamp):
    """기본 등기구는 광선이 통과하므로 설치할 때만 등기구 위치를 사용한다."""
    center = lamp.get_light_boxes()[0].location
    center.x -= .27
    names = set(world.get_names_of_all_objects())
    pose = carla.Transform(center, carla.Rotation(pitch=90))
    panel = world.spawn_actor(mesh_blueprint(world, PANEL_MESH, .028), pose)
    owned.append(('signal-backplate', panel))
    for name in set(world.get_names_of_all_objects()) - names:
        world.apply_color_texture_to_object(name, carla.MaterialParameter.Diffuse, matte_texture(9, 12, 15))


def panel_center(scan, stop):
    """우리 차로 정지선 상공에서 얇고 세로로 긴 판의 실측 중심을 찾는다."""
    matrix = scan.transform.get_matrix()
    points = []
    for x, y, z, _ in iter_unpack('<ffff', scan.raw_data):
        if x <= 0 or z < 1.8:
            continue
        wx, wy, wz = (a*x + b*y + c*z + d for a, b, c, d in matrix[:3])
        if abs(wx-stop.x) < 2.0 and abs(wy-stop.y) < 1.6 and 4.2 < wz-stop.z < 7.2:
            points.append((wx, wy, wz))
    if len(points) < 10:
        return None
    xs, ys, zs = zip(*points)
    width, height = max(ys)-min(ys), max(zs)-min(zs)
    if max(xs)-min(xs) > .12 or not (.65 <= width <= 1.2 and .85 <= height <= 1.55):
        return None
    return (median(xs), (min(ys)+max(ys))/2, (min(zs)+max(zs))/2, len(points))


def read_lamps(image, panel):
    """실측 거리로 세 렌즈의 영상 위치와 검사 반경을 매 프레임 새로 계산한다."""
    x, y, z, _ = panel
    matrix = image.transform.get_inverse_matrix()
    focal = image.width / (2 * math.tan(math.radians(CAMERA_FOV/2)))
    pixels = image.raw_data
    samples = []
    for dz in (LENS_PITCH_M, 0., -LENS_PITCH_M):
        depth, side, up = (a*(x+LENS_IN_FRONT_M)+b*y+c*(z+dz)+d for a, b, c, d in matrix[:3])
        if depth <= 0:
            return 'unknown', []
        u = round(image.width/2 + focal*side/depth)
        v = round(image.height/2 - focal*up/depth)
        radius = max(1, round(.055*focal/depth))
        if min(u, v, image.width-1-u, image.height-1-v) < radius:
            return 'unknown', []
        red = green = blue = 0
        for row in range(v-radius, v+radius+1):
            for col in range(u-radius, u+radius+1):
                i = 4*(row*image.width+col)
                blue += pixels[i]
                green += pixels[i+1]
                red += pixels[i+2]
        count = (2*radius+1)**2
        samples.append(tuple(round(channel/count) for channel in (red, green, blue)))

    # 자동 노출로 흰색에 가까워져도 세 렌즈 사이 밝기 차이와 색의 방향을 함께 본다.
    brightness = [sum(rgb)/3 for rgb in samples]
    index = brightness.index(max(brightness))
    r, g, b = samples[index]
    runner_up = sorted(brightness)[1]
    if brightness[index] < max(115, 1.35*runner_up, runner_up+32):
        return 'unknown', samples
    if index == 0 and r > g+8 and r > b+25:
        return 'red', samples
    if index == 1 and min(r, g) > b+8:
        return 'yellow', samples
    if index == 2 and g > r+3 and g > b+8:
        return 'green', samples
    return 'unknown', samples


class SignalReader:
    """두 센서의 같은 프레임만 짝지어 사용한다. 신호 제어기와 상태값을 공유하지 않는다."""

    def __init__(self, world, owned, vehicle, stop, output):
        self.stop = stop
        self.output = output
        self.images = deque(maxlen=8)
        self.scans = deque(maxlen=8)
        self.last_frame = -1
        self.last_time = -math.inf
        self.color = 'unknown'
        self.confirmations = 0
        self.panel = None
        self.samples = []
        self.events = {}
        self.evidence = {}
        self.sensors = []
        physics_hz = round(1/world.get_settings().fixed_delta_seconds)
        # 기존 수평 LiDAR는 위쪽 5도까지만 보므로, 신호 구간에서만 상향 센서를 추가한다.
        for name, kind, pitch, attributes, queue in (
            ('signal-lidar', 'sensor.lidar.ray_cast', 0,
             dict(channels=64, range=36, horizontal_fov=36, points_per_second=physics_hz*4096,
                  rotation_frequency=physics_hz, upper_fov=60, lower_fov=2,
                  dropoff_general_rate=0., sensor_tick=0.), self.scans),
            ('signal-rgb', 'sensor.camera.rgb', 24,
             dict(image_size_x=640, image_size_y=480, fov=CAMERA_FOV, sensor_tick=SAMPLE_S), self.images),
        ):
            bp = world.get_blueprint_library().find(kind)
            for key, value in attributes.items():
                bp.set_attribute(key, str(value))
            mount = carla.Transform(carla.Location(x=-1.2, z=2.2), carla.Rotation(pitch=pitch))
            sensor = world.spawn_actor(bp, mount, attach_to=vehicle)
            owned.append((name, sensor))
            self.sensors.append(sensor)
            sensor.listen(queue.append)

    def update(self, frame, dt, now):
        scans = {scan.frame: scan for scan in self.scans.copy()}
        for image in self.images.copy():
            if image.frame <= self.last_frame or image.frame not in scans:
                continue
            age = (frame-image.frame)*dt
            if not 0 <= age <= MAX_AGE_S:
                continue
            if now-age-self.last_time > 1.6*SAMPLE_S:
                self.confirmations = 0
            self.last_time = now-age
            self.last_frame = image.frame
            self.panel = panel_center(scans[image.frame], self.stop)
            self.color, self.samples = 'unknown', []
            if self.panel is not None:
                self.color, self.samples = read_lamps(image, self.panel)
            self.confirmations = self.confirmations+1 if self.color == 'green' else 0
            if self.color != 'unknown' and self.color not in self.events:
                self.events[self.color] = round(now, 3)
                self.evidence[self.color] = image
            if self.confirmations == GREEN_SAMPLES:
                self.events.setdefault('confirmed_green', round(now, 3))
        if now-self.last_time > MAX_AGE_S:
            self.color, self.samples, self.panel = 'unknown', [], None
            self.confirmations = 0
        return self.confirmations >= GREEN_SAMPLES

    def draw(self, debug):
        if self.panel is None:
            return
        x, y, z, _ = self.panel
        color = carla.Color(2, 38, 48)
        # 표시는 카메라가 판독하는 렌즈 영역 밖에 그린다.
        for side in (-1, 1):
            for top in (-1, 1):
                p = carla.Location(x=x+.05, y=y+side*.59, z=z+top*.76)
                for end in (p-carla.Location(y=side*.18), p-carla.Location(z=top*.18)):
                    debug.draw_line(p, end, .035, color, life_time=.18)

    def close(self):
        for sensor in self.sensors:
            sensor.stop()

    def save_evidence(self):
        for color, image in self.evidence.items():
            image.save_to_disk(str(self.output / f'signal-{color}.png'))


class MarketApproach:
    """직선 끝의 지도 정지선까지 감속하고 두 센서의 녹색 확인으로만 통과한다."""

    def __init__(self, world, owned, vehicle, stop, output, *, stop_margin_m=STOP_MARGIN_M):
        self.world = world
        self.owned = owned
        self.vehicle = vehicle
        self.stop = stop
        self.output = output
        self.reader = None
        self.stop_margin_m = stop_margin_m
        self.events = {}
        self.allowed = False
        self.stopped_gap = None
        self.passed = False
        self.committed = False
        self.cross_hold = False
        self.veto_frames = 0

    def limit(self, now, frame, dt, gap, speed, target, *, cross_hold=False):
        if self.passed or gap > 30:
            return target
        if gap <= 0:
            if not self.allowed:
                raise RuntimeError('녹색 관측 없이 마트 앞 정지선을 통과했습니다.')
            self.passed = True
            self.events['crossed'] = round(now, 3)
            self.reader.close()
            return target
        if self.committed:
            return target
        if self.reader is None:
            self.reader = SignalReader(self.world, self.owned, self.vehicle, self.stop, self.output)
        green = self.reader.update(frame, dt, now)
        self.cross_hold = cross_hold
        if green and cross_hold:
            self.events.setdefault('green_held',round(now,3))
            self.veto_frames += 1
        self.allowed = green and not cross_hold
        if frame % 3 == 0:
            self.reader.draw(self.world.debug)
        if self.allowed:
            if gap <= 2.5:
                # 문턱에 가까워지면 신호등이 카메라 화각 위로 벗어난다.
                # 여유가 남아 있을 때부터 녹색이 연속 확인된 주행만 통과를 끝낸다.
                self.committed = True
            if 'release' not in self.events:
                self.events['release'] = round(now, 3)
                print('마트 앞 녹색 신호 3회 연속 확인 · 직진', flush=True)
            return target
        if speed < .08 and gap < self.stop_margin_m + 2. and self.stopped_gap is None:
            self.events['stopped'] = round(now, 3)
            self.stopped_gap = round(gap, 3)
            print(f'마트 앞 정지선까지 {gap:.2f} m · 신호 확인 중', flush=True)
        if cross_hold and gap <= self.stop_margin_m+.2:
            return 0.
        return min(target, math.sqrt(2*2.1*max(0., gap-self.stop_margin_m)))

    def record(self, gap):
        reader = self.reader
        active = reader is not None and not self.passed
        return dict(signal_gap_m=round(gap, 3), signal_permitted=active and self.allowed,
                    signal_color=reader.color if active else None, signal_cross_hold=active and self.cross_hold,
                    signal_frame=reader.last_frame if active else None,
                    signal_points=reader.panel[3] if active and reader.panel else 0,
                    signal_rgb=reader.samples if active else [],
                    signal_green_samples=reader.confirmations if active else 0)

    def report(self):
        events = dict(self.reader.events if self.reader else {}, **self.events)
        order = ['red', 'stopped', 'green', 'confirmed_green', 'crossed']
        verified = (all(k in events for k in order) and
                    all(events[a] < events[b] for a, b in zip(order, order[1:])) and
                    self.stopped_gap > 0)
        return dict(source='상향 LiDAR 배경판 + RGB 점등 위치 + 지도 정지선',
                    events=events, veto_frames=self.veto_frames, stop_gap_m=self.stopped_gap, verified=verified)
