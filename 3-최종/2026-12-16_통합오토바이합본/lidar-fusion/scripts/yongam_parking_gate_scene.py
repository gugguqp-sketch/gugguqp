"""OpenDRIVE 주차장 진입로와 실제 충돌 메시로 만든 지하 램프."""

import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import carla
from yongam_follow_camera import follow_pose

ROAD_ID = 80
RAMP_S = 28.0
GATE_DISTANCE_M = 14.0
CUBE = '/Engine/BasicShapes/Cube.Cube'
ROOT = Path(__file__).resolve().parents[1]
MAP = ROOT / 'maps/parking-ramp-demo.xodr'
YONGAM = ROOT / 'maps/yongam-parking-v3/korean-shops-signal-v14.json'
LINK_ID = 81
MARKET_SIGNAL = 'T910_STRAIGHT_LEFT'
LINK_LENGTH = 20.6
WEST_END_X = -116.3
ENTRY_LANE_Y = 1.65
ENTRANCE_GATE_S = 5.4
ROAD_END_S = 85.0
DECK_START_S = 54.0
DECK_STOP_S = 70.0
ROUTE_STEP_M = .24


def attach_garage(base_path, target):
    base = ET.parse(base_path)
    root = base.getroot()
    root.find("./road[@id='4']/signals/signal[@id='91001']").set('name', MARKET_SIGNAL)
    garage = ET.parse(MAP).getroot().find('road')
    link = ET.parse(MAP).getroot().find('road')
    link.attrib.update(name='Yongam west T to garage', id=str(LINK_ID),
                       length=str(LINK_LENGTH), junction='910')
    link.find('planView').clear()
    link.find('elevationProfile').clear()
    geometry = ET.SubElement(link.find('planView'), 'geometry', s='0',
                             x=str(WEST_END_X), y=str(ENTRY_LANE_Y), hdg=str(math.pi), length=str(LINK_LENGTH))
    ET.SubElement(geometry, 'line')
    ET.SubElement(link.find('elevationProfile'), 'elevation', s='0', a='0', b='0', c='0', d='0')
    # The T junction provides the street surface. The portal shoulders start
    # beyond the junction, keeping pavement out of its shared road surface.
    lanes = link.find('lanes')
    section, *deck_sections = lanes.findall('laneSection')
    for deck_section in deck_sections:
        lanes.remove(deck_section)
    section.remove(section.find('left'))
    section.find('right').remove(section.find('./right/lane[@id="-2"]'))
    link.find('./lanes/laneSection/center/lane/roadMark').set('type', 'none')
    link.find('./lanes/laneSection/right/lane/roadMark').set('type', 'none')
    for item in garage.findall('./planView/geometry'):
        item.set('x', str(WEST_END_X-LINK_LENGTH-float(item.get('x'))))
        item.set('y', str(ENTRY_LANE_Y-float(item.get('y'))))
        item.set('hdg', str(math.pi+float(item.get('hdg'))))

    def road_links(road, predecessor, successor=None):
        refs = ET.Element('link')
        road.insert(0, refs)
        ET.SubElement(refs, 'predecessor', elementType='road', elementId=str(predecessor), contactPoint='end')
        lane = road.find('./lanes/laneSection/right/lane[@id="-1"]')
        lanes = ET.Element('link')
        lane.insert(0, lanes)
        ET.SubElement(lanes, 'predecessor', id='-1')
        if successor is not None:
            ET.SubElement(refs, 'successor', elementType='road', elementId=str(successor), contactPoint='start')
            ET.SubElement(lanes, 'successor', id='-1')

    road_links(link, 4, ROAD_ID)
    road_links(garage, LINK_ID)
    garage.find('./lanes/laneSection/right/lane[@id="-1"]/link').append(ET.Element('successor', id='-1'))
    junction = root.find('./junction[@id="910"]')
    connection = ET.Element('connection', id='8', incomingRoad='4', connectingRoad=str(LINK_ID), contactPoint='start')
    ET.SubElement(connection, 'laneLink', {'from':'-1', 'to':'-1'})
    junction.insert(len(junction.findall('connection')), connection)
    index = list(root).index(root.find('junction'))
    root.insert(index, link)
    root.insert(index+1, garage)
    ET.indent(base)
    base.write(target, encoding='utf-8', xml_declaration=True)


def load_garage(client, world, result_root):
    road_map = world.get_map()
    loaded = ET.fromstring(road_map.to_opendrive())
    loaded_ramp = loaded.find(f'road[@id="{ROAD_ID}"]')
    closed_frontage = any(a.attributes.get('role_name') == 'yongam_scenery_west_frontage'
                         for a in world.get_actors().filter('static.prop.*'))
    if (loaded.find(f"./road[@id='4']/signals/signal[@name='{MARKET_SIGNAL}']") is None or
            not road_map.get_waypoint_xodr(LINK_ID, -1, 5) or
            not road_map.get_waypoint_xodr(ROAD_ID, -1, DECK_STOP_S) or
            loaded_ramp is None or len(loaded_ramp.findall('./lanes/laneSection')) < 2 or closed_frontage):
        from yongam_urban_scene import run as install_yongam
        cfg = json.loads(YONGAM.read_text())
        cfg.setdefault('outer_start_stations', [25., 50., 85., 110., 135., 158.])
        cfg['west_frontage'] = False
        cfg['outer_reserved_areas'] = [[-166.0, 35.0, -141.8, 71.0]]
        # 마트 직진 연결로가 있는 지도에서만 1차로를 직진·좌회전 겸용으로 표시한다.
        markings = json.loads((ROOT / cfg['direction_markings']).read_text())
        approach = next(m for m in markings['markings'] if (m['road'], m['lane']) == (4, -1))
        approach.update(kind='straight_left', label='마트 진입 직진·좌회전', connectors=[LINK_ID, 202])
        markings['scope'] = '마트 앞 1차로 직진·좌회전, 2차로 우회전'
        marking_file = result_root / 'market-markings.json'
        marking_file.write_text(json.dumps(markings, ensure_ascii=False, indent=2), encoding='utf-8')
        cfg['direction_markings'] = str(marking_file.resolve())
        attached_map = result_root / 'yongam-with-garage.xodr'
        attach_garage(ROOT / cfg['map_file'], attached_map)
        cfg['map_file'] = str(attached_map.resolve())
        scene_cfg = result_root / 'yongam-with-garage.json'
        scene_cfg.write_text(json.dumps(cfg, ensure_ascii=False, indent=2), encoding='utf-8')
        install_yongam(result_root / 'map-build', scene_cfg)
        world = client.get_world()
        road_map = world.get_map()
    west = road_map.get_waypoint_xodr(4, -1, 105.8)
    connector = road_map.get_waypoint_xodr(LINK_ID, -1, LINK_LENGTH-.2)
    if west is None or connector is None or not any(p.road_id == LINK_ID for p in west.next(.5)) or not any(
        p.road_id == ROAD_ID for p in connector.next(.5)
    ):
        raise RuntimeError('용암 서쪽 도로와 주차장 차로 연결을 확인하지 못했습니다.')
    world.set_weather(carla.WeatherParameters(
        cloudiness=24, sun_altitude_angle=63, sun_azimuth_angle=140, fog_density=0, fog_falloff=0,
    ))
    return world


def waypoint(road_map, station):
    point = road_map.get_waypoint_xodr(ROAD_ID, -1, min(ROAD_END_S-.2, max(.1, station)))
    if point is None:
        raise RuntimeError(f'주차장 경로 {station:.1f}m 지점이 없습니다.')
    return point.transform


def road_transform(road_map, station, lateral, height):
    center = waypoint(road_map, station)
    yaw = math.radians(center.rotation.yaw)
    return carla.Transform(carla.Location(
        x=center.location.x - math.sin(yaw)*lateral,
        y=center.location.y + math.cos(yaw)*lateral,
        z=center.location.z + height,
    ), carla.Rotation(yaw=center.rotation.yaw))


def ramp_transform(road_map, ahead, lateral, height):
    transform = road_transform(road_map, RAMP_S + ahead, lateral, height)
    transform.rotation.yaw = 0
    return transform


def mesh_blueprint(world, asset, scale):
    bp = world.get_blueprint_library().find('static.prop.mesh')
    bp.set_attribute('mesh_path', asset)
    bp.set_attribute('mass', '0')
    bp.set_attribute('scale', str(scale))
    bp.set_attribute('role_name', 'yongam_clearance_demo')
    return bp


def cube_blueprint(world, scale):
    return mesh_blueprint(world, CUBE, scale)


def spawn_cube(world, owned, name, transform, scale):
    actor = world.spawn_actor(cube_blueprint(world, scale), transform)
    owned.append((name, actor))
    return actor


def entrance_transform(road_map, ahead, lateral, height):
    ref = waypoint(road_map, ENTRANCE_GATE_S)
    yaw = math.radians(ref.rotation.yaw)
    return carla.Transform(carla.Location(
        x=ref.location.x + ahead*math.cos(yaw) - lateral*math.sin(yaw),
        y=ref.location.y + ahead*math.sin(yaw) + lateral*math.cos(yaw),
        z=ref.location.z + height,
    ), carla.Rotation(yaw=ref.rotation.yaw))


def entrance(world, owned, placement):
    # A through opening in the ground floor, in the old street-facing wall's place.
    for side in (-1, 1):
        p = side * 2.83
        for name, z, size in (('base', .34, .68), ('column', 1.6, 1.27),
                              ('upper-column', 2.85, 1.27)):
            spawn_cube(world, owned, f'entrance-{name}-{side}', placement(-2.25, p, z), size)
        for tile, ahead in enumerate((.1, 2.5, 4.9)):
            spawn_cube(world, owned, f'entrance-wall-{side}-{tile}', placement(ahead, side*3.28, 1.28), 2.52)
        for tile, z in enumerate((4.1, 5.64)):
            spawn_cube(world, owned, f'entrance-upper-{side}-{tile}', placement(-1.82, side*2.66, z), 1.6)
    for index in range(-2, 3):
        spawn_cube(world, owned, f'entrance-lintel-{index}', placement(-2.1, index*1.12, 4.04), 1.17)
        spawn_cube(world, owned, f'entrance-wall-top-{index}', placement(-2.1, index*1.12, 5.15), 1.17)
    # Backdrop for returning rays beyond the bar. The driveway bends before it.
    for index in range(3):
        spawn_cube(world, owned, f'entrance-rear-{index}', placement(14.6, (index-1)*1.83, .92), 1.9)


def mark_entrance(world, placement):
    def line(a, b, color, size):
        world.debug.draw_line(placement(*a).location, placement(*b).location,
                              thickness=size, color=color, life_time=.43)

    light = carla.Color(1, 1, 1)
    yellow = carla.Color(1, 1, 0)
    dark = carla.Color(0, 0, 0)
    for side in (-1, 1):
        for index in range(6):
            x = -3.7 + .67*index
            y = side * 1.9
            line((x, y, .08), (x+.30, y, .08), yellow, .065)
            line((x+.30, y, .08), (x+.58, y, .08), dark, .065)
    line((-3.1, -1.6, .027), (-3.1, 1.6, .027), light, .047)
    line((2.1, 0, .025), (3.7, 0, .025), light, .051)
    line((3.7, 0, .025), (4.06, -.41, .025), light, .051)
    line((3.7, 0, .025), (3.15, -.41, .025), light, .051)


def structure(world, owned, road_map, placement):
    # Cover the bend between the entrance and the enclosed ramp as well.
    for index, station in enumerate(range(8, 35, 2)):
        center = road_transform(road_map, station, 0, 7.34)
        spawn_cube(world, owned, f'covered-turn-roof-{index}', center, 5.7)
        for side in (-1, 1):
            wall = road_transform(road_map, station, side*4.55, 2.28)
            spawn_cube(world, owned, f'covered-turn-wall-{side}-{index}', wall, 4.5)
    for index, ahead in enumerate(range(6, 25, 3)):
        for side in (-1, 1):
            spawn_cube(world, owned, f'wall-{side}-{index}', placement(ahead, side * 3.79, 1.72), 3.5)
    for index, ahead in enumerate((7, 12, 17, 22)):
        spawn_cube(world, owned, f'ceiling-{index}', placement(ahead, 0, 6.04), 5.35)
    for index in range(4):
        point = placement(GATE_DISTANCE_M - 1.5 + .47*index, 1.82, .17)
        spawn_cube(world, owned, f'island-{index}', point, .43)


def mark_garage(world, placement):
    blue, red = carla.Color(14, 31, 61), carla.Color(64, 19, 14)
    yellow, black = carla.Color(75, 48, 8), carla.Color(17, 19, 20)
    white = carla.Color(56, 56, 51)

    def line(a, b, color, size):
        world.debug.draw_line(placement(*a).location, placement(*b).location, thickness=size,
                              color=color, life_time=.32)

    for side in (-1, 1):
        for start in range(5, 24, 3):
            y = side * 2.032
            line((start, y, .84), (start+3, y, .84), blue, .071)
            line((start, y, .58), (start+3, y, .58), red, .071)
        for i in range(10):
            a = 5 + i * 1.8
            line((a, side*1.87, .11), (a+.8, side*1.87, .11), yellow, .081)
            line((a+.8, side*1.87, .11), (a+1.6, side*1.87, .11), black, .081)
    # 차선 중앙의 화살표와 게이트 정지선
    line((2.1, 0, .025), (4.3, 0, .025), white, .054)
    line((3.7, -.43, .025), (4.3, 0, .025), white, .054)
    line((3.7, .43, .025), (4.3, 0, .025), white, .054)
    line((10.7, -1.65, .029), (10.7, 1.65, .029), white, .065)
    # 천장 입구 트림과 단순 P 입구 표시
    line((4.43, -2, 3.56), (4.43, 2, 3.56), blue, .11)
    line((4.42, -.15, 3.45), (4.42, -.15, 4.05), white, .030)
    line((4.42, -.15, 4.05), (4.42, .22, 4.05), white, .030)
    line((4.42, .22, 4.05), (4.42, .22, 3.76), white, .030)
    line((4.42, .22, 3.76), (4.42, -.15, 3.76), white, .030)


def continuous_station(location, route, route_index, approach_count):
    """가장 가까운 경로 점의 인덱스 대신 차량을 인접 선분 위에 투영한다."""
    if route_index < approach_count:
        return 0.0
    projections = []
    for i in range(max(approach_count, route_index-1), min(route_index+1, len(route)-1)):
        x, y = route[i]
        target_x, target_y = route[i+1]
        dx, dy = target_x-x, target_y-y
        fraction = ((location.x-x)*dx + (location.y-y)*dy) / (dx*dx+dy*dy)
        t = min(1.0, max(0.0, fraction))
        distance = math.hypot(location.x-x-t*dx, location.y-y-t*dy)
        projections.append((distance, (i-approach_count+1+t)*ROUTE_STEP_M))
    return min(projections)[1]


def interpolate_pose(a, b, fraction):
    def blend(x, y):
        return x+(y-x)*fraction
    yaw_delta = (b.rotation.yaw-a.rotation.yaw+180)%360-180
    return carla.Transform(
        carla.Location(x=blend(a.location.x, b.location.x),
                       y=blend(a.location.y, b.location.y),
                       z=blend(a.location.z, b.location.z)),
        carla.Rotation(yaw=a.rotation.yaw+yaw_delta*fraction,
                       pitch=blend(a.rotation.pitch, b.rotation.pitch)),
    )


class GarageCamera:
    def __init__(self, road_map, spectator, dt):
        self.road = road_map
        self.spectator = spectator
        self.pose = None
        self.alpha = 1.0-math.exp(-dt/.14)

    def update(self, vehicle, station):
        target = follow_pose(vehicle)
        if station > .7:
            deck_mix = min(1.0, max(0.0, (station-DECK_START_S)/8))
            seat = road_transform(self.road, station-4.3-2.35*deck_mix, 0, 2.48+.14*deck_mix)
            p = vehicle.location
            aim = math.degrees(math.atan2(p.y-seat.location.y, p.x-seat.location.x))
            seat.rotation = carla.Rotation(yaw=aim, pitch=-8-2*deck_mix)
            t = min(1.0, (station-.7)/5.8)
            target = interpolate_pose(target, seat, t*t*(3-2*t))
        self.pose = target if self.pose is None else interpolate_pose(self.pose, target, self.alpha)
        self.spectator.set_transform(self.pose)
        return self.pose


def start_pose(road_map):
    return road_map.get_waypoint_xodr(4, -1, 99.0).transform


def route_points(road_map, west_start_s=96.0, *, preview=None):
    starts = [(4, west_start_s+i*.25) for i in range(round((106.0-west_start_s)/.25))]
    approach = [(LINK_ID, .15+i*.25) for i in range(82)]
    approach_count = len(starts) + len(approach)
    garage = [(ROAD_ID, index*ROUTE_STEP_M) for index in range(1, int((ROAD_END_S-.2)/ROUTE_STEP_M)+1)]
    points = []
    for road, station in starts+approach+garage:
        point = road_map.get_waypoint_xodr(road, -1, station).transform.location
        points.append((point.x, point.y))
        if preview is not None:
            preview.append(dict(x=point.x, y=point.y, z=point.z))
    return points, approach_count


def follow_route(transform, points, route_index, geometry):
    here = (transform.location.x, transform.location.y)
    search = range(max(0, route_index-6), min(len(points), route_index+40))
    closest = min(search, key=lambda index: math.dist(here, points[index]))
    offset = math.dist(here, points[closest])
    if offset > 1.15:
        raise RuntimeError(f'주차장 차로 중심에서 {offset:.2f}m 벗어남: {transform}')
    target = points[min(closest+11, len(points)-1)]
    dx, dy = target[0]-here[0], target[1]-here[1]
    yaw = math.radians(transform.rotation.yaw)
    lateral = dy*math.cos(yaw)-dx*math.sin(yaw)
    wheel_angle = math.atan2(2*geometry['wheelbase_m']*lateral, max(.1, dx*dx+dy*dy))
    steer = wheel_angle / math.radians(geometry['max_angle_deg'])
    return max(-.68, min(.68, steer)), closest
