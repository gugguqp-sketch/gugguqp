"""지하 주차층의 바닥, 주차면, 기둥과 주차 차량."""

import carla

from yongam_market_frontage import PANEL_MESH, matte_texture
from yongam_parking_gate_scene import mesh_blueprint, road_transform, spawn_cube

SLAB_LENGTH_M = 48.0
SLAB_WIDTH_M = 36.5
SLAB_DEPTH_M = .5
FLOOR_TOP_M = .025
CEILING_M = 3.62


def build(world, owned, road, layout="original"):
    def placement(station, lateral, height):
        return road_transform(road, station, lateral, height)

    def panels(name, layouts, color):
        names = set(world.get_names_of_all_objects())
        for index, (transform, scale, collision) in enumerate(layouts):
            actor = world.spawn_actor(mesh_blueprint(world, PANEL_MESH, scale), transform)
            owned.append((f'{name}-{index}', actor))
            if not collision:
                actor.set_collisions(False)
        rendered = set(world.get_names_of_all_objects()) - names
        if len(rendered) != len(layouts):
            raise RuntimeError(f'지하 주차층 {name} 재질을 지정할 수 없습니다.')
        texture = matte_texture(*color)
        for surface in sorted(rendered):
            world.apply_color_texture_to_object(surface, carla.MaterialParameter.Diffuse, texture)

    slab_scale = .64
    half_depth = SLAB_DEPTH_M * slab_scale / 2
    panels('deck-floor', [(placement(68.72, 0, FLOOR_TOP_M-half_depth), slab_scale, True)],
           (10, 34, 17))
    panels('deck-ceiling', [(placement(68.72, 0, CEILING_M+half_depth), slab_scale, True)],
           (62, 67, 64))
    for index in range(7):
        s = 55.4 + 4.16*index
        for side in (-1, 1):
            spawn_cube(world, owned, f'deck-side-{side}-{index}', placement(s, side*11.65, 1.96), 4.21)
    for index in range(-2, 3):
        spawn_cube(world, owned, f'deck-end-{index}', placement(83.6, index*4.22, 1.98), 4.27)

    columns = (56.1, 64.32, 72.54, 80.76)
    bands = []
    for side in (-1, 1):
        y = side*3.48
        for index, s in enumerate(columns):
            for section in range(6):
                spawn_cube(world, owned, f'deck-column-{side}-{index}-{section}',
                           placement(s, y, (section+.5)*.625), .628)
            band = placement(s-.328, y, 2.02)
            band.rotation.pitch = 90
            bands.append((band, .017, False))
    panels('deck-column-ochre', bands, (176, 102, 39))

    lines = []
    line_scale = 4.92/SLAB_LENGTH_M
    ink_level = FLOOR_TOP_M+.005-SLAB_WIDTH_M*line_scale/2
    for index in range(9):
        s = 56.1 + index*2.74
        for side in (-1, 1):
            mark = placement(s, side*5.94, ink_level)
            mark.rotation.yaw += 90
            mark.rotation.roll = 90
            lines.append((mark, line_scale, False))
    panels('deck-stall-line', lines, (174, 188, 170))

    lamps = []
    light_scale = 2.05/SLAB_LENGTH_M
    light_level = CEILING_M-.065+SLAB_WIDTH_M*light_scale/2
    for index in range(7):
        s = 55.5 + 4.0*index
        for y in (-6.4, -1.7, 1.7, 6.4):
            lamp = placement(s, y, light_level)
            lamp.rotation.roll = 90
            lamps.append((lamp, light_scale, False))
    panels('deck-light-strip', lamps, (214, 210, 184))

    cars = (
        ('vehicle.nissan.patrol', '229,231,225', 57.47, -5.96),
        ('vehicle.audi.tt', '56,71,78', 60.21, -5.94),
        ('vehicle.tesla.model3', '152,155,152', 65.69, -5.92),
        ('vehicle.lincoln.mkz_2020', '30,33,37', 68.43, -5.95),
        ('vehicle.tesla.model3', '233,235,226', 57.47, 5.94),
        ('vehicle.lincoln.mkz_2020', '101,114,122', 62.95, 5.95),
        ('vehicle.nissan.patrol', '74,86,97', 68.43, 5.96),
        ('vehicle.audi.tt', '158,155,144', 73.91, 5.94),
        ('vehicle.tesla.model3', '66,71,69', 76.65, -5.96),
    )
    if layout != "original":
        spaces={"early":1,"late":4,"full":-1,"narrow":4,"obstacle":1}
        if layout.startswith("seed-"):
            import random
            vacancy=random.Random(int(layout[5:])).choice([1,4])
        else:
            vacancy=spaces[layout]
        cars=tuple(car for car in cars if car[-1]<0)+tuple(
            ("vehicle.tesla.model3","134,153,162",57.47+2.74*i+({0:.49,2:-.49}.get(i,0) if layout=="narrow" else 0),5.94)
            for i in range(8) if i!=vacancy and not (layout=="narrow" and i==1))
    for index, (model, color, s, y) in enumerate(cars):
        bp = world.get_blueprint_library().find(model)
        bp.set_attribute('role_name', 'yongam_parked_deck')
        bp.set_attribute('color', color)
        transform = placement(s, y + (.17 if y > 0 else -.17), FLOOR_TOP_M+.20)
        transform.rotation.yaw += 90 if y < 0 else -90
        vehicle = world.spawn_actor(bp, transform)
        owned.append((f'deck-parked-car-{index}', vehicle))
        vehicle.apply_control(carla.VehicleControl(brake=1.0, hand_brake=True))
    return len(cars)
