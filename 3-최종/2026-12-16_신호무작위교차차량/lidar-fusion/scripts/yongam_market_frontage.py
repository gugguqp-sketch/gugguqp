"""용암 서쪽 마트의 매장 외벽과 주차장 입구 주변 소품."""

import json
from pathlib import Path

import carla

from yongam_parking_gate_scene import mesh_blueprint, spawn_cube

ROOT = Path(__file__).resolve().parents[1]
SIGN = json.loads((ROOT / 'maps/parking-market-signs.json').read_text(encoding='utf-8'))
PANEL_MESH = '/Game/Carla/Static/Building/00_Opt/SM_concreteFloor_01_Opt.SM_concreteFloor_01_Opt'
DARK_INK = carla.Color(0, 0, 0)
ROAD_WHITE = carla.Color(1, 1, 1)
MARK_SECONDS = 1.57


def matte_texture(red, green, blue):
    texture = carla.TextureColor(2, 2)
    for x in range(2):
        for y in range(2):
            texture.set(x, y, carla.Color(red, green, blue, 255))
    return texture


def frontage_panels(world, owned, placement):
    """실제 외벽 패널에 무광 창과 간판 바탕을 부착한다."""
    names = set(world.get_names_of_all_objects())

    def mount(prefix, ahead, height, positions, scale, color):
        nonlocal names
        blueprint = mesh_blueprint(world, PANEL_MESH, scale)
        for index, lateral in enumerate(positions):
            tr = placement(ahead, lateral, height)
            tr.rotation.pitch = 90
            actor = world.spawn_actor(blueprint, tr)
            owned.append((f'{prefix}-{index}', actor))
        present = set(world.get_names_of_all_objects())
        if len(present-names) != len(positions):
            raise RuntimeError(f'{prefix} 외벽 패널 재질을 지정할 수 없음')
        texture = matte_texture(*color)
        for name in sorted(present-names):
            world.apply_color_texture_to_object(name, carla.MaterialParameter.Diffuse, texture)
        names = present

    panes = [side*(4.41+index*1.64) for side in (-1, 1) for index in range(5)]
    mount('ground-glass', -3.065, 1.77, panes, .041, (27, 51, 60))
    mount('upper-glass', -3.065, 6.05, panes, .041, (33, 58, 66))

    mount('market-sign', -2.75, 6.32, [n*.714 for n in range(-3, 4)], .020, (132, 164, 132))
    mount('garage-sign', -2.72, 4.72, [n*.49 for n in (-2.5,-1.5,-.5,.5,1.5,2.5)], .014, (145, 160, 166))
    mount('store-sign', -3.07, 3.49, [-7.92+n*.47 for n in (-1.5,-.5,.5,1.5)], .0135, (161, 151, 123))


def build(world, owned, placement):
    """매장과 보도는 진입 차로 바깥에서 기존 주차장 입구에 연결한다."""
    for side in (-1, 1):
        for bay, lateral in enumerate((5.75, 10.22)):
            x, y = -.76, side*lateral
            for level, z in enumerate((2.28, 6.58)):
                spawn_cube(world, owned, f'market-{side}-{bay}-{level}', placement(x, y, z), 4.56)
            spawn_cube(world, owned, f'market-walk-{side}-{bay}', placement(-5.28, y, -2.20), 4.56)
    for col in range(-2, 3):
        spawn_cube(world, owned, f'market-sign-wall-{col}', placement(-2.08, col*1.23, 6.32), 1.26)

    hedge_path = '/Game/Carla/Static/Vegetation/Bushes/SM_Hedge_01.SM_Hedge_01'
    cart_path = '/Game/Carla/Static/Dynamic/PedestrianProps/SM_ShoppinCart.SM_ShoppinCart'
    hedge = mesh_blueprint(world, hedge_path, .53)
    for index, y in enumerate((-10.70, -4.0, 4.0, 11.0)):
        spawn_cube(world, owned, f'market-planter-{index}', placement(-6.6, y, .38), .55)
        actor = world.spawn_actor(hedge, placement(-6.60, y, .62))
        owned.append((f'market-hedge-{index}', actor))

    cart = mesh_blueprint(world, cart_path, .95)
    for index in range(3):
        tr = placement(-5.0+index*.39, -4.81, .08)
        actor = world.spawn_actor(cart, tr)
        owned.append((f'market-cart-{index}', actor))


    frontage_panels(world, owned, placement)


def sign_lines(placement):
    lines = []
    def line(a, b, color, width):
        lines.append((placement(*a).location, placement(*b).location, width, color))

    def lettering(name, x, center, middle, pixel):
        glyph = SIGN[name]
        w, h = glyph['width'], glyph['height']
        for row, start, end in glyph['spans']:
            z = middle+(h/2-row-.5)*pixel
            line((x, center+(start-w/2)*pixel, z),
                 (x, center+(end-w/2)*pixel, z), DARK_INK, pixel*1.02)

    # 작은 검은 글자를 실제 간판 판의 앞면에 밀착해 표시한다.
    lettering('market', -2.773, 0, 6.32, .071)
    lettering('parking', -2.738, 0, 4.72, .035)
    lettering('store', -3.088, -7.92, 3.49, .035)
    for x in (-14.0, -11.6, -9.2, -6.8):
        for side in (-1, 1):
            y = side*1.76
            line((x, y, .027), (x+1.32, y, .027), ROAD_WHITE, .095)
    for a, b in (((-11.1, 0, .027), (-8.6, 0, .027)),
                 ((-9.46, -.49, .027), (-8.6, 0, .027)),
                 ((-9.46, .49, .027), (-8.6, 0, .027))):
        line(a, b, ROAD_WHITE, .105)

    return lines


def repaint(world, lines):
    for a,b,width,color in lines:
        world.debug.draw_line(a,b,thickness=width,color=color,life_time=MARK_SECONDS)


def mark(world, placement):
    repaint(world, sign_lines(placement))
