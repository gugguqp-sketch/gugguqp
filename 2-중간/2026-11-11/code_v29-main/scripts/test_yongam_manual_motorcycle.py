"""CARLA·pygame 없이: 키보드 오토바이 운전(yongam_manual_motorcycle) 검사.

실제 창·카메라는 CARLA 에서만 확인할 수 있다. 여기서는 키 입력 -> 조작값 변환과,
가짜 pygame·가짜 CARLA 로 창 그리기 순서(키 읽기, 화면, 글자, 카운트다운, 끝내기)만 확인한다.
"""
import math
import sys
import types

import yongam_manual_motorcycle as mm


def fake_modules():
    pg = types.ModuleType('pygame')
    pg.QUIT, pg.KEYDOWN, pg.SRCALPHA = 1, 2, 4
    for i, k in enumerate(['K_ESCAPE', 'K_q', 'K_w', 'K_UP', 'K_s', 'K_DOWN', 'K_a', 'K_LEFT', 'K_d', 'K_RIGHT', 'K_SPACE']):
        setattr(pg, k, i)
    state = dict(pressed=set(), events=[], frames=0, blits=0, texts=[])

    class Surface:
        def __init__(self, size, *a):
            self.size = size

        def fill(self, *a):
            pass

        def blit(self, *a):
            state['blits'] += 1

        def get_width(self):
            return self.size[0]

    class Font:
        def __init__(self, path, size):
            pass

        def render(self, text, aa, color):
            state['texts'].append(text)
            return Surface((len(text) * 8, 16))

    class Pressed:
        def __getitem__(self, k):
            return k in state['pressed']

    pg.Surface = Surface
    pg.init = lambda: None
    pg.quit = lambda: None
    pg.display = types.SimpleNamespace(set_caption=lambda *a: None, set_mode=lambda size: Surface(size),
                                       flip=lambda: state.__setitem__('frames', state['frames'] + 1))
    pg.font = types.SimpleNamespace(match_font=lambda name: None, Font=Font)
    pg.event = types.SimpleNamespace(get=lambda: [state['events'].pop(0)] if state['events'] else [])
    pg.key = types.SimpleNamespace(get_pressed=lambda: Pressed())
    pg.image = types.SimpleNamespace(frombuffer=lambda data, size, fmt: (len(data) == size[0] * size[1] * 4 and fmt == 'RGBA') and Surface(size))

    carla = types.ModuleType('carla')
    carla.Transform = lambda *a, **k: ('tr', a, k)
    carla.Location = lambda **k: ('loc', k)
    carla.Rotation = lambda **k: ('rot', k)
    carla.AttachmentType = types.SimpleNamespace(Rigid=0)       # SpringArmGhost 가 없는 판도 동작하는지
    spawned = []

    class Cam:
        type_id = 'sensor.camera.rgb'

        def listen(self, cb):
            self.cb = cb

    class BP:
        def __init__(self):
            self.attrs = {}

        def set_attribute(self, k, v):
            self.attrs[k] = v

    class World:
        ticks = 0

        def get_blueprint_library(self):
            return types.SimpleNamespace(find=lambda name: BP())

        def spawn_actor(self, bp, tr, attach_to=None, attachment_type=None):
            c = Cam()
            spawned.append((bp, attach_to, attachment_type))
            return c

        def tick(self, timeout):
            World.ticks += 1
    return pg, carla, state, World, spawned


def main():
    # 1) 속도가 빠를수록 조향이 작게: 횡가속도 5 m/s² 를 넘지 않음
    for v in (3.0, 8.0, 15.0, 20.0):
        lim = mm.steer_limit(v, 5.0)
        delta = lim * math.radians(60.0)
        lat = v * v * math.tan(delta) / 1.3865
        assert lat <= 5.0 * 1.001 or lim == 0.02, (v, lim, lat)
    assert mm.steer_limit(3.0) > mm.steer_limit(10.0) > mm.steer_limit(20.0)
    # 2) 키를 누르는 동안 서서히 커지고, 떼면 돌아옴
    r = mm.KeyboardRider(max_throttle=0.8)
    vals = [r.update(dict(up=True), 5.0, 0.05)['throttle'] for _ in range(20)]
    assert vals[0] < vals[5] < vals[-1] == 0.8, vals
    assert r.update({}, 5.0, 0.05)['throttle'] == 0.0
    st = [r.update(dict(left=True), 10.0, 0.05)['steer'] for _ in range(15)]
    lim = mm.steer_limit(10.0)
    assert st[0] < 0 and abs(st[-1] + lim) < 1e-9 and st[0] > st[-1], st      # 왼쪽 = 음수, 0.33 s 안에 최대
    back = [r.update({}, 10.0, 0.05)['steer'] for _ in range(5)]
    assert back[-1] == 0.0, back
    b = [r.update(dict(down=True), 10.0, 0.05)['brake'] for _ in range(8)]
    assert b[-1] == 1.0 and r.update(dict(down=True, up=True), 10.0, 0.05)['throttle'] == 0.0
    assert r.update(dict(hand=True), 0.0, 0.05)['hand_brake'] is True
    # 3) 가짜 pygame·CARLA 로 창 흐름
    pg, carla, state, World, spawned = fake_modules()
    sys.modules['pygame'], sys.modules['carla'] = pg, carla
    owned = []
    view = mm.ManualView(World(), 'M_vehicle', owned, dict(window=[64, 36]))
    assert owned and owned[0][0] == 'M_manual_camera' and spawned[0][1] == 'M_vehicle' and spawned[0][2] == 0
    assert spawned[0][0].attrs['image_size_x'] == '64'
    assert not view.korean                                         # 한글 글꼴이 없으면 영어 글자
    view.camera.cb(types.SimpleNamespace(width=64, height=36, raw_data=bytes([10, 20, 30, 255]) * (64 * 36)))
    state['pressed'] = {pg.K_w, pg.K_d}
    k = view.keys()
    assert k['up'] and k['right'] and not k['left'] and not view.quit
    lines, banner = view.hud(12.3, 10.0, 2.5, '진행')
    view.draw(lines, banner)
    assert state['frames'] == 1 and any('36 km/h' in t for t in state['texts']), state['texts']
    view.countdown(World(), 0.12)
    assert World.ticks == 1 and state['frames'] >= 2
    state['events'].append(types.SimpleNamespace(type=pg.KEYDOWN, key=pg.K_ESCAPE))
    view.keys()
    assert view.quit
    view.close()
    print('키보드 오토바이 검사 통과: 속도별 조향 한도, 가속·브레이크·조향 서서히 변화, 창 흐름(가짜 pygame·CARLA)')


if __name__ == '__main__':
    main()
