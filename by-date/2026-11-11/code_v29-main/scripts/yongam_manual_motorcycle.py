"""시험 오토바이 M 을 사람이 키보드로 직접 운전한다 (선택 실행, 설정 키 M_manual).

- 오토바이 뒤에서 따라가는 카메라 화면을 작은 창(pygame)으로 보여 준다.
- 조작: W/↑ 가속, S/↓ 브레이크, A/← 왼쪽, D/→ 오른쪽, Space 핸드브레이크, Esc 끝내기.
- 키보드는 눌렀다/뗐다만 알 수 있으므로, 누르는 동안 값이 서서히 커지고 떼면 서서히 돌아오게 했다.
- 조향은 속도가 빠를수록 작게 들어간다(사람이 고속에서 핸들을 조금만 쓰는 것과 같음):
  설정한 최대 횡가속도(기본 5 m/s²)를 넘지 않는 바퀴 각도까지만.
- A 의 판단 코드에는 아무것도 전달하지 않는다. A 는 LiDAR 로 이 오토바이를 다른 오토바이와 똑같이 본다.
- numpy 없이 동작한다(팀 venv 에는 numpy 가 없음). pygame 만 필요.
"""
import math

KEYS_HELP = 'W/↑ 가속 · S/↓ 브레이크 · A/D 조향 · Space 핸드브레이크 · Esc 끝내기'
KEYS_HELP_ASCII = 'W/Up throttle | S/Down brake | A/D steer | Space handbrake | Esc quit'
KOREAN_FONTS = ('notosanscjkkr', 'notosanscjk', 'notosanskr', 'nanumgothic', 'nanumbarungothic', 'unbatang', 'baekmukgulim')


def steer_limit(speed, lat_accel=5.0, wheelbase=1.3865, max_angle_deg=60.0, curve=1.0, cap=0.7):
    """이 속도에서 횡가속도 lat_accel 을 넘지 않는 조향 입력(−1~1) 크기."""
    v = max(speed, 2.5)
    delta = math.atan(lat_accel * wheelbase / (v * v))
    return max(0.02, min(cap, delta / math.radians(max_angle_deg) / max(curve, 0.1)))


class KeyboardRider:
    """키 상태 -> 부드러운 throttle/brake/steer (pygame 없이도 시험 가능하도록 분리)."""

    def __init__(self, max_throttle=0.8, lat_accel=5.0, wheelbase=1.3865, max_angle_deg=60.0):
        self.max_throttle, self.lat_accel = max_throttle, lat_accel
        self.wheelbase, self.max_angle = wheelbase, max_angle_deg
        self.throttle = self.brake = self.steer = 0.0

    def update(self, keys, speed, dt, curve=1.0):
        """keys: dict(up, down, left, right, hand) 불리언. 반환: dict(throttle, brake, steer, hand_brake)"""
        if keys.get('up') and not keys.get('down'):
            self.throttle = min(self.max_throttle, self.throttle + 1.6 * dt)
        else:
            self.throttle = 0.0
        if keys.get('down'):
            self.brake = min(1.0, self.brake + 3.0 * dt)
        else:
            self.brake = 0.0
        lim = steer_limit(speed, self.lat_accel, self.wheelbase, self.max_angle, curve)
        target = (-lim if keys.get('left') else 0.0) + (lim if keys.get('right') else 0.0)
        rate = lim * (3.0 if target != 0.0 else 5.0)          # 0 -> 최대까지 약 0.33 s, 떼면 0.2 s 에 복귀
        if self.steer < target:
            self.steer = min(target, self.steer + rate * dt)
        else:
            self.steer = max(target, self.steer - rate * dt)
        self.steer = max(-lim, min(lim, self.steer))
        return dict(throttle=self.throttle, brake=self.brake, steer=self.steer, hand_brake=bool(keys.get('hand')))


class ManualView:
    """pygame 창 + 오토바이 뒤 카메라. CARLA 와 pygame 은 실행할 때만 불러온다."""

    def __init__(self, world, vehicle, owned, cfg):
        import carla
        import pygame
        self.pygame, self.carla = pygame, carla
        self.w, self.h = cfg.get('window', [640, 360])
        pygame.init()
        pygame.display.set_caption('용암 시나리오 - 오토바이 직접 운전 (Esc 끝내기)')
        self.screen = pygame.display.set_mode((self.w, self.h))
        path = None
        for name in KOREAN_FONTS:
            path = pygame.font.match_font(name)
            if path:
                break
        self.korean = bool(path)
        self.font = pygame.font.Font(path, 16) if path else pygame.font.Font(None, 20)
        self.big = pygame.font.Font(path, 26) if path else pygame.font.Font(None, 32)
        bp = world.get_blueprint_library().find('sensor.camera.rgb')
        bp.set_attribute('image_size_x', str(self.w))
        bp.set_attribute('image_size_y', str(self.h))
        bp.set_attribute('fov', str(cfg.get('fov', 90)))
        cam_tr = carla.Transform(carla.Location(x=cfg.get('camera_back_m', -4.5), z=cfg.get('camera_up_m', 2.0)), carla.Rotation(pitch=cfg.get('camera_pitch_deg', -10.0)))
        attach = getattr(carla.AttachmentType, 'SpringArmGhost', carla.AttachmentType.Rigid)
        self.camera = world.spawn_actor(bp, cam_tr, attach_to=vehicle, attachment_type=attach)
        owned.append(('M_manual_camera', self.camera))
        self.frame = None
        self.camera.listen(self._on_image)
        self.quit = False

    def _on_image(self, image):
        self.frame = (image.width, image.height, bytes(image.raw_data))   # 콜백이 끝나면 원본 버퍼가 사라질 수 있어 복사

    def keys(self):
        pg = self.pygame
        for e in pg.event.get():
            if e.type == pg.QUIT or (e.type == pg.KEYDOWN and e.key in (pg.K_ESCAPE, pg.K_q)):
                self.quit = True
        k = pg.key.get_pressed()
        return dict(up=k[pg.K_w] or k[pg.K_UP], down=k[pg.K_s] or k[pg.K_DOWN], left=k[pg.K_a] or k[pg.K_LEFT],
                    right=k[pg.K_d] or k[pg.K_RIGHT], hand=k[pg.K_SPACE])

    def hud(self, sim_s, speed, gap_am, a_state, done=False):
        """화면 위 글자. 한글 글꼴이 없으면 영어로."""
        gap = '-' if gap_am is None else '%.1f m' % gap_am
        if self.korean:
            lines = ['시간 %.1f s   속도 %.0f km/h   A 와 차체 간격 %s' % (sim_s, speed * 3.6, gap), 'A 상태: %s' % a_state]
            banner = '통과 완료 - 자동 정지 중' if done else None
        else:
            lines = ['t %.1f s   speed %.0f km/h   gap to A %s' % (sim_s, speed * 3.6, gap)]
            banner = 'Passed - auto stop' if done else None
        return lines, banner

    def draw(self, lines, banner=None):
        pg = self.pygame
        if self.frame is not None:
            w, h, raw = self.frame
            b = bytearray(raw)                      # CARLA BGRA -> RGBA (numpy 없이)
            b[0::4], b[2::4] = b[2::4], b[0::4]
            self.screen.blit(pg.image.frombuffer(bytes(b), (w, h), 'RGBA'), (0, 0))
        else:
            self.screen.fill((20, 20, 20))
        shade = pg.Surface((self.w, 22 * (len(lines) + 1)), pg.SRCALPHA)
        shade.fill((0, 0, 0, 140))
        self.screen.blit(shade, (0, 0))
        for i, line in enumerate(lines + [KEYS_HELP if self.korean else KEYS_HELP_ASCII]):
            self.screen.blit(self.font.render(line, True, (255, 255, 255)), (8, 4 + 22 * i))
        if banner:
            surf = self.big.render(banner, True, (255, 210, 60))
            self.screen.blit(surf, ((self.w - surf.get_width()) // 2, self.h - 48))
        pg.display.flip()

    def countdown(self, world, seconds=3.0):
        """동기 모드라 CARLA 는 멈춰 있는 동안 기다림. 카메라 첫 화면을 받으려고 한 번만 진행."""
        import time
        world.tick(10)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.keys()
            if self.quit:
                return
            left = end - time.monotonic()
            msg = ('%d 초 뒤 시작 - 창을 한 번 클릭하세요' % math.ceil(left)) if self.korean else ('Start in %d s - click this window' % math.ceil(left))
            self.draw([], msg)
            time.sleep(0.05)

    def close(self):
        try:
            self.pygame.quit()
        except Exception:
            pass
