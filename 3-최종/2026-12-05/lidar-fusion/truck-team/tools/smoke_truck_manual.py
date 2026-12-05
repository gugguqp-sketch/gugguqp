"""CARLA·키보드 없이 수동 오토바이 흐름 확인(가짜 carla + 자동 '가상 운전자').
가상 운전자는 정답 좌표를 보고 방향키를 누르는 흉내만 낸다(판단 성능 검증 아님).

  python3 tools/smoke_truck_manual.py . /tmp/m-1 3 current 100 cutin fast
  (인자: 프로젝트, 결과 폴더, 시드, 알고리즘, LiDAR 거리, cutin|yield, 운전 방식 fast|slow|right|early|still)
    fast  : 판정 순간 50 km/h 넘게(유효)           slow : 판정 순간 50 km/h 아래(속도 미달)
    right : A 에서 오른쪽으로 지나감(불성립)        early: 우리 차가 정지선 넘기 전에 지나감(불성립)
    still : 계속 서 있음(불성립)
  스페이스 출발 방식: t-go(우리 차 출발 때 누름) t-early(신호 대기 중 미리, 예약) t-late(출발 2 초 뒤) t-never(안 누름)
"""
import math
import sys
from pathlib import Path

ROOT = Path(sys.argv[1]); out = Path(sys.argv[2]); seed = int(sys.argv[3]); algo = sys.argv[4]
rng = float(sys.argv[5]); mtype = sys.argv[6]; style = sys.argv[7] if len(sys.argv) > 7 else 'fast'
sys.argv = sys.argv[:6]                     # smoke_truck_trial 은 앞 6개만 봄
here = Path(__file__).resolve().parent
sys.path[:0] = [str(here)]
import smoke_truck_trial_lib as S           # noqa: E402  (가짜 경로 설정만 가져옴)
import carla                                # noqa: E402
T = S.T
KEYS = ('up', 'down', 'left', 'right', 'space', 'esc')


class Bot:
    """가짜 세계의 정답 좌표로 방향키를 정하는 가상 운전자."""

    def __init__(self, kind, style):
        self.kind, self.style, self.quit = kind, style, False

    def _actors(self):
        w = carla._STATE['world']
        A = next((a for a in w.actors if a.alive and a.type_id == 'vehicle.tesla.model3'), None)
        M = next((a for a in w.actors if a.alive and a.type_id in ('vehicle.kawasaki.ninja', 'vehicle.yamaha.yzf')), None)
        Tr = next((a for a in w.actors if a.alive and 'hgv' in a.type_id), None)
        return A, M, Tr

    def keep_x(self, M, x_target):
        """목표 x 로 조향(북쪽/남쪽 진행 모두): 오른쪽 키 = 진행 방향 오른쪽."""
        yaw = math.radians(M.tr.rotation.yaw)
        # 진행 방향 기준 왼쪽 + 로 목표까지 옆 거리
        left = (x_target - M.tr.location.x) * math.sin(yaw)
        head_err = (M.tr.rotation.yaw - (-90. if self.kind == 'cutin' else 90.) + 180) % 360 - 180
        want = .5 * left + head_err / 12.
        return dict(left=want > .15, right=want < -.15)

    def read(self, now):
        A, M, Tr = self._actors()
        k = {x: False for x in KEYS}
        if A is None or M is None or self.style == 'still':
            return k
        v = M.v
        if self.kind == 'cutin':
            d = M.tr.location.y - A.tr.location.y                # 오토바이가 우리 차보다 몇 m 뒤(남쪽)
            if self.style == 'early':
                go = now > 1.                                     # 우리 차가 정지선에서 기다릴 때 지나감
            else:
                self.started = getattr(self, 'started', False) or (A.v > .3 and now > 5.)   # 우리 차가 신호 받고 출발하면 같이
                go = self.started
            x_t = 1.65 if not go else (3.6 if self.style == 'right' else -0.6)
            k.update(self.keep_x(M, x_t))
            if not go:
                k['down'] = d < 25. and v > A.v - .5                 # 우리 차 뒤 25 m 이상 떨어져 따라감
                k['up'] = not k['down'] and d > 30.
            else:
                vt = 20. if self.style != 'slow' else 11.
                k['up'] = v < vt; k['down'] = v > vt + 1.
        else:
            # C: 트럭 뒤 20 m 쯤 떨어져 따라가다가, 우리 차가 출발해 교차로 중앙에 오면 트럭 옆(중앙선 쪽)으로 나감
            ty = Tr.tr.location.y if Tr is not None else -60.
            gap = ty - M.tr.location.y                            # 트럭이 남쪽(앞)
            if self.style == 'early':
                go = True                                          # 우리 차가 정지선에서 기다릴 때 튀어나감
            else:
                self.started = getattr(self, 'started', False) or (A.v > .3 and now > 5.)   # 우리 차가 출발하면 튀어나감
                go = self.started
            x_t = -1.65 if not go else 0.2
            k.update(self.keep_x(M, x_t))
            if not go:
                k['down'] = gap < 28. and v > .2                   # 트럭 중심에서 28 m 뒤(트럭 뒤끝에서 약 23 m)
                k['up'] = gap > 32.
            else:
                vt = 18. if self.style != 'slow' else 10.
                k['up'] = v < vt; k['down'] = v > vt + 1.
        return k

    def show(self, frame=None):
        pass

    def close(self):
        pass


class TriggerBot:
    """스페이스 출발 방식 검사: 정해진 때에 스페이스만 한 번 누름.
    go: 우리 차가 움직이기 시작하면 / early: 1 초에(우리 차 신호 대기 중, 예약) / late: 우리 차 출발 2 초 뒤 / never: 안 누름"""

    def __init__(self, when):
        self.when, self.quit, self.go_s = when, False, None

    def read(self, now):
        w = carla._STATE['world']
        A = next((a for a in w.actors if a.alive and a.type_id == 'vehicle.tesla.model3'), None)
        if self.go_s is None and A is not None and A.v > .3 and now > 5.:
            self.go_s = now
        press = False
        if self.when == 'early':
            press = 1. <= now < 1.2
        elif self.when == 'go':
            press = self.go_s is not None and now < self.go_s + .2
        elif self.when == 'late':
            press = self.go_s is not None and self.go_s + 2. <= now < self.go_s + 2.2
        k = {x: False for x in KEYS}; k['space'] = press
        return k

    def show(self, frame=None):
        pass

    def close(self):
        pass


if style.startswith('t-'):                  # 스페이스 출발 방식: t-go, t-early, t-late, t-never
    raise SystemExit(T.run(out, ROOT / 'configs/yongam/truck-occlusion-v1.json', seed=seed, algorithm=algo, lidar_range=rng,
                           moto_type=mtype, control='trigger', manual_script=TriggerBot(style[2:])))
raise SystemExit(T.run(out, ROOT / 'configs/yongam/truck-occlusion-v1.json', seed=seed, algorithm=algo, lidar_range=rng,
                       moto_type=mtype, control='manual', manual_script=Bot('cutin' if mtype == 'cutin' else 'yield', style)))
