"""마트 앞 T자 교차로(J910) 교차 도로의 무작위 차량. 시험 환경 전용이며 기본은 꺼져 있다.

켜기: MARKET_TRAFFIC_SEED=정수 (같은 시드와 MARKET_TRAFFIC_RUNNER 값이면 같은 계획)
      MARKET_TRAFFIC_RUNNER=1/0 이면 신호 위반 차량 포함 여부를 정한다(없으면 시드로 40% 확률).

- 우리 차 판단 코드(SignalReader·MarketApproach·CrossCheck)에는 계획·차량 위치·신호 상태를 넘기지 않는다.
  바꾸는 것은 시험 환경의 배경 차량과 신호 운영(교차 도로 녹색 잔여 시간)뿐이다.
- 교차 도로(남북 방향)는 우리 차 앞을 가로지른다. 오른쪽(북쪽)에서 오는 차는 먼 차로, 왼쪽(남쪽)에서 오는 차는 가까운 차로.
- 정답(차량 위치·속도·신호 단계)은 CSV로 남겨 주행이 끝난 뒤 평가에만 쓴다.
"""
import bisect
import csv
import json
import math
import random

# 이동 경로: 진입 도로(도로, 차로, 시작 s), 교차로 안 연결로, 정지선(도로, 차로, s)
MOVES = {
    'SB':   dict(side='right', turn='straight', start=(8, -1, 89.4), connector=203, stop=(8, -1, 158.4),
                 label='오른쪽(북쪽)에서 직진'),
    'SB_L': dict(side='right', turn='left', start=(8, -1, 89.4), connector=204, stop=(8, -1, 158.4),
                 label='오른쪽에서 와서 우리 도로로 좌회전'),
    'NB':   dict(side='left', turn='straight', start=(5, 1, 75.0), connector=205, stop=(5, 1, 6.0),
                 label='왼쪽(남쪽)에서 직진'),
    'NB_R': dict(side='left', turn='right', start=(5, 1, 75.0), connector=206, stop=(5, 1, 6.0),
                 label='왼쪽에서 와서 우리 도로로 우회전'),
}
# 승용차 위주, 일부 SUV·승합차, 드물게 트럭·버스(무게는 대략적인 도심 구성)
MODEL_GROUPS = (
    ('승용', .68, ('vehicle.audi.a2', 'vehicle.audi.tt', 'vehicle.citroen.c3', 'vehicle.dodge.charger_2020',
                  'vehicle.ford.mustang', 'vehicle.lincoln.mkz_2020', 'vehicle.mercedes.coupe_2020',
                  'vehicle.mini.cooper_s_2021', 'vehicle.nissan.micra', 'vehicle.seat.leon', 'vehicle.toyota.prius',
                  'vehicle.chevrolet.impala', 'vehicle.audi.etron')),
    ('SUV·승합', .22, ('vehicle.jeep.wrangler_rubicon', 'vehicle.nissan.patrol_2021', 'vehicle.mercedes.sprinter',
                     'vehicle.volkswagen.t2_2021', 'vehicle.tesla.cybertruck', 'vehicle.ford.ambulance')),
    ('트럭·버스', .10, ('vehicle.carlamotors.carlacola', 'vehicle.mitsubishi.fusorosa',
                     'vehicle.carlamotors.european_hgv')),
)
EGO_LANE_Y = -1.65            # 우리 차 직진 경로(서쪽 도로 1차로 → 마트 연결로)의 y
JUNCTION_BOX = (-131.0, -116.3, -14.0, 14.0)   # 교차로 영역 x0, x1, y0, y1 (평가용)
ARRIVAL_WINDOW_S = (-5.0, 40.0)
MAX_PER_SIDE = 8
IDM = dict(a=1.8, b=2.5, s0=2.5, T=1.3, stop_s0=.6)
YELLOW_DECEL = 3.0            # 황색 시작 때 이 감속도로 정지선 앞에 설 수 있으면 선다
LAT_ACCEL = 2.4               # 회전 구간 속도 상한 √(a·R)
LEAD_WAIT_MAX_S = 1.0         # 앞차(배경)가 녹색에 교차 차량을 기다리는 최대 시간


def make_plan(seed, runner=None, crossing=False):
    """CARLA 없이 계획만 만든다. 같은 입력이면 같은 계획.
    crossing=True(엇갈림 시연): 오른쪽 직진 1대와 왼쪽 직진 1대가 우리 녹색 직후 우리 앞에서 엇갈리도록 넣는다
    (황색에 늦게 들어온 차 설정). 속도·차종·엇갈리는 시각·먼저 오는 쪽은 시드로 무작위, 배경 교통은 적게."""
    rng = random.Random(f'market-traffic-{seed}' + ('-crossing' if crossing else ''))
    if crossing:
        runner = False
    elif runner is None:
        runner = rng.random() < .4
    plan = dict(seed=seed, runner=bool(runner), crossing=bool(crossing),
                cross_green_s=round(rng.uniform(3.0, 10.0), 2), cars=[])
    low, high = (.04, .12) if crossing else (.05, .25)
    rates = dict(right=round(rng.uniform(low, high), 3), left=round(rng.uniform(low, high), 3))
    plan['arrival_rate_per_s'] = rates
    for side, through, turn in (('right', 'SB', 'SB_L'), ('left', 'NB', 'NB_R')):
        t = ARRIVAL_WINDOW_S[0] + rng.expovariate(rates[side])
        count = 0
        while t < ARRIVAL_WINDOW_S[1] and count < MAX_PER_SIDE:
            plan['cars'].append(_car(rng, len(plan['cars']), turn if rng.random() < .25 else through, round(t, 2)))
            t += max(1.6, rng.expovariate(rates[side]))
            count += 1
    plan['runner_car'] = None
    if plan['runner']:
        car = _car(rng, len(plan['cars']), rng.choice(('SB', 'NB')), None)
        car.update(runner=True, v_des=round(rng.uniform(8.0, 12.0), 2),
                   runner_offset_s=round(rng.uniform(-.4, 1.0), 2))
        plan['runner_car'] = car['id']
        plan['cars'].append(car)
    if crossing:
        base = rng.uniform(-.2, .8)                 # 우리 녹색 뒤 엇갈리는 시각(초)
        gap = rng.uniform(0., .4)                   # 두 차가 우리 직진선을 지나는 시각 차이
        first = rng.choice(('SB', 'NB'))            # 먼저 지나는 쪽
        cars_models = MODEL_GROUPS[0][2]            # 승용차만(6.2 m 넘는 차는 길이 때문에 따로 놓치므로 뺌)
        pair = []
        for move in ('SB', 'NB'):
            offset = base if move == first else base + gap
            car = _car(rng, len(plan['cars']), move, None)
            car.update(runner=True, pair=True, group='승용', model=rng.choice(cars_models),
                       v_des=round(rng.uniform(8.0, 12.0), 2), runner_offset_s=round(offset, 2))
            plan['cars'].append(car)
            pair.append(car['id'])
        plan['crossing_pair'] = dict(ids=pair, first=first, base_offset_s=round(base, 2), gap_s=round(gap, 2))
    return plan


def _car(rng, index, move, t_arrive):
    r = rng.random()
    acc = 0.
    for group, weight, models in MODEL_GROUPS:
        acc += weight
        if r <= acc:
            break
    return dict(id=f'C{index+1:02d}', move=move, group=group, model=rng.choice(models),
                v_des=round(rng.uniform(7.0, 12.5), 2), t_arrive=t_arrive, runner=False)


class Path:
    """0.5 m 간격 경로. s(호 길이)로 위치·방향을 보간한다."""

    def __init__(self, points):
        self.pts = points                       # (x, y, z, yaw_deg, road_id, lane_id, road_s)
        self.s = [0.]
        for a, b in zip(points, points[1:]):
            self.s.append(self.s[-1] + math.hypot(b[0]-a[0], b[1]-a[1]))
        self.length = self.s[-1]
        # 곡률 → 속도 상한, 뒤에서부터 감속 가능 속도로 연결
        n = len(points)
        curve = [15.]*n
        for i in range(1, n-1):
            d = (points[i+1][3]-points[i-1][3]+180) % 360-180
            ds = max(1e-3, self.s[i+1]-self.s[i-1])
            kappa = abs(math.radians(d))/ds
            if kappa > 1e-4:
                curve[i] = min(15., math.sqrt(LAT_ACCEL/kappa))
        limit = curve[:]
        for i in range(n-2, -1, -1):
            ds = self.s[i+1]-self.s[i]
            limit[i] = min(limit[i], math.sqrt(limit[i+1]**2 + 2*2.0*ds))
        self.limit = limit

    def index(self, s):
        return max(0, min(len(self.s)-2, bisect.bisect_right(self.s, s)-1))

    def at(self, s):
        i = self.index(s)
        a, b = self.pts[i], self.pts[i+1]
        span = self.s[i+1]-self.s[i]
        f = 0. if span <= 0 else max(0., min(1., (s-self.s[i])/span))
        dyaw = (b[3]-a[3]+180) % 360-180
        return (a[0]+(b[0]-a[0])*f, a[1]+(b[1]-a[1])*f, a[2]+(b[2]-a[2])*f, a[3]+dyaw*f)

    def speed_limit(self, s):
        return self.limit[self.index(s)]

    def find(self, road_id, lane_id, road_s):
        best = min(range(len(self.pts)), key=lambda i: (self.pts[i][4] != road_id or self.pts[i][5] != lane_id,
                                                         abs(self.pts[i][6]-road_s)))
        return self.s[best]

    def first_on(self, road_id):
        for i, p in enumerate(self.pts):
            if p[4] == road_id:
                return self.s[i]
        return None

    def crossing(self, y_line, x_range):
        """경로가 우리 차 직진선(y)을 지나는 s. 지나지 않으면 None."""
        for i in range(len(self.pts)-1):
            a, b = self.pts[i], self.pts[i+1]
            if (a[1]-y_line)*(b[1]-y_line) <= 0 and x_range[0] <= a[0] <= x_range[1] and a[1] != b[1]:
                f = (y_line-a[1])/(b[1]-a[1])
                return self.s[i]+(self.s[i+1]-self.s[i])*f
        return None


def build_path(road_map, move, after_m=50.0, step=.5):
    cfg = MOVES[move]
    road_id, lane_id, s0 = cfg['start']
    wp = road_map.get_waypoint_xodr(road_id, lane_id, s0)
    if wp is None:
        raise RuntimeError(f'{move} 시작 차로를 찾지 못했습니다: {cfg["start"]}')
    points, state, after = [], 'approach', 0.
    for _ in range(2000):
        t = wp.transform
        points.append((t.location.x, t.location.y, t.location.z, t.rotation.yaw, wp.road_id, wp.lane_id, wp.s))
        nxt = wp.next(step)
        if not nxt:
            break
        if state == 'approach':
            pick = [w for w in nxt if w.road_id == cfg['connector']]
            if pick:
                state, wp = 'junction', pick[0]
                continue
            same = [w for w in nxt if w.road_id == wp.road_id]
            wp = same[0] if same else nxt[0]
        elif state == 'junction':
            same = [w for w in nxt if w.road_id == cfg['connector']]
            if same:
                wp = same[0]
            else:
                state, wp = 'exit', nxt[0]
        else:
            wp = nxt[0]
            after += step
            if after >= after_m:
                break
    if state != 'exit':
        raise RuntimeError(f'{move} 경로가 연결로 {cfg["connector"]}를 지나지 못했습니다.')
    return Path(points)


class Car:
    def __init__(self, spec, path, stop_s, entry_s, conflict_s):
        self.spec = spec
        self.id = spec['id']
        self.move = spec['move']
        self.path = path
        self.stop_s = stop_s          # 앞 범퍼가 설 정지선 s
        self.entry_s = entry_s
        self.conflict_s = conflict_s  # 차 중심이 우리 차 직진선을 지나는 s(없으면 None)
        self.actor = None
        self.half_len = 2.3
        self.half_wid = 1.0
        self.s = 0.
        self.v = 0.
        self.state = 'waiting'        # waiting → active → done
        self.decision = None          # 황색 시작 때 'stop'/'go'
        self.runner = spec.get('runner', False)
        self.spawned_s = None
        self.events = {}

    @property
    def front(self):
        return self.s + self.half_len

    @property
    def rear(self):
        return self.s - self.half_len


class MarketTraffic:
    def __init__(self, client, world, road_map, owned, output, seed, runner=None, *, signal_cfg, dt, crossing=False):
        import carla
        self.carla = carla
        self.client, self.world, self.output, self.dt = client, world, output, dt
        if runner in ('1', 1, True):
            runner = True
        elif runner in ('0', 0, False):
            runner = False
        else:
            runner = None
        self.plan = make_plan(seed, runner, crossing)
        self.cross_green_s = self.plan['cross_green_s']
        self.yellow_s = signal_cfg['cross_yellow_s']
        self.all_red_s = signal_cfg['all_red_s']
        self.paths = {m: build_path(road_map, m) for m in MOVES}
        self.meta = {}
        for move, path in self.paths.items():
            cfg = MOVES[move]
            stop_s = path.find(*cfg['stop'])
            entry_s = path.first_on(cfg['connector'])
            exit_s = max(s for s, point in zip(path.s, path.pts) if point[4] == cfg['connector'])
            conflict_s = path.crossing(EGO_LANE_Y, (-131.5, -121.5))
            self.meta[move] = dict(stop_s=round(stop_s, 2), junction_entry_s=round(entry_s, 2),
                                   junction_exit_s=round(exit_s, 2),
                                   ego_line_s=None if conflict_s is None else round(conflict_s, 2),
                                   length_m=round(path.length, 1))
        library = world.get_blueprint_library()
        available = {bp.id for bp in library.filter('vehicle.*')}
        self.cars = []
        for k, spec in enumerate(self.plan['cars']):
            model = spec['model'] if spec['model'] in available else 'vehicle.audi.tt'
            spec['model_used'] = model
            bp = library.find(model)
            if bp.has_attribute('role_name'):
                bp.set_attribute('role_name', 'market_traffic')
            if bp.has_attribute('color'):
                colors = bp.get_attribute('color').recommended_values
                if colors:
                    bp.set_attribute('color', colors[k % len(colors)])
            hidden = carla.Transform(carla.Location(x=-520.-14.*k, y=-520., z=220.))
            actor = world.try_spawn_actor(bp, hidden)
            if actor is None:
                raise RuntimeError(f'배경 차량 생성 실패: {spec["id"]} {model}')
            actor.set_simulate_physics(False)
            owned.append((f'market-traffic-{spec["id"]}', actor))
            path = self.paths[spec['move']]
            meta = self.meta[spec['move']]
            car = Car(spec, path, meta['stop_s'], meta['junction_entry_s'], meta['ego_line_s'])
            car.actor = actor
            car.hidden = hidden
            box = actor.bounding_box
            car.half_len, car.half_wid = box.extent.x, box.extent.y
            car.box_offset = (box.location.x, box.location.y)
            self.cars.append(car)
        self.runner = next((c for c in self.cars if c.runner), None)
        self.runners = [c for c in self.cars if c.runner]
        self.runners_info = []
        self.stage = None
        self.events = dict(cross_green_s=self.cross_green_s)
        self.runner_info = None
        self.finished = False
        self.vehicle_rows = (output / 'market_vehicles.csv').open('w', encoding='utf-8', newline='')
        self.vehicle_writer = csv.writer(self.vehicle_rows)
        self.vehicle_writer.writerow(['time_s', 'frame', 'id', 'move', 'x', 'y', 'z', 'yaw_deg', 'speed_m_s', 's',
                                      'half_len', 'half_wid', 'state', 'decision', 'runner'])
        self.tick_rows = (output / 'market_ticks.csv').open('w', encoding='utf-8', newline='')
        self.tick_writer = None
        self.lead_box = None

    # ── 배경 차량 움직임 ──────────────────────────────────────────────
    def _leader_gap(self, car):
        """같은 진입 차로(교차로 전) 또는 같은 경로에서 바로 앞 차와의 간격·속도."""
        best = None
        side = MOVES[car.move]['side']
        for other in self.cars:
            if other is car or other.state != 'active' or MOVES[other.move]['side'] != side:
                continue
            shared = other.move == car.move or (car.front < car.entry_s and other.rear < other.entry_s + 6.)
            if not shared or other.s <= car.s:
                continue
            gap = other.rear - car.front
            if best is None or gap < best[0]:
                best = (gap, other.v)
        return best

    def _accel(self, car, v_des):
        a, b, s0, T = IDM['a'], IDM['b'], IDM['s0'], IDM['T']
        free = a*(1-(car.v/max(.1, v_des))**4)
        brake = 0.
        lead = self._leader_gap(car)
        if lead is not None:
            gap, v_lead = max(.1, lead[0]), lead[1]
            star = s0 + car.v*T + car.v*(car.v-v_lead)/(2*math.sqrt(a*b))
            brake = max(brake, a*(max(0., star)/gap)**2)
        must_stop = (not car.runner and self.stage != 'CROSS_GREEN' and car.decision != 'go'
                     and car.front < car.stop_s + .3)
        if must_stop:
            gap = max(.05, car.stop_s - car.front)
            star = IDM['stop_s0'] + car.v*T*.5 + car.v*car.v/(2*math.sqrt(a*b))
            brake = max(brake, a*(star/gap)**2)
        if car.move == 'SB_L' and not getattr(car, 'committed', False) and car.front < car.entry_s + .3:
            # 오른쪽에서 와서 좌회전하는 차는 왼쪽에서 오는 직진·우회전 차에 양보한다(교차로 입구에서 대기).
            if self._opposing_soon():
                gap = max(.05, car.entry_s - car.front)
                star = IDM['stop_s0'] + car.v*T*.5 + car.v*car.v/(2*math.sqrt(a*b))
                brake = max(brake, a*(star/gap)**2)
                car.events.setdefault('yielded_s', None)
            elif car.front >= car.entry_s - .6:
                car.committed = True
        return max(-6.5, min(a, free-brake))

    def clear_for_ego_green(self):
        """신호 제어 전용. 황색에 통과하기로 한 차는 뒤끝까지 연결로를 벗어나야 한다."""
        for car in self.cars:
            if car.state != 'active' or car.runner:
                continue
            if (car.decision == 'go' or car.front >= car.entry_s) and (
                    car.rear <= self.meta[car.move]['junction_exit_s'] + 2.):
                return False
        return True

    def _opposing_soon(self):
        for o in self.cars:
            if o.state != 'active' or MOVES[o.move]['side'] != 'left':
                continue
            # 12/16 수정: 신호가 바뀌어 정지선에 서려는 차(황색·적색에서 'stop')는 양보 대상이 아니다.
            # 이 조건이 없어 14회차에 좌회전 버스가 서는 차들에 계속 양보하며 교차로에 남았고, 녹색에 출발한 앞차와 겹쳤다.
            if self.stage != 'CROSS_GREEN' and not o.runner and o.decision != 'go' and o.front < o.stop_s + .3:
                continue
            if o.front >= o.entry_s and o.rear < o.entry_s + 22.:
                return True
            if o.front < o.entry_s and o.v > 1.0 and (o.entry_s - o.front)/o.v < 3.5:
                return True
        return False

    def _hide(self, car):
        car.state = 'done'
        car.actor.set_transform(car.hidden)

    def _spawn(self, car, now, s=0.):
        side = MOVES[car.move]['side']
        for other in self.cars:
            if other.state == 'active' and MOVES[other.move]['side'] == side and other.rear < s + car.half_len + 7.:
                if other.s >= s - 1.:
                    return False
        car.s, car.v = s, min(car.spec['v_des'], car.path.speed_limit(s))
        car.state, car.spawned_s = 'active', round(now, 3)
        if self.stage is not None and self.stage != 'CROSS_GREEN' and not car.runner:
            car.decision = 'stop'
        return True

    def _yellow_onset(self, now):
        self.events['cross_yellow_s'] = round(now, 3)
        for car in self.cars:
            if car.state != 'active' or car.runner:
                continue
            distance = car.stop_s - car.front
            if distance <= 0:
                car.decision = 'go'
            else:
                car.decision = 'stop' if distance >= car.v*car.v/(2*YELLOW_DECEL) + 1.0 else 'go'
            car.events['yellow_decision'] = dict(decision=car.decision, distance_m=round(distance, 2),
                                                 speed_m_s=round(car.v, 2))
        for runner in self.runners:
            if runner.state == 'waiting':
                self._place_runner(now, runner)

    def _place_runner(self, now, car=None):
        car = car or self.runner
        pair = car.spec.get('pair', False)
        target = now + self.yellow_s + self.all_red_s + car.spec['runner_offset_s']
        tried = []
        for move in ((car.move,) if pair else (car.move, 'NB' if car.move == 'SB' else 'SB')):
            meta = self.meta[move]
            path = self.paths[move]
            conflict = meta['ego_line_s']
            v = car.spec['v_des']
            start = conflict - v*(target-now)
            side = MOVES[move]['side']
            busy = [o for o in self.cars if o is not car and o.state == 'active' and MOVES[o.move]['side'] == side
                    and start - 12. <= o.s <= conflict + 8.]
            if pair and busy:
                # 엇갈림 시연: 그 차로를 막는 배경 차는 치운다(기록에 남김)
                for o in busy:
                    self._hide(o)
                    o.events['cleared_for_pair'] = round(now, 3)
                tried.append(dict(move=move, start_s=round(start, 2), cleared=[o.id for o in busy]))
                busy = []
            else:
                tried.append(dict(move=move, start_s=round(start, 2), blocked_by=[o.id for o in busy]))
            if start < 1. or busy:
                continue
            car.move, car.path = move, path
            car.stop_s, car.entry_s, car.conflict_s = meta['stop_s'], meta['junction_entry_s'], conflict
            car.s, car.v, car.state, car.spawned_s = start, v, 'active', round(now, 3)
            info = dict(id=car.id, placed=True, move=move, side=side, spawn_s=round(now, 3), start_s=round(start, 2),
                        distance_to_stop_line_m=round(meta['stop_s']-start-car.half_len, 2),
                        speed_m_s=v, planned_ego_line_s=round(target, 3),
                        planned_offset_from_ego_green_s=car.spec['runner_offset_s'], tried=tried)
            self.runners_info.append(info)
            if self.runner_info is None:
                self.runner_info = info
            return
        info = dict(id=car.id, placed=False, tried=tried)
        self.runners_info.append(info)
        if self.runner_info is None:
            self.runner_info = info

    def step(self, now, stage):
        """시험 환경이 매 틱 배경 차량을 움직인다(우리 차 판단 코드와 무관)."""
        if self.finished:
            return
        if stage != self.stage:
            previous, self.stage = self.stage, stage
            if previous == 'CROSS_GREEN' and stage == 'CROSS_YELLOW':
                self._yellow_onset(now)
            elif stage == 'ALL_RED':
                self.events['all_red_s'] = round(now, 3)
            elif stage == 'EGO_GREEN':
                self.events['ego_green_s'] = round(now, 3)
        commands = []
        transform_cls, location_cls, rotation_cls = (self.carla.Transform, self.carla.Location, self.carla.Rotation)
        for car in self.cars:
            if car.state == 'waiting' and not car.runner and car.spec['t_arrive'] is not None:
                if car.spec['t_arrive'] <= now:
                    start = 0.
                    if now <= self.dt*1.5 and car.spec['t_arrive'] < 0:
                        start = min(car.stop_s-car.half_len-8., car.spec['v_des']*(-car.spec['t_arrive']))
                    self._spawn(car, now, max(0., start))
            if car.state != 'active':
                continue
            v_des = min(car.spec['v_des'], car.path.speed_limit(car.s))
            if car.runner:
                accel = 0. if car.v >= v_des - .05 else 1.5
                lead = self._leader_gap(car)
                if lead is not None and lead[0] < 6.:
                    accel = -6.
            else:
                accel = self._accel(car, v_des)
            car.v = max(0., car.v + accel*self.dt)
            next_s = car.s + car.v*self.dt
            # 적색을 지키는 차는 제동 시뮬레이션의 수치 오차로 정지선을 넘지 않는다.
            if not car.runner and stage != 'CROSS_GREEN' and car.decision != 'go':
                stop_center = car.stop_s - car.half_len - .05
                if car.s <= stop_center < next_s:
                    next_s = stop_center
                    car.v = 0.
            car.s = next_s
            if car.conflict_s is not None and 'ego_line_s' not in car.events and car.s >= car.conflict_s:
                car.events['ego_line_s'] = round(now, 3)
            if 'junction_entry_s' not in car.events and car.front >= car.entry_s:
                car.events['junction_entry_s'] = round(now, 3)
            if car.s >= car.path.length - car.half_len - .5:
                self._hide(car)
                car.events['done_s'] = round(now, 3)
                continue
            x, y, z, yaw = car.path.at(car.s)
            commands.append(self.carla.command.ApplyTransform(
                car.actor.id, transform_cls(location_cls(x=x, y=y, z=z+.05), rotation_cls(yaw=yaw))))
            car.pose = (x, y, yaw)
        if commands:
            self.client.apply_batch(commands)

    def lead_clear(self, now):
        """시험 장면의 앞차(우리 앞 좌회전 차)가 녹색에 출발해도 되는지(배경 차량 동작, 우리 차 판단과 무관).
        앞차의 좌회전 경로(교차로 안 y < +6 m)에 아직 움직이는 교차 차량이 있으면 최대 1.0초만 기다린다.
        12/16 첫 시도에서 1.5초까지 기다리게 했더니 우리 차가 녹색 확인 뒤 출발해 서 있는 앞차를 추돌했다
        (신호 구간에는 앞차 감시가 없음). 1.0초 안에서는 우리 차가 앞차와의 2.3 m 간격을 다 좁히지 못한다."""
        x0, x1, y0, _ = JUNCTION_BOX
        green_at = self.events.get('ego_green_s', now)
        if now - green_at >= LEAD_WAIT_MAX_S:
            self.events.setdefault('lead_wait_s', round(now - green_at, 3))
            return True
        for car in self.cars:
            if car.state != 'active' or not hasattr(car, 'pose') or car.v < .5:
                continue
            x, y, _ = car.pose
            if x0 - car.half_len <= x <= x1 + 2. + car.half_len and y0 - car.half_len <= y <= 6. + car.half_len:
                return False
        self.events.setdefault('lead_wait_s', round(now - green_at, 3))
        return True

    # ── 기록 ─────────────────────────────────────────────────────────
    def log(self, now, frame, record, *, cross_check, approach, ego, lead, stage):
        for car in self.cars:
            if car.state == 'active' and hasattr(car, 'pose'):
                x, y, yaw = car.pose
                self.vehicle_writer.writerow([round(now, 3), frame, car.id, car.move, round(x, 3), round(y, 3), '',
                                              round(yaw, 2), round(car.v, 3), round(car.s, 2), round(car.half_len, 3),
                                              round(car.half_wid, 3), car.state, car.decision or '', int(car.runner)])
        reader = approach.reader if approach is not None else None
        panel = reader.panel if reader is not None and reader.panel is not None else None
        current = cross_check.current if cross_check is not None else {}
        motion = current.get('motion')
        ego_t = ego.get_transform()
        v = ego.get_velocity()
        lead_t = lead.get_transform() if lead is not None else None
        if lead is not None and self.lead_box is None:
            box = lead.bounding_box
            self.lead_box = dict(half_len=round(box.extent.x, 3), half_wid=round(box.extent.y, 3))
        row = dict(time_s=round(now, 3), frame=frame, stage=stage,
                   ego_light='green' if stage == 'EGO_GREEN' else 'red',
                   ego_x=round(ego_t.location.x, 3), ego_y=round(ego_t.location.y, 3),
                   ego_yaw=round(ego_t.rotation.yaw, 2), ego_speed=round(math.hypot(v.x, v.y), 3),
                   signal_gap_m=record.get('signal_gap_m'), passed=int(bool(approach and approach.passed)),
                   cam_color=record.get('signal_color') or '', green_samples=record.get('signal_green_samples'),
                   permitted=int(bool(record.get('signal_permitted'))), cross_hold=int(bool(record.get('signal_cross_hold'))),
                   flow_estimate=current.get('estimate', ''),
                   flow_x=motion[0] if motion else '', flow_y=motion[1] if motion else '',
                   flow_speed=motion[2] if motion else '',
                   panel_x=round(panel[0], 3) if panel else '', panel_y=round(panel[1], 3) if panel else '',
                   panel_z=round(panel[2], 3) if panel else '', panel_points=panel[3] if panel else 0,
                   lead_x=round(lead_t.location.x, 3) if lead_t else '', lead_y=round(lead_t.location.y, 3) if lead_t else '',
                   lead_yaw=round(lead_t.rotation.yaw, 2) if lead_t else '',
                   active_cars=sum(c.state == 'active' for c in self.cars))
        if self.tick_writer is None:
            self.tick_writer = csv.DictWriter(self.tick_rows, fieldnames=list(row))
            self.tick_writer.writeheader()
        self.tick_writer.writerow(row)

    def stop_updates(self):
        """우리 차가 주차장으로 들어가면 배경 차량을 치운다(이후 판단과 무관)."""
        if self.finished:
            return
        for car in self.cars:
            if car.state == 'active':
                self._hide(car)
                car.events['hidden_at_end'] = True
        self.finished = True

    def close(self):
        for stream in (self.vehicle_rows, self.tick_rows):
            if not stream.closed:
                stream.close()

    def summary(self, ego=None, backplate=None):
        cars = []
        for car in self.cars:
            cars.append(dict(car.spec, half_len=round(car.half_len, 3), half_wid=round(car.half_wid, 3),
                             spawned_s=car.spawned_s, state=car.state, decision=car.decision, events=car.events,
                             label=MOVES[car.move]['label'], final_move=car.move))
        result = dict(seed=self.plan['seed'], runner_planned=self.plan['runner'], cross_green_s=self.cross_green_s,
                      arrival_rate_per_s=self.plan['arrival_rate_per_s'], events=self.events, runner=self.runner_info,
                      runners=self.runners_info, crossing_pair=self.plan.get('crossing_pair'),
                      moves={m: dict(self.meta[m], label=MOVES[m]['label'], side=MOVES[m]['side']) for m in MOVES},
                      cars=cars, ego_lane_y=EGO_LANE_Y, junction_box=JUNCTION_BOX,
                      lead_box=self.lead_box,
                      files=dict(vehicles='market_vehicles.csv', ticks='market_ticks.csv'),
                      note='시험 환경 정답. 우리 차 판단 코드에는 넘기지 않았다.')
        if ego is not None:
            box = ego.bounding_box
            result['ego_box'] = dict(half_len=round(box.extent.x, 3), half_wid=round(box.extent.y, 3),
                                     offset_x=round(box.location.x, 3), offset_y=round(box.location.y, 3))
        if backplate is not None:
            result['signal_backplate_truth'] = backplate
        return result


if __name__ == '__main__':
    import sys
    for seed in sys.argv[1:] or ['1']:
        print(json.dumps(make_plan(int(seed)), ensure_ascii=False))
