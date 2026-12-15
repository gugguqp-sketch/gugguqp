"""서행 양보 판단기 오프라인 모형 시험(모형 예측, CARLA 아님). 사용: planner_sim.py 출발시각 [가림 0/1]"""
import math, sys
sys.path.insert(0, '<경로>/gugguqp/3-최종/2026-12-15_오토바이늦은출발/lidar-fusion/scripts')
from yield_planner import YieldPlanner
from yongam_routes import rectangle
release = float(sys.argv[1]); blocked = sys.argv[2] == '1' if len(sys.argv) > 2 else True
pts = [(1.65, 19.6), (1.65, 10.6), (1.24, 7.2), (-0.13, 4.0), (-2.37, 1.36), (-5.27, -0.54), (-10.3, -1.65), (-40, -1.65)]
route = []
for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
    yaw = math.degrees(math.atan2(y1 - y0, x1 - x0)); n = max(1, int(math.dist((x0, y0), (x1, y1)) / .5))
    route += [dict(x=x0 + (x1 - x0) * k / n, y=y0 + (y1 - y0) * k / n, yaw=yaw) for k in range(n)]
def smooth(u): u = min(1, max(0, u)); return u * u * (3 - 2 * u)
def bike_x(yc):
    if -40.88 < yc < -34.44: return -1.645 + 2.219 * smooth((yc + 40.88) / 6.44)
    if -34.44 <= yc <= -15.57: return -1.645 + 2.219
    if -15.57 < yc < 0.72: return -1.645 + 2.219 * (1 - smooth((yc + 15.57) / 16.29))
    return -1.645
planner = YieldPlanner()
START = float(sys.argv[3]) if len(sys.argv) > 3 else 1.0
dt, t = .05, 0.
ego = dict(x=1.65, y=19.6, yaw=-90., speed=0.); s_along = 0.; idx = 0
by, bv = -42.08, 0.; tid, hits, last_box = 1000, 0, None
events_seen = 0; min_gap = 99; stop_time = 0.
while t < 14:
    t = round(t + dt, 2)
    if t >= release:
        bv = min(16.6, bv + 7 * dt); by += bv * dt
    tracks = []
    tracks.append(dict(id=5, lo=[-2.9, -25.2, .5], hi=[-.4, -17.3, 3.5], vx=0., vy=0., hits=50, observed=True, velocity_confirmed=True))
    visible = by > -37.66 and not (-23. < by < -17.) and by < 25
    if visible and abs(t * 10 - round(t * 10)) < 1e-6:     # 0.1초마다 새 관측
        if hits >= 2 and (round(t * 10) % 2 == 0):           # 0.2초마다 ID 바뀜(조각남)
            tid += 1; hits = 0
        hits += 1
        bx = bike_x(by)
        last_box = dict(id=tid, lo=[bx - .4, by - 1., .55], hi=[bx + .4, by + 1., 1.2], vx=0., vy=0., hits=hits,
                        observed=True, velocity_confirmed=False)
    if visible and last_box is not None:
        tracks.append(last_box)
    # 내 차 경로 위치
    while idx + 1 < len(route) and math.dist((route[idx + 1]['x'], route[idx + 1]['y']), (ego['x'], ego['y'])) < \
            math.dist((route[idx]['x'], route[idx]['y']), (ego['x'], ego['y'])):
        idx += 1
    cmd = planner.update(t, ego, tracks, route, idx, 2.1 if t > START else .1, dt, view_blocked=blocked and ego['x'] > -6.)
    plan = 2.1 if t > START else 0.
    target = plan if cmd is None or cmd['mode'] == 'keep' else min(plan, cmd['speed']) if cmd['mode'] != 'go' else cmd['speed']
    v = ego['speed']
    v = min(target, v + 1.5 * dt) if target >= v else max(target, v - 4. * dt)
    ego['speed'] = v
    # 경로 따라 이동
    step = v * dt
    while step > 1e-9 and idx + 1 < len(route):
        nx, ny = route[idx + 1]['x'], route[idx + 1]['y']
        d = math.dist((nx, ny), (ego['x'], ego['y']))
        if d <= step:
            ego['x'], ego['y'] = nx, ny; ego['yaw'] = route[idx + 1]['yaw']; idx += 1; step -= d
        else:
            ego['x'] += (nx - ego['x']) / d * step; ego['y'] += (ny - ego['y']) / d * step; step = 0
    if v < .05: stop_time += dt
    if len(sys.argv) > 4 and abs(t * 4 - round(t * 4)) < 1e-6 and 7.5 <= t <= 11:
        print('  t', t, 'ego', round(ego['x'], 2), round(ego['y'], 2), 'v', round(v, 2), 'idx', idx, 'cmd', None if cmd is None else (cmd['mode'], round(cmd['speed'], 2)), 'bike y', round(by, 1), 'threats', list(planner.threats))
    # 간격(차체 다각형 근사: 중심 거리 - 반경)
    bx = bike_x(by)
    corners = rectangle(dict(x=ego['x'], y=ego['y'], yaw=ego['yaw']), (2.4, 1.08))
    xs, ys = zip(*corners)
    gx = max(0, max(min(xs) - (bx + .4), (bx - .4) - max(xs))); gy = max(0, max(min(ys) - (by + 1.), (by - 1.) - max(ys)))
    if t > release: min_gap = min(min_gap, math.hypot(gx, gy))
import json
if len(sys.argv) > 4:
    pass
for e in planner.events:
    if e['mode'] != 'caution' or e is planner.events[0]:
        print({k: e.get(k) for k in ('sim_s', 'mode', 'speed_m_s', 'v0', 's_in', 't_a', 't_b', 'early')})
print('stats', {k: (round(v, 2) if isinstance(v, float) else v) for k, v in planner.stats.items() if v})
print('min_gap(모형)', round(min_gap, 2), 'stop_time', round(stop_time, 2), 'ego end', round(ego['x'], 1), round(ego['y'], 1))
