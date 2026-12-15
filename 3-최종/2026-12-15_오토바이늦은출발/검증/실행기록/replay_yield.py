import json, math, sys
sys.path.insert(0, '.')
from yield_planner import YieldPlanner
rows = [json.loads(l) for l in open(sys.argv[1])]
def dense_route(pts):
    out = []
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        yaw = math.degrees(math.atan2(y1 - y0, x1 - x0)); n = max(1, int(math.dist((x0, y0), (x1, y1)) / .5))
        for k in range(n):
            out.append(dict(x=x0 + (x1 - x0) * k / n, y=y0 + (y1 - y0) * k / n, yaw=yaw))
    return out
planner = YieldPlanner()
lo_t, hi_t = float(sys.argv[2]), float(sys.argv[3])
for r in rows:
    t = r['sim_s']
    if not lo_t <= t <= hi_t: continue
    e = r['ego']; ego = dict(x=e['x'], y=e['y'], yaw=e['yaw'], speed=e['speed_m_s'])
    route = dense_route([tuple(p) for p in r['route']])
    # 경로에서 내 차와 가장 가까운 점부터
    idx = min(range(len(route)), key=lambda i: math.dist((route[i]['x'], route[i]['y']), (ego['x'], ego['y'])))
    cmd = planner.update(t, ego, r['tracks'], route, idx, 2.45)
    ev = planner.events[-1] if planner.events else {}
    print(round(t, 2), 'ego', round(e['x'], 2), round(e['y'], 2), round(e['speed_m_s'], 2), '|',
          None if cmd is None else (cmd['mode'], round(cmd['speed'], 2)), '|', {k: ev.get(k) for k in ('s_in', 't_a', 't_b', 't_first', 'crawl_m_s', 'cap_m_s')} if cmd else '', sorted(planner.threats))
