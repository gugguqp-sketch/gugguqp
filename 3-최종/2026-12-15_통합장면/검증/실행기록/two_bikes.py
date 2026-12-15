# 두 오토바이를 같은 순간 출발시켰을 때 중심 간 거리(오프라인, CARLA 서버 불필요)
import sys, math, bisect
sys.path.insert(0, sys.argv[1])
import yongam_busy_intersection as Y
from yongam_truck_cross import TruckBikeScene
from yongam_manual_moto import dist_profile
tb = TruckBikeScene(7, -17.05, 7.936, 1.444, 2.04, .4, manual=True, close_start=True)
launch_y, v0, vt = 34., 52/3.6, 72/3.6
ys = [launch_y - .05*k for k in range(int((launch_y+28)/.05)+1)]
arc = [0.]
for a, b in zip(ys, ys[1:]):
    p, q = Y.overtake_position(a, start_y=launch_y).location, Y.overtake_position(b, start_y=launch_y).location
    arc.append(arc[-1] + math.hypot(q.x-p.x, q.y-p.y))
def rear(t):
    d = dist_profile(t, v0, vt, 7.)
    i = max(1, bisect.bisect_left(arc, d))
    if d >= arc[-1]: y = ys[-1]
    else:
        u = (d-arc[i-1])/(arc[i]-arc[i-1]); y = ys[i-1]+u*(ys[i]-ys[i-1])
    l = Y.overtake_position(y, start_y=launch_y).location; return l.x, l.y
s = v = 0.; best = (99, 0)
for k in range(1, 200):
    t = k*.05
    v1 = min(tb.vt, v + 7*.05); s += .5*(v+v1)*.05; v = v1
    x2, y2, _ = tb.center_at(s)
    x1, y1 = rear(t)
    d = math.hypot(x1-x2, y1-y2)
    if d < best[0]: best = (d, t, x1, y1, x2, y2)
    if k % 10 == 0: print(f't={t:.1f} 뒤({x1:5.2f},{y1:6.1f}) 트럭뒤({x2:5.2f},{y2:6.1f}) 거리 {d:5.1f}')
print('최근접', [round(b, 2) for b in best])
