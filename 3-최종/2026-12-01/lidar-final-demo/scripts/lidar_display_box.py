"""LiDAR로 관측한 표면을 감싸는 화면 표시용 박스."""
import math


def fit_box(points, timestamp, velocity):
    vx, vy = velocity
    # 한 회전 동안 이동한 반사점들을 최신 관측 시각에 맞춘다.
    xyz = []
    for x, y, z, measured in points:
        elapsed = min(.13, max(0., timestamp - measured))
        xyz.append((x + vx * elapsed, y + vy * elapsed, z))
    mx = sum(p[0] for p in xyz) / len(xyz)
    my = sum(p[1] for p in xyz) / len(xyz)
    xx = sum((x - mx)**2 for x, _, _ in xyz)
    yy = sum((y - my)**2 for _, y, _ in xyz)
    xy = sum((x - mx)*(y - my) for x, y, _ in xyz)
    spread = math.hypot(xx - yy, 2 * xy)
    # 적은 점이 잡힌 사람이나 작은 물체에 불안정한 방향을 붙이지 않는다.
    yaw = 0.
    if len(xyz) >= 12 and spread > .48*(xx + yy) and spread / len(xyz) > .18:
        yaw = math.atan2(2 * xy, xx - yy) / 2
    c, s = math.cos(yaw), math.sin(yaw)
    u, v, z = zip(*[((x - mx)*c + (y - my)*s, -(x - mx)*s + (y - my)*c, z)
                    for x, y, z in xyz])
    bounds = []
    for coordinates in (u, v, z):
        ordered = sorted(coordinates)
        trim = len(ordered) // 32
        bounds.append((ordered[trim], ordered[-1-trim]))
    mid_u, mid_v, mid_z = [(lo+hi)/2 for lo, hi in bounds]
    return dict(center=[mx+mid_u*c-mid_v*s, my+mid_u*s+mid_v*c, mid_z],
                extent=[max(.10, (hi-lo)/2 + .035) for lo, hi in bounds],
                yaw=math.degrees(yaw), measured_s=timestamp, velocity=velocity)


def project_box(box, timestamp):
    vx, vy = box['velocity']
    age = 0. if timestamp is None else max(0., min(.17, timestamp - box['measured_s']))
    age = min(age, 1.4 / max(.01, math.hypot(vx, vy)))
    x, y, z = box['center']
    return dict(center=[x+vx*age, y+vy*age, z], extent=list(box['extent']), yaw=box['yaw'])


def observed_boxes(track, timestamp, focused, compact):
    if not track['observed']:
        return []
    fit = track.get('display_box')
    lo, hi = track['lo'], track['hi']
    if fit is None:
        box = dict(center=[(a+b)/2 for a,b in zip(lo,hi)],
                   extent=[max(.10,(b-a)/2) for a,b in zip(lo,hi)], yaw=0.)
    else:
        box = project_box(fit, timestamp)
    length = max(box['extent'][:2]) * 2
    if compact and length > 5.:
        if not focused:
            return []
        dx, dy = [box['center'][k]-fit['center'][k] for k in (0, 1)] if fit else (0., 0.)
        cells = sorted(track.get('support_cells', ()), key=lambda cell: -cell[2])[:8]
        return [dict(center=[x+dx, y+dy, floor+height/2],
                     extent=[.19, .19, max(.10, height/2)], yaw=0.)
                for x,y,_,height,floor in cells]
    if compact and not focused and track['hi'][2] - track['lo'][2] < .18:
        return []
    return [box]
