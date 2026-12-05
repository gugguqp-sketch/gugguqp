"""LiDAR로 관측한 표면을 감싸는 화면 표시용 박스."""
import math

PARKED_VAN_HOLD_S = 1.5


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


def project_box(box, timestamp, *, max_age=.17):
    vx, vy = box['velocity']
    age = 0. if timestamp is None else max(0., min(max_age, timestamp - box['measured_s']))
    max_distance = 2.2 if box.get('road_kind') == 'bike' else 1.4
    age = min(age, max_distance / max(.01, math.hypot(vx, vy)))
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


def fit_vehicle(track, sensor, previous=None):
    """진행 축 기준으로 반사 범위를 재고 가려진 쪽은 승용차 폭·길이로 보완한다."""
    points = track.get('display_points', ())
    if len(points) < 8:
        return None
    fit = track['display_box']
    if previous and previous.get('vehicle_fit') and previous['measured_s'] == fit['measured_s']:
        return previous
    vx, vy = track['vx'], track['vy']
    previous = previous if previous and previous.get('vehicle_fit') else None
    if math.hypot(vx, vy) < 1.4:
        if previous is None:
            return None
        yaw = math.radians(previous['yaw'])
        vx, vy = fit['velocity']
    else:
        yaw = math.atan2(vy, vx)
        if previous is not None:
            old_yaw = math.radians(previous['yaw'])
            change = (yaw - old_yaw + math.pi / 2) % math.pi - math.pi / 2
            yaw = old_yaw + .28 * change

    c, s = math.cos(yaw), math.sin(yaw)
    stamp = fit['measured_s']
    along, across, heights = [], [], []
    for x, y, z, t in points:
        age = min(.15, max(0., stamp - t))
        x, y = x + vx*age, y + vy*age
        along.append(x*c + y*s)
        across.append(-x*s + y*c)
        heights.append(z)

    def limits(values):
        ordered = sorted(values)
        trim = len(ordered) // 32
        return ordered[trim], ordered[-trim-1]

    u0, u1 = limits(along)
    v0, v1 = limits(across)
    if not (.42 <= v1-v0 <= 2.75 and u1-u0 <= 5.7):
        return None
    z_top = limits(heights)[1]
    lx = u1-u0
    ly = v1-v0
    expected_x, expected_y = (4.40, 1.84) if previous is None else (.15*4.40 + 1.7*previous['extent'][0],
                                                                  .15*1.84 + 1.7*previous['extent'][1])
    length = max(4.05, min(5.35, max(lx + .10, expected_x)))
    width = max(1.60, min(2.20, max(ly + .08, expected_y)))
    su = sensor['x']*c + sensor['y']*s
    sv = -sensor['x']*s + sensor['y']*c
    u, v = (u0+u1)/2, (v0+v1)/2
    du, dv = su-u, sv-v
    if abs(du) > .8 * abs(dv):
        u -= math.copysign(max(0., (length - lx)/2), du)
    if abs(dv) > .40 * abs(du):
        v -= math.copysign(max(0., (width - ly)/2), dv)
    x, y = u*c-v*s, u*s+v*c
    floor = min(z_top-.95, min(heights)-.12)
    return dict(center=[x, y, (z_top+floor)/2],
                extent=[length/2, width/2, (z_top-floor)/2], yaw=math.degrees(yaw),
                measured_s=stamp, velocity=(vx, vy), vehicle_fit=True)


def fit_road_vehicle(track, sensor, previous=None, *, road_axis=None):
    """반사점이 잡힌 면과 차량 크기 범위로 표시용 박스를 계산한다."""
    fit = track.get('display_box')
    points = track.get('display_points', ())
    if fit is None or len(points) < 6:
        return None
    stamp = fit['measured_s']
    if previous and previous['measured_s'] == stamp:
        return previous
    ground = sensor.get('ground_z', sensor['z'] - .27)
    z_top = sorted(p[2] for p in points)[int(.94 * (len(points) - 1))]
    long, short = sorted((2*extent for extent in fit['extent'][:2]), reverse=True)
    velocity = (track['vx'], track['vy']) if track.get('velocity_confirmed') else fit['velocity']
    speed = math.hypot(*velocity)
    age = .16
    if speed >= 3. and 1. <= long <= 3.1 and short <= 1.20 and z_top-ground < 1.85:
        kind, size = 'bike', (2.05, .76, 1.45)
    elif long >= 6.15 and 1.75 <= z_top-ground <= 3.5 and short <= 3.15:
        kind, size = 'truck', (7.8, 2.55, 3.35)
    elif previous and previous['road_kind'] != 'bike':
        kind = previous['road_kind']
        size = {'truck': (7.8, 2.55, 3.35), 'van': (5.65, 2.05, 2.50), 'car': (4.4, 1.84, 1.52)}[kind]
    elif 1.65 <= long <= 6.3 and .22 <= short <= 2.9 and 1.77 <= z_top-ground <= 2.65:
        kind, size = 'van', (5.65, 2.05, 2.50)
    elif 1.65 <= long <= 5.6 and .55 <= short <= 2.6 and .82 <= z_top-ground <= 1.9:
        kind, size = 'car', (4.40, 1.84, 1.52)
    else:
        return None
    if kind != 'bike':
        age = .26 if speed >= .8 else .42
    same_kind = previous and previous['road_kind'] == kind
    lane = road_axis(*fit['center'][:2]) if road_axis is not None and kind != 'bike' else None
    yaw = math.radians(fit['yaw']) + (math.pi/2 if fit['extent'][1] > fit['extent'][0] else 0.)
    if lane is not None:
        yaw = math.radians(lane[0])
        lane_x, lane_y = math.cos(yaw), math.sin(yaw)
        along_speed = velocity[0]*lane_x + velocity[1]*lane_y
        along_speed = along_speed if track.get('velocity_confirmed') and abs(along_speed) >= 1.4 else 0.
        velocity = (along_speed*lane_x, along_speed*lane_y)
    elif speed >= 1.4:
        yaw = math.atan2(velocity[1], velocity[0])
    elif same_kind:
        yaw = math.radians(previous['yaw'])
        velocity = (0., 0.)
    elif kind in ('van', 'truck'):
        if long < 3.2:
            dx, dy = (fit['center'][0] - sensor['x'], fit['center'][1] - sensor['y'])
            yaw = math.atan2(dy, dx)
        yaw = round(yaw / (math.pi / 2)) * (math.pi / 2)
        velocity = (0., 0.)
    if same_kind and lane is None:
        prior_yaw = math.radians(previous['yaw'])
        delta = (yaw - prior_yaw + math.pi/2) % math.pi - math.pi/2
        yaw = prior_yaw + .64*delta
    c, s = math.cos(yaw), math.sin(yaw)
    u, v = [], []
    for x, y, _, measured in points:
        dt = max(0., min(.12, stamp - measured))
        x, y = x + velocity[0]*dt, y + velocity[1]*dt
        u.append(x*c + y*s)
        v.append(-x*s + y*c)
    u.sort(); v.sort()
    trim = len(u)//25
    lu, lv = u[-1-trim]-u[trim], v[-1-trim]-v[trim]
    if lu > max(8.6, size[0] + .8) or lv > size[1] + .70:
        return None
    length, width, height = max(size[0], lu+.05), max(size[1], lv+.05), max(size[2], z_top-ground)
    if lane is not None:
        length, width = min(length, size[0]+.35), min(width, size[1]+.25)
    pu, pv = (u[-1-trim]+u[trim])/2, (v[-1-trim]+v[trim])/2
    du, dv = sensor['x']*c + sensor['y']*s - pu, -sensor['x']*s + sensor['y']*c - pv
    if abs(du) >= .65 * abs(dv):
        pu -= math.copysign(max(0., (length-lu)/2), du)
    if abs(dv) >= .38 * abs(du):
        pv -= math.copysign(max(0., (width-lv)/2), dv)
    if lane is not None and lv < width*.80:
        lane_center = -lane[1]*s + lane[2]*c
        delta = lane_center - pv
        if abs(delta) <= .9:
            pv += .72*delta
    center = [pu*c-pv*s, pu*s+pv*c, ground+height/2]
    parked = kind == 'van' and lane is not None and speed < .8 and math.hypot(*velocity) < .3
    if same_kind:
        projected = project_box(previous, stamp, max_age=previous['hold_s'])['center']
        blend = .25 if parked else .78 if speed >= 3. else .55
        lateral_shift = (projected[1]-center[1])*c - (projected[0]-center[0])*s
        if lane is None or abs(lateral_shift) <= .8:
            center = [a + blend*(b-a) for a,b in zip(projected, center)]
    if parked:
        age = PARKED_VAN_HOLD_S
    return dict(center=center, extent=[length/2, width/2, height/2], yaw=math.degrees(yaw),
                measured_s=stamp, velocity=velocity, road_kind=kind, parked=parked, hold_s=age,
                support=min(lu/length, 1.) + min(lv/width, 1.))
