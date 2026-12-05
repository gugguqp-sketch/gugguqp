"""시험 오토바이 M 의 끼어들기 조건을 시드마다 무작위로 정하고, 주행 뒤 M 의 거동을 측정한다.

참고 논문: 김동범 외(2023) "이륜차 난폭운전 분류 방법: 궤적 유사성을 활용하여", 대한공간정보학회지 31(4) 43-51.
  논문은 이륜차 난폭운전을 급가속·급감속·급회전으로 나누고 속도·가속도·각속도·저크로 강도를 단계화했다.
  여기서는 그 평가 항목을 '시험 상대역 M 을 어떤 강도로 연출할지'와 '실제로 어떤 강도였는지 기록'에만 쓴다.
  - 급가속: M 의 가속 페달 상한, 순항·통과 뒤 속도  -> 측정: 최대 종방향 가속도, 저크, 최고 속도
  - 급회전(여기서는 직진 중 급진로변경): 비켜나는 거리, 복귀 구간 길이, 비켜나는 폭 -> 측정: 최대 요레이트, 횡가속도
  - 급감속: v29 추월 연출에는 M 의 급제동 장면이 없어 단계에 넣지 않음(측정값만 기록)
  논문에는 단계별 기준 수치 표가 없으므로 '논문 L1~L5 에 해당' 이라고 말하지 않는다.
  단계(1~3)는 v29 검증 기준 경로와 비교한 상대 강도다.

A 의 판단 코드에는 아무 값도 전달하지 않는다. 여기서 만든 값은 시험 관리(M 상대역)와 평가 기록에만 쓰인다.
"""
import copy
import csv
import json
import math
import random

from yongam_pressure_motorcycle import overtake as pressure_overtake

# v29 실제 기록(results/team-signal-20261107-075555-12236): 추월 경로 시작 뒤 차축 y 는 약 35.5
NOMINAL_START_Y = 35.5
REAR_X = -0.7275          # v29 기록의 kawasaki ninja 뒤 차축 위치
MIN_SHIFT_M = 12.0        # 이보다 짧게 비켜나지 않음
RETURN_MARGIN_M = 0.5     # 비켜나기가 끝난 뒤 복귀 시작까지 최소 여유

# 단계별 범위. 위치(언제·어디서) 값은 모든 단계 공통, 강도 값만 단계별로 다르다.
COMMON = dict(
    launch_delay_s=(0.0, 0.6),        # v29 출발 조건(A 초입 출발+C 통과)이 맞은 뒤 추가 대기. M 이 A 뒤 8 m 안으로 붙으면 대기 없이 출발
    standoff_m=(16.0, 26.0),          # A 출발 전 M 이 A 뒤에 서 있는 거리
)
LEVELS = {
    # pass_x 는 v29(-1.2)보다 A 쪽으로 붙지 않게, return_start_y 는 v29(7.0)+0.5 이하로 제한:
    # v29 기록에서도 A-M 최소 차체 간격이 0.74 m 로 시험 중단 기준 0.5 m 에 가까웠기 때문.
    1: dict(name='보통', shift_length_m=(30.0, 36.0), pass_x=(-1.65, -1.40), return_start_y=(3.0, 6.0), return_span_m=(20.0, 26.0),
            cruise_m_s=(16.0, 18.0), shift_m_s=(11.0, 13.0), throttle=(0.60, 0.70), severity=(0.45, 0.85)),
    2: dict(name='공격적', shift_length_m=(24.0, 32.0), pass_x=(-1.45, -1.20), return_start_y=(4.0, 7.5), return_span_m=(18.0, 24.0),
            cruise_m_s=(18.0, 21.0), shift_m_s=(13.0, 15.0), throttle=(0.70, 0.82), severity=(0.85, 1.05)),
    3: dict(name='매우 공격적', shift_length_m=(20.0, 28.0), pass_x=(-1.30, -1.20), return_start_y=(5.0, 7.5), return_span_m=(19.0, 23.0),
            cruise_m_s=(20.0, 22.0), shift_m_s=(14.0, 16.0), throttle=(0.80, 0.90), severity=(1.05, 1.20)),
}
SPEED_LIMIT_M_S = 23.0    # v29 M max_speed_m_s 24 보다 낮게


def baseline_params(cfg):
    r = cfg.get('M_return', {})
    m = cfg['vehicles']['M']
    return dict(level=0, launch_delay_s=0.0, standoff_m=cfg.get('M_surprise', {}).get('standstill_m', 22.0),
                shift_length_m=cfg.get('M_shift_length_m', 28.0), pass_x=r.get('pass_x', -1.2),
                return_start_y=r.get('return_start_y', 7.0), return_span_m=r.get('return_start_y', 7.0) - r.get('return_end_y', -14.5),
                cruise_m_s=m['cruise_m_s'], shift_m_s=m['shift_m_s'], throttle=cfg.get('M_surprise', {}).get('throttle', 0.8),
                post_pass_cruise_m_s=m.get('post_pass_cruise_m_s', m['cruise_m_s']),
                post_pass_shift_m_s=m.get('post_pass_shift_m_s', m['shift_m_s']))


def feasible_length(start_rear_y, length, return_start_y):
    """비켜나기가 복귀 시작 전에 끝나도록 길이를 줄인다 (v29 overtake 는 그 경계에서 x 가 이어지지 않으면 튐)."""
    room = start_rear_y - return_start_y - RETURN_MARGIN_M
    return max(MIN_SHIFT_M, min(length, room))


def route_for(params, start_y=NOMINAL_START_Y, start_x=1.65, yaw=-90.0, cfg=None, rear_x=REAR_X):
    """v29 overtake() 를 그대로 쓰고, 무작위 값만 넣는다. start_y 는 M 차체 중심 y."""
    base = dict((cfg or {}).get('M_return', {}))
    heading = math.radians(yaw)
    ry = start_y + rear_x * math.sin(heading)
    length = feasible_length(ry, params['shift_length_m'], params['return_start_y'])
    base.update(pass_x=params['pass_x'], return_start_y=params['return_start_y'],
                return_end_y=params['return_start_y'] - params['return_span_m'])
    base.setdefault('shift_style', 'smooth')
    return pressure_overtake(start_y, start_x, length, rear_x, yaw, **base), length


def lateral_profile(route, params, length):
    """계획 경로의 곡률 x 계획 속도^2 (횡가속도) 최대값: 비켜나기 구간과 복귀 구간 따로."""
    shift_end_y = route[0]['y'] - length
    shift_max = ret_max = 0.0
    for a, b, c in zip(route, route[1:], route[2:]):
        ax, ay, bx, by, cx, cy = a['x'], a['y'], b['x'], b['y'], c['x'], c['y']
        ab, bc, ca = math.dist((ax, ay), (bx, by)), math.dist((bx, by), (cx, cy)), math.dist((cx, cy), (ax, ay))
        if ab * bc * ca < 1e-9:
            continue
        k = abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax)) / (ab * bc * ca) * 2.0
        if b['y'] > shift_end_y:
            shift_max = max(shift_max, params['shift_m_s'] ** 2 * k)
        elif b['y'] >= params['return_start_y'] - params['return_span_m'] - 0.5:
            ret_max = max(ret_max, params['cruise_m_s'] ** 2 * k)
    return shift_max, ret_max


def severity(params, cfg, base=None):
    """v29 기준 경로 대비 계획 횡가속도 비율 (1.0 = v29 와 같은 날카로움)."""
    base = base or baseline_params(cfg)
    r0, l0 = route_for(base, cfg=cfg)
    s0, t0 = lateral_profile(r0, base, l0)
    r1, l1 = route_for(params, cfg=cfg)
    s1, t1 = lateral_profile(r1, params, l1)
    ref = max(s0, t0)
    return dict(ratio=max(s1, t1) / ref, shift_lat_m_s2=s1, return_lat_m_s2=t1,
                baseline_shift_lat_m_s2=s0, baseline_return_lat_m_s2=t0, planned_shift_length_m=l1)


def sample(cfg, level, rng, tries=400):
    """단계 안에서 무작위 값을 뽑는다. 계획 강도가 단계 범위를 벗어나면 다시 뽑는다."""
    if level not in LEVELS:
        raise ValueError('단계는 1, 2, 3 중 하나')
    spec = LEVELS[level]
    base = baseline_params(cfg)
    last = None
    for _ in range(tries):
        p = dict(level=level, level_name=spec['name'])
        for k, (lo, hi) in COMMON.items():
            p[k] = rng.uniform(lo, hi)
        for k in ('shift_length_m', 'pass_x', 'return_start_y', 'return_span_m', 'cruise_m_s', 'shift_m_s', 'throttle'):
            lo, hi = spec[k]
            p[k] = rng.uniform(lo, hi)
        p['post_pass_cruise_m_s'] = min(SPEED_LIMIT_M_S, p['cruise_m_s'] + 2.0)
        p['post_pass_shift_m_s'] = min(SPEED_LIMIT_M_S, p['shift_m_s'] + 6.0)
        sev = severity(p, cfg, base)
        p['planned'] = sev
        last = p
        lo, hi = spec['severity']
        if lo <= sev['ratio'] <= hi:
            return p
    raise RuntimeError('단계 %d 범위 안의 조건을 찾지 못함 (마지막 강도 %.2f)' % (level, last['planned']['ratio']))


def apply(cfg, params, seed):
    """v29 설정을 복사해 M 관련 값만 바꾼다. 나머지(A 판단·B·C·보행자·신호)는 그대로."""
    out = copy.deepcopy(cfg)
    out['version'] = str(cfg.get('version', 'v29')) + '-randomM'
    out['description'] = cfg.get('description', '') + ' + 시험 오토바이 M 무작위 끼어들기(시드 %s, 단계 %s)' % (seed, params['level'])
    out['random_used'] = True
    out['seed'] = seed
    out['M_shift_length_m'] = round(params['shift_length_m'], 3)
    r = dict(out.get('M_return', {}))
    r.update(pass_x=round(params['pass_x'], 3), return_start_y=round(params['return_start_y'], 3),
             return_end_y=round(params['return_start_y'] - params['return_span_m'], 3))
    out['M_return'] = r
    s = dict(out.get('M_surprise', {}))
    s.update(standstill_m=round(params['standoff_m'], 3), throttle=round(params['throttle'], 3))
    out['M_surprise'] = s
    m = dict(out['vehicles']['M'])
    m.update(cruise_m_s=round(params['cruise_m_s'], 3), shift_m_s=round(params['shift_m_s'], 3),
             post_pass_cruise_m_s=round(params['post_pass_cruise_m_s'], 3), post_pass_shift_m_s=round(params['post_pass_shift_m_s'], 3))
    out['vehicles'] = dict(out['vehicles'], M=m)
    out['M_random'] = dict(seed=seed, level=params['level'], level_name=params.get('level_name'),
                           launch_delay_s=round(params['launch_delay_s'], 3), planned=params.get('planned'),
                           reference='김동범 외(2023) 대한공간정보학회지 31(4) 43-51 의 평가 항목(급가속·급회전) 참고, 단계는 v29 대비 상대 강도')
    return out


def runtime_overtake(state_pose, cfg, rear_x):
    """시험 실행 중: M 이 실제로 있는 곳에서 추월 경로를 만들고, 복귀 전에 비켜나기가 끝나도록 길이를 맞춘다."""
    r = dict(cfg.get('M_return', {}))
    heading = math.radians(state_pose['yaw'])
    ry = state_pose['y'] + rear_x * math.sin(heading)
    length = feasible_length(ry, cfg.get('M_shift_length_m', 28.0), r.get('return_start_y', 7.0))
    if ry - r.get('return_start_y', 7.0) - RETURN_MARGIN_M < MIN_SHIFT_M:
        # M 이 너무 북쪽에서 출발: 복귀 구간을 그만큼 북쪽(아래)으로 민다.
        drop = MIN_SHIFT_M - (ry - r['return_start_y'] - RETURN_MARGIN_M)
        r['return_start_y'] -= drop
        r['return_end_y'] -= drop
        r['end_y'] = min(r.get('end_y', -75.0), r['return_end_y'] - 5.0)
    route = pressure_overtake(state_pose['y'], state_pose['x'], length, rear_x, state_pose['yaw'], **r)
    return route, length, r


# 출발 순간 A 차체와의 계획 간격. v29 시험 중단 기준은 0.5 m, v29 기록 최소는 0.74 m.
LAUNCH_CLEARANCE_M = 1.2
LOOK_AHEAD_S = 0.6           # 0.6 초 뒤(최소 2 m 앞) 위치에서도 출발 가능해야 계속 다가감. 아니면 A 속도 이하로 기다림
FORCE_LAUNCH_S = 2.0         # 출발 조건이 맞았는데 간격 부족으로 2 초 넘게 못 나가면 가장 넓은 안으로 출발(경고 기록)
SHIFT_LAT_CAP_M_S2 = 7.0     # 비켜나기 구간 계획 횡가속도 상한 (v29 4.1, v29 실제 측정 최대 6.3)
RETURN_SHIFTS_M = (0.0, 4.0, 8.0, 12.0)
CUT_IN_AHEAD_M = 6.0         # A 가 곧 출발해 이만큼 앞으로 와도 M 과 겹치지 않아야 함 (A 코앞 끼어들기 방지)   # A 차로 복귀 구간을 북쪽으로 미루는 거리 후보


def _a_bodies(a_poly, a_speed, a_yaw):
    """A 현재 차체 + 앞으로 밀어 본 차체들 (시험 관리 전용 정답 정보).
    A 가 서 있어도 곧 출발할 수 있으므로 CUT_IN_AHEAD_M 까지 2 m 간격으로 민 차체를 함께 본다
    (M 이 A 코앞에서 A 차로로 끼어들지 않게). A 가 움직이면 1.5 초 동안 갈 거리까지 더 본다."""
    c, s_ = math.cos(math.radians(a_yaw)), math.sin(math.radians(a_yaw))
    reach = max(CUT_IN_AHEAD_M, a_speed * 1.5)
    bodies = [a_poly]
    d = 2.0
    while d <= reach + 1e-9:
        bodies.append([(x + c * d, y + s_ * d) for x, y in a_poly])
        d += 2.0
    return bodies


def route_clearance(route, a_poly, m_box, a_speed=0.0, a_yaw=-90.0):
    """계획한 M 경로(차체 중심)가 A 차체 옆을 지나갈 때의 최소 간격. A 남쪽 끝보다 3 m 북쪽까지만 본다."""
    from yongam_routes import rectangle
    from t_junction_fixture import polygon_distance
    (ex, ey), (ox, oy) = m_box
    south = max(q[1] for q in a_poly) + 6.0
    bodies = _a_bodies(a_poly, a_speed, a_yaw)
    north = min(q[1] for b in bodies for q in b) - 3.0
    # 작은 거리 하한부터 정밀 검사: 가장 가까운 쌍을 먼저 찾으면
    # 나머지 먼 쌍은 안전하게 생략할 수 있다. 정확한 최소값은 동일하다.
    bounds=[(min(x for x,y in b),max(x for x,y in b),min(y for x,y in b),max(y for x,y in b)) for b in bodies]
    pairs=[]
    for p in route[::2]:
        if p['y']>south:continue
        if p['y']<north:break
        m=rectangle(p,(ex,ey),(ox,oy))
        mx0,mx1=min(x for x,y in m),max(x for x,y in m)
        my0,my1=min(y for x,y in m),max(y for x,y in m)
        for b,(bx0,bx1,by0,by1) in zip(bodies,bounds):
            dx=max(0.,mx0-bx1,bx0-mx1);dy=max(0.,my0-by1,by0-my1)
            pairs.append((dx*dx+dy*dy,m,b))
    best=1e9
    for lower,m,b in sorted(pairs,key=lambda item:item[0]):
        if lower>best*best+1e-12:break
        best=min(best,polygon_distance(m,b))
        if best==0.:return 0.
    return best


def plan_launch(state_pose, cfg, rear_x, a_poly, m_box, a_speed=0.0, a_yaw=-90.0):
    """지금 위치에서 출발한다면: 무작위로 정한 길이·폭을 먼저 쓰고, A 와 간격이 모자라면
    더 짧게(횡가속도 상한 안에서) 또는 더 바깥(x −1.65 까지)으로 바꿔 본다. 가장 처음 만족하는 안을 쓴다."""
    r = dict(cfg.get('M_return', {}))
    m = cfg['vehicles']['M']
    heading = math.radians(state_pose['yaw'])
    ry = state_pose['y'] + rear_x * math.sin(heading)
    rx = state_pose['x'] + rear_x * math.cos(heading)
    L0 = cfg.get('M_shift_length_m', 28.0)
    best = None
    xs = []
    x = r.get('pass_x', -1.2)
    while x >= -1.65 - 1e-9:
        xs.append(round(x, 3))
        x -= 0.1
    if xs[-1] > -1.65:
        xs.append(-1.65)
    evaluation_end_y=min(q[1] for b in _a_bodies(a_poly,a_speed,a_yaw) for q in b)-3.-abs(rear_x)-2.
    # 3) 그래도 모자라면(A 가 교차로 안쪽까지 들어와 선 경우) A 차로로 돌아오는 구간을 북쪽으로 미뤄 A 를 완전히 지난 뒤 들어옴
    for shift in RETURN_SHIFTS_M:
        r_s = dict(r, return_start_y=r.get('return_start_y', 7.0) - shift, return_end_y=r.get('return_end_y', -14.5) - shift)
        r_s['end_y'] = min(r.get('end_y', -75.0), r_s['return_end_y'] - 5.0)
        for px in xs:
            dx = abs(px - rx)
            l_cap = math.sqrt(m['shift_m_s'] ** 2 * 5.7735 * dx / SHIFT_LAT_CAP_M_S2) if dx > 0 else MIN_SHIFT_M
            lengths, L = [], L0
            while L >= max(MIN_SHIFT_M, l_cap) - 1e-9:
                lengths.append(L)
                L -= 4.0
            if not lengths:
                lengths = [max(MIN_SHIFT_M, l_cap)]
            for L in lengths:
                rr = dict(r_s, pass_x=px)
                length = feasible_length(ry, L, rr.get('return_start_y', 7.0))
                if ry - rr.get('return_start_y', 7.0) - RETURN_MARGIN_M < MIN_SHIFT_M:
                    drop = MIN_SHIFT_M - (ry - rr['return_start_y'] - RETURN_MARGIN_M)
                    rr['return_start_y'] -= drop
                    rr['return_end_y'] -= drop
                    rr['end_y'] = min(rr.get('end_y', -75.0), rr['return_end_y'] - 5.0)
                route = pressure_overtake(state_pose['y'], state_pose['x'], length, rear_x, state_pose['yaw'], evaluation_end_y=evaluation_end_y, **rr)
                gap = route_clearance(route, a_poly, m_box, a_speed, a_yaw)
                cand = dict(route=route, shift_length_m=length, M_return=rr, clearance_m=gap,
                            changed=(px != round(r.get('pass_x', -1.2), 3) or abs(length - L0) > 1e-6 or shift > 0), return_shift_m=shift)
                if best is None or gap > best['clearance_m']:
                    best = cand
                if gap >= LAUNCH_CLEARANCE_M:
                    cand['ok'] = True
                    cand['route']=pressure_overtake(state_pose['y'],state_pose['x'],length,rear_x,state_pose['yaw'],**rr)
                    return cand
    best['ok'] = False
    best['route']=pressure_overtake(state_pose['y'],state_pose['x'],best['shift_length_m'],rear_x,state_pose['yaw'],**best['M_return'])
    return best


def launch_decision(now, state_pose, m_speed, a_poly, a_speed, a_yaw, cfg, rear_x, m_box, cache):
    """시험 관리 전용. 0.1 초마다 다시 계산하고 그 사이에는 이전 결과를 씀.
    hold: 더 다가가면 A 를 1.2 m 이상 비켜 갈 수 없음 -> A 속도 이하로
    stop: 지금 출발해도 1.2 m 를 못 지킴 -> 정지
    """
    if cache.get('t') is not None:
        # 출발이 불가능했던 직후에는 계산을 0.5 초마다만 (노트북 부담)
        wait = 0.099 if cache['d']['plan']['ok'] else 0.499
        if now - cache['t'] < wait:
            return cache['d']
    cur = plan_launch(state_pose, cfg, rear_x, a_poly, m_box, a_speed, a_yaw)
    ahead_ok = True
    if cur['ok']:
        d_ahead = max(2.0, m_speed * LOOK_AHEAD_S)
        h = math.radians(state_pose['yaw'])
        ap = dict(state_pose, x=state_pose['x'] + math.cos(h) * d_ahead, y=state_pose['y'] + math.sin(h) * d_ahead)
        moved = [(x, y) for x, y in a_poly]
        if a_speed > 0.3:
            c, s_ = math.cos(math.radians(a_yaw)), math.sin(math.radians(a_yaw))
            moved = [(x + c * a_speed * LOOK_AHEAD_S, y + s_ * a_speed * LOOK_AHEAD_S) for x, y in a_poly]
        ahead_ok = plan_launch(ap, cfg, rear_x, moved, m_box, a_speed, a_yaw)['ok']
    d = dict(plan=cur, hold=(not cur['ok']) or not ahead_ok, stop=not cur['ok'])
    cache.update(t=now, d=d)
    return d


def _smooth(values, half=3):
    out = []
    for i in range(len(values)):
        w = values[max(0, i - half):i + half + 1]
        out.append(sum(w) / len(w))
    return out


def measure(csv_path):
    """vehicles.csv 의 M·A 기록에서 논문 항목에 맞춘 거동 값을 계산 (CARLA 실제 자세·속도, 프레임 간격 그대로).

    IMU 를 따로 달지 않고 같은 물리량(종방향 가속도, 요레이트, 횡가속도=속도x요레이트, 저크)을 자세 기록에서 구한다.
    값은 0.2 초 정도의 이동 평균 뒤 계산한다(논문도 이동 창 평균·최대를 사용).
    """
    rows = {'M': [], 'A': []}
    with open(csv_path, newline='') as f:
        for r in csv.DictReader(f):
            if r['vehicle'] in rows:
                rows[r['vehicle']].append(r)
    m = rows['M']
    if len(m) < 10:
        raise ValueError('M 기록이 너무 짧음')
    t = [float(r['sim_s']) for r in m]
    v = _smooth([float(r['speed_m_s']) for r in m])
    yaw = [math.radians(float(r['yaw'])) for r in m]
    unwrapped = [yaw[0]]
    for a in yaw[1:]:
        d = (a - unwrapped[-1] + math.pi) % (2 * math.pi) - math.pi
        unwrapped.append(unwrapped[-1] + d)
    yaw_s = _smooth(unwrapped)

    def deriv(x):
        return [(x[min(i + 1, len(x) - 1)] - x[max(i - 1, 0)]) / max(1e-6, t[min(i + 1, len(t) - 1)] - t[max(i - 1, 0)]) for i in range(len(x))]

    acc = _smooth(deriv(v))
    jerk = _smooth(deriv(acc))
    yaw_rate = _smooth(deriv(yaw_s))
    lat = [vv * yr for vv, yr in zip(v, yaw_rate)]
    launched = [i for i, r in enumerate(m) if r.get('M_launched') == 'True']
    i0 = launched[0] if launched else 0
    seg = range(i0, len(m))
    res = dict(frames=len(m), dt_mean_s=(t[-1] - t[0]) / max(1, len(t) - 1),
               peak_speed_km_h=max(v) * 3.6,
               max_long_acc_m_s2=max(acc[i] for i in seg), max_long_dec_m_s2=-min(acc[i] for i in seg),
               max_jerk_m_s3=max(abs(jerk[i]) for i in seg),
               max_yaw_rate_deg_s=math.degrees(max(abs(yaw_rate[i]) for i in seg)),
               max_lat_acc_m_s2=max(abs(lat[i]) for i in seg))
    # 끼어든 위치: 추월 뒤 다시 A 차로(x>1.2)로 들어온 첫 지점, 그때 A 와의 간격
    passed = False
    for i in seg:
        x = float(m[i]['x'])
        if x < 0.6:
            passed = True
        if passed and x > 1.2:
            res['cut_back_y'] = float(m[i]['y'])
            res['cut_back_sim_s'] = t[i]
            break
    gaps = [float(r['gap_AM_m']) for r in rows['A'] if r.get('gap_AM_m') not in (None, '')]
    if gaps:
        res['min_A_M_body_gap_m'] = min(gaps)
    stops = [r for r in rows['A'] if r.get('turn_guard_stop') == 'True']
    res['A_turn_guard_stopped'] = bool(stops)
    if stops:
        res['A_turn_guard_stop_s'] = float(stops[0]['sim_s'])
    if launched:
        res['M_launch_sim_s'] = t[i0]
        res['M_launch_y'] = float(m[i0]['y'])
    return res


def write_report(out_dir, cfg_used, measured, status):
    rep = dict(status=status, M_random=cfg_used.get('M_random'), measured=measured,
               note='측정값은 CARLA 자세·속도 기록에서 계산. 논문 단계 수치와 직접 비교하지 않음.')
    (out_dir / 'M_random_report.json').write_text(json.dumps(rep, ensure_ascii=False, indent=2))
    return rep


def new_rng(seed):
    return random.Random(seed)
