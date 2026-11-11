"""서쪽 도로 갓길 정차 차량 뒤에서 어린이(W)가 무작위로 튀어나오게 하는 선택 설정 (설정 키 walker_random).

v29 는 항상 4번째 정차 차량(P4, 가리는 SUV) 앞 5 m 에서, A 가 x −53 m 에 오면 2 m/s 로 나온다.
여기서는 시드마다 아래 값을 바꾼다. A 판단 코드와 입력은 바꾸지 않는다.
  - 숨는 차량: P2·P3·P4 중 하나 (P1 은 B 차로 변경 구간, P5~P7 은 차 사이 틈이 2.2 m 로 좁아 제외)
  - 숨는 위치: 그 차 앞범퍼(서쪽)와 다음 차 뒤범퍼 사이 틈 안, 양쪽 범퍼에서 1 m 이상
  - 나오는 시점·속도는 두 가지 묶음(--child-profile) 중 하나 (기본 latest):
    latest (팀 최신 fast-v10 기준, 2026-11-11): A 앞범퍼가 어린이보다 7.0~8.5 m 동쪽에 왔을 때 3.2~3.8 m/s 로 뛰어나옴
           (팀 최신값: 약 7.4 m·3.5 m/s, 결과 ped-rear-fast-20261110-04 에서 잼), 차 보는 시간 0.3~0.6 s, 돌아갈 때 2.0 m/s
    v29    (이전): 12.5~16 m 에서 1.6~2.4 m/s (v29 약 13.9 m·2.0 m/s), 차 보는 시간 0.3~1.0 s, 돌아갈 때 같은 속도
  - 차로 안으로 들어오는 깊이 y −2.4~−1.5 (v29 −1.85, 차로 중심 −1.65)
어린이 위치와 출발 조건은 시험 관리 값이며 A 에는 전달하지 않는다. A 는 지금처럼 LiDAR 후보로만 판단한다.
"""
import copy
import random

HIDE_CANDIDATES = (1, 2, 3)          # parked_vehicles 순번(0 부터): P2, P3, P4
CAR_LENGTH_M = 4.9                   # tesla model3 / audi etron 약 4.7~4.9 m
BUMPER_CLEAR_M = 1.0
PROFILES = {
    'latest': dict(ranges=dict(trigger_gap_m=(7.0, 8.5), speed_m_s=(3.2, 3.8), turn_y=(-2.4, -1.5), look_s=(0.3, 0.6)),
                   return_speed_m_s=2.0, skip_gap_m=5.0),
    'v29': dict(ranges=dict(trigger_gap_m=(12.5, 16.0), speed_m_s=(1.6, 2.4), turn_y=(-2.4, -1.5), look_s=(0.3, 1.0)),
                return_speed_m_s=None, skip_gap_m=8.0),
}
RANGES = PROFILES['v29']['ranges']   # 이전 이름 호환


def new_rng(seed):
    return random.Random(seed)


def sample(cfg, rng, profile='v29'):
    pv = cfg['parked_vehicles']
    idx = rng.choice([i for i in HIDE_CANDIDATES if i + 1 < len(pv)])
    gap = (pv[idx + 1]['s'] - pv[idx]['s']) - CAR_LENGTH_M                # 앞차 앞범퍼 ~ 다음 차 뒤범퍼
    half = CAR_LENGTH_M / 2
    lo, hi = half + BUMPER_CLEAR_M, half + gap - BUMPER_CLEAR_M
    spec = dict(parked_index=idx, hide_car='P%d' % (idx + 1), front_offset_m=round(rng.uniform(lo, hi), 2), gap_between_cars_m=round(gap, 2))
    prof = PROFILES[profile]
    for k, (a, b) in prof['ranges'].items():
        spec[k] = round(rng.uniform(a, b), 2)
    spec.update(profile=profile, return_speed_m_s=prof['return_speed_m_s'] or spec['speed_m_s'], skip_gap_m=prof['skip_gap_m'])
    return spec


def apply(cfg, spec, seed):
    """설정을 복사해 어린이 값만 바꾼다. 원래 설정 파일은 그대로."""
    out = copy.deepcopy(cfg)
    w = dict(out['walker'])
    w.update(parked_index=spec['parked_index'], front_offset_m=spec['front_offset_m'], trigger_gap_m=spec['trigger_gap_m'],
             speed_m_s=spec['speed_m_s'], return_speed_m_s=spec.get('return_speed_m_s', spec['speed_m_s']), turn_y=spec['turn_y'], look_s=spec['look_s'],
             skip_gap_m=spec.get('skip_gap_m', 8.0))
    out['walker'] = w
    out['walker_random'] = dict(spec, seed=seed)
    return out


def describe(spec):
    return '어린이(%s): %s 뒤(앞범퍼에서 %.1f m) · A 가 %.1f m 앞에 오면 출발 · %.1f m/s · 차로 안 y %.2f까지 · %.1f 초 봄' % (
        spec.get('profile', 'v29'), spec['hide_car'], spec['front_offset_m'] - CAR_LENGTH_M / 2, spec['trigger_gap_m'], spec['speed_m_s'], spec['turn_y'], spec['look_s'])


def add_args(ap):
    ap.add_argument('--random-child', action='store_true', help='서쪽 도로 갓길 정차 차량 뒤 어린이 위치·시점·속도를 무작위로')
    ap.add_argument('--child-seed', type=int, default=None, help='같은 시드 = 같은 어린이 조건 (없으면 시각으로 정함)')
    ap.add_argument('--child-profile', choices=sorted(PROFILES), default='latest', help='latest: 팀 최신(약 7~8.5 m 앞, 3.2~3.8 m/s 뛰어나옴) / v29: 이전(12.5~16 m, 1.6~2.4 m/s)')


def maybe_apply(cfg, args, fallback_seed=None):
    """실행 스크립트 공용: --random-child 면 어린이 조건을 뽑아 적용하고 설명을 출력."""
    if not getattr(args, 'random_child', False) or not cfg.get('walker', {}).get('enabled'):
        return cfg
    import time
    seed = args.child_seed if args.child_seed is not None else (fallback_seed if fallback_seed is not None else int(time.time()) % 100000)
    spec = sample(cfg, new_rng(seed), getattr(args, 'child_profile', 'latest'))
    print('== 어린이 시드 %d: %s' % (seed, describe(spec)), flush=True)
    return apply(cfg, spec, seed)
