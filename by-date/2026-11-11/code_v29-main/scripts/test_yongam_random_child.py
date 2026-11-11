"""CARLA 없이: 무작위 어린이(yongam_random_child) 조건 검사."""
import argparse
import json
from pathlib import Path

import yongam_random_child as rc


def main():
    cfg = json.loads((Path(__file__).resolve().parents[1] / 'configs/yongam/complete-signal-v29.json').read_text())
    pv = cfg['parked_vehicles']
    # 1) 같은 시드 = 같은 조건, 다른 시드에서 숨는 차량이 P2·P3·P4 로 고루 나옴
    assert rc.sample(cfg, rc.new_rng(3)) == rc.sample(cfg, rc.new_rng(3))      # 기본 인자 = v29 묶음 (이전 호출 호환)
    specs = [rc.sample(cfg, rc.new_rng(s)) for s in range(300)]
    assert {s['hide_car'] for s in specs} == {'P2', 'P3', 'P4'}
    for s in specs:
        i = s['parked_index']
        front_bumper = pv[i]['s'] + rc.CAR_LENGTH_M / 2            # 도로 s 기준(서쪽이 +)
        next_rear = pv[i + 1]['s'] - rc.CAR_LENGTH_M / 2
        child_s = pv[i]['s'] + s['front_offset_m']
        # 2) 어린이는 두 정차 차량 사이 틈 안, 양쪽 범퍼에서 1 m 이상
        assert front_bumper + rc.BUMPER_CLEAR_M - 1e-6 <= child_s <= next_rear - rc.BUMPER_CLEAR_M + 1e-6, s
        for k, (lo, hi) in rc.PROFILES['v29']['ranges'].items():
            assert lo <= s[k] <= hi, (k, s)
        # 차로(y −3.3~0) 안까지 들어오고, 차로 밖으로 넘어가지 않음
        assert -3.3 < s['turn_y'] < 0
    # 3) 설정 적용: 어린이 값만 바뀌고 원래 설정은 그대로, v29 기본은 trigger_gap_m 이 없어 기존 출발 조건 유지
    spec = specs[0]
    used = rc.apply(cfg, spec, 0)
    assert 'trigger_gap_m' not in cfg['walker'] and cfg['walker']['parked_index'] == 3
    assert used['walker']['parked_index'] == spec['parked_index'] and used['walker']['trigger_gap_m'] == spec['trigger_gap_m']
    assert used['walker']['model'] == cfg['walker']['model'] and used['walker']['start_y'] == cfg['walker']['start_y']
    assert {k: v for k, v in used.items() if k not in ('walker', 'walker_random')} == {k: v for k, v in cfg.items() if k != 'walker'}
    # 4) 실행 스크립트 공용 옵션
    ap = argparse.ArgumentParser()
    rc.add_args(ap)
    args = ap.parse_args(['--random-child', '--child-seed', '9'])
    a = rc.maybe_apply(cfg, args)
    b = rc.maybe_apply(cfg, args)
    assert a == b and a['walker_random']['seed'] == 9
    assert rc.maybe_apply(cfg, ap.parse_args([])) is cfg                # 옵션 없으면 그대로
    # 5) 최신 묶음(기본): 팀 최신값(약 7.4 m·3.5 m/s)이 범위 안, 돌아갈 때 2.0 m/s, 출발 생략 기준 5 m
    late = [rc.sample(cfg, rc.new_rng(s), 'latest') for s in range(300)]
    for s in late:
        assert 7.0 <= s['trigger_gap_m'] <= 8.5 and 3.2 <= s['speed_m_s'] <= 3.8 and s['return_speed_m_s'] == 2.0 and s['skip_gap_m'] == 5.0, s
    lo, hi = rc.PROFILES['latest']['ranges']['trigger_gap_m'];assert lo <= 7.4 <= hi
    lo, hi = rc.PROFILES['latest']['ranges']['speed_m_s'];assert lo <= 3.5 <= hi
    used2 = rc.apply(cfg, late[0], 0);assert used2['walker']['skip_gap_m'] == 5.0 and used2['walker']['return_speed_m_s'] == 2.0
    assert ap.parse_args(['--random-child']).child_profile == 'latest'
    assert rc.maybe_apply(cfg, ap.parse_args(['--random-child', '--child-seed', '9', '--child-profile', 'v29']))['walker_random']['profile'] == 'v29'
    counts = {c: sum(s['hide_car'] == c for s in specs) for c in ('P2', 'P3', 'P4')}
    print('무작위 어린이 검사 통과(최신·v29 묶음): 300 시드 숨는 차량 %s, 모두 차 사이 틈 안·범퍼 1 m 이상, 원래 설정 보존' % counts)


if __name__ == '__main__':
    main()
