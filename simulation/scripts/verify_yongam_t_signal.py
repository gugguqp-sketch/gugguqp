"""실제 신호 상태·차체 정지선 간격·정지/재출발과 기존 전체 시연을 검증."""
import argparse
import contextlib
import csv
import io
import json
from pathlib import Path
from verify_yongam_parallel import verify as verify_parallel


def verify(out):
    with contextlib.redirect_stdout(io.StringIO()):verify_parallel(out)
    base=json.loads((out/'verified-parallel.json').read_text())
    summary=json.loads((out/'summary.json').read_text())
    data=json.loads((out/'t-signal-observations.json').read_text())
    rows=data['rows'];events=data['events']
    red=[r for r in rows if r['applies'] and r['light']!='Green']
    stops=[r for r in red if r['vehicle']=='A' and r['speed_m_s']<.1 and 0<r['front_gap_m']<18]
    hold=0. if not stops else stops[-1]['sim_s']-stops[0]['sim_s']
    green=[e for e in events if e['stage']=='EGO_GREEN']
    after=[] if not green else [r for r in rows if r['vehicle']=='A' and r['sim_s']>green[0]['sim_s'] and r['light']=='Green']
    criteria=dict(previous_full_scenario_passed=base['all_criteria_passed'],
        native_three_lights=set(data['actor_ids'])=={'91001','91002','91003'},
        expected_phase_order=[e['stage'] for e in events]==['CROSS_GREEN','CROSS_YELLOW','ALL_RED','EGO_GREEN'],
        no_red_stop_line_violation=bool(red) and all(r['front_gap_m']>=-.05 for r in red),
        actual_A_stop_on_red=hold>=1.9,
        actual_A_departure_on_green=any(r['speed_m_s']>1. and r['front_gap_m']<0 for r in after),
        cross_yellow_clearance=len(events)==4 and events[2]['sim_s']-events[1]['sim_s']>=1.99,
        all_red_clearance=len(events)==4 and events[3]['sim_s']-events[2]['sim_s']>=.99,
        green_does_not_override_hazard_braking=all(r['target_m_s']<=r['input_target_m_s']+1e-8 for r in rows),
        physical_trial_completed=summary.get('motion_completed',False) and not summary['errors'] and not summary['collisions'])
    if summary['scenario_config'].get('t_lane_scenario'):
        # 새 시나리오: B 좌회전 적색 대기, A 적색 일시정지/관측 확인 뒤 우회전.
        # 종전 A 녹색 출발 검사는 종전 설정에서 그대로 유지한다.
        before=[r for r in red if r['vehicle']=='B' or not r.get('right_allowed',False)]
        a_stops=[r for r in red if r['vehicle']=='A' and r['speed_m_s']<.1 and 0<r['front_gap_m']<4]
        b_stops=[r for r in red if r['vehicle']=='B' and r['speed_m_s']<.1 and 0<r['front_gap_m']<4]
        a_cross=[r for r in rows if r['vehicle']=='A' and r['applies'] and r['front_gap_m']<0 and r['light']=='Red']
        b_cross=[r for r in rows if r['vehicle']=='B' and r['applies'] and r['front_gap_m']<0]
        trace=list(csv.DictReader((out/'vehicles.csv').open()))
        b_wait=0. if not b_stops else b_stops[-1]['sim_s']-b_stops[0]['sim_s']
        a_hold=0. if not a_stops else a_stops[-1]['sim_s']-a_stops[0]['sim_s']
        criteria.pop('actual_A_stop_on_red');criteria.pop('actual_A_departure_on_green')
        criteria.update(no_red_stop_line_violation=bool(before) and all(r['front_gap_m']>=-.05 for r in before),
            A_actual_red_stop=a_hold>=.99,
            A_red_right_only_after_clear=bool(a_cross) and all(r.get('right_allowed') and r.get('right_clear') and r.get('right_stopped_at') is not None for r in a_cross),
            A_in_outer_right_lane_before_turn=bool(a_cross) and all(abs(r['y']+4.95)<.5 for r in a_cross),
            B_waits_for_left_signal=b_wait>=5.9,
            B_crosses_only_on_green=bool(b_cross) and all(r['light']=='Green' for r in b_cross),
            A_uses_outer_right_connector=any(r['vehicle']=='A' and float(r['x'])<-116 and -14<float(r['y'])<-5 for r in trace),
            B_actual_left_turn=any(r['vehicle']=='B' and float(r['y'])>20 and float(r['x'])<-115 for r in trace))
        if summary['scenario_config']['t_signal'].get('right_green_signal'):
            criteria.pop('native_three_lights')
            criteria.pop('A_actual_red_stop');criteria.pop('A_red_right_only_after_clear');criteria.pop('A_in_outer_right_lane_before_turn')
            green_right=[r for r in rows if r['vehicle']=='A' and r['applies'] and r['front_gap_m']<0]
            moving=[r for r in trace if r['vehicle']=='A' and -116<float(r['x'])<-92 and -6<float(r['y'])<-.5]
            criteria.update(native_separate_left_right_lights=set(data['actor_ids'])=={'91001','91002','91003','91004'},
                A_right_on_green_arrow=bool(green_right) and all(r['light']=='Green' and r.get('right_allowed') and r.get('right_clear') for r in green_right),
                A_right_from_outer_lane=bool(green_right) and all(abs(r['y']+4.95)<.5 for r in green_right),
                A_no_staged_stop_before_right=bool(moving) and min(float(r['speed_m_s']) for r in moving)>.5)
        if summary['scenario_config']['t_signal'].get('right_uncontrolled'):
            criteria.pop('A_actual_red_stop');criteria.pop('A_red_right_only_after_clear');criteria.pop('A_in_outer_right_lane_before_turn')
            right_cross=[r for r in rows if r['vehicle']=='A' and r['applies'] and r['front_gap_m']<0]
            moving=[r for r in trace if r['vehicle']=='A' and -116<float(r['x'])<-92 and -6<float(r['y'])<-.5]
            criteria.update(A_right_is_uncontrolled_and_observed_clear=bool(right_cross) and all(r['light']=='Uncontrolled' and r.get('right_clear') and r.get('right_allowed') for r in right_cross),
                A_right_from_outer_lane=bool(right_cross) and all(abs(r['y']+4.95)<.5 for r in right_cross),
                A_no_staged_stop_before_right=bool(moving) and min(float(r['speed_m_s']) for r in moving)>.5,
                all_three_native_lights_bound=all(v['source']=='native_opendrive_id' for v in data.get('signal_binding',{}).values()))
        hold=a_hold
    motorcycle={}
    if 'post_pass_shift_m_s' in summary['scenario_config']['vehicles']['M']:
        accelerated=[e for e in summary['events'] if e['event']=='M 자율차 완전 통과 후 가속']
        trace=[r for r in csv.DictReader((out/'vehicles.csv').open()) if r['vehicle']=='M']
        returned=[r for r in trace if accelerated and float(r['sim_s'])>accelerated[0]['sim_s'] and -11.6<float(r['y'])<4.]
        straight=[r for r in trace if -32<float(r['y'])<-15]
        motorcycle=dict(return_peak_km_h=max((float(r['speed_m_s'])*3.6 for r in returned),default=0),
            north_peak_km_h=max((float(r['speed_m_s'])*3.6 for r in straight),default=0),
            acceleration_events=accelerated)
        # 북쪽 직선은 시험 경로 종점 제동도 포함하므로 목표 최고속도 도달을 요구하지 않는다.
        # 실제 속도는 기록하고, 사용자가 지적한 복귀 구간의 가속과 기존 차로/충돌 검사를 판정한다.
        criteria.update(M_accelerates_only_after_clearance=len(accelerated)==1 and accelerated[0]['clearance_m']>2.,
            M_return_is_faster=motorcycle['return_peak_km_h']>6.5*3.6)
    result=dict(all_criteria_passed=all(criteria.values()),criteria=criteria,M_post_pass=motorcycle,A_red_stopped_s=hold,
        minimum_red_front_gap_m=min((r['front_gap_m'] for r in red),default=None),events=events,
        whole_sim_s=summary.get('whole_sim_s'),source=data['source'])
    (out/'verified-t-signal.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(result,ensure_ascii=False,indent=2));return int(not result['all_criteria_passed'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path)
    raise SystemExit(verify(p.parse_args().output))
