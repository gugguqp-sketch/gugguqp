"""저장된 측정으로 실제 제동·원래 보도 복귀·재출발과 기존 M/B 대응 확인."""
import argparse
import contextlib
import csv
import io
import json
from pathlib import Path
from verify_yongam_motorcycle import verify as verify_motorcycle


def verify(out):
    with contextlib.redirect_stdout(io.StringIO()):
        verify_motorcycle(out)
    base=json.loads((out/'verified-metrics.json').read_text())
    s=json.loads((out/'summary.json').read_text())
    rows=[r for r in csv.DictReader((out/'vehicles.csv').open()) if r['vehicle']=='A']
    ev=json.loads((out/'evaluation-visibility.json').read_text())
    enabled=s['scenario_config']['walker']['enabled']
    g=s['crossing_guard'];start=g['stop_at'];resume=g['resume_at']
    stopping=[r for r in rows if start is not None and resume is not None and start<=float(r['sim_s'])<resume]
    stopped=next((r for r in stopping if float(r['speed_m_s'])<.1),None)
    arrival=next((r for r in rows if r['W_phase']=='DONE'),None)
    launch=s['W_trial']['start_at']
    pre=[r for r in rows if launch is not None and launch-1<=float(r['sim_s'])<launch]
    after=[r for r in rows if resume is not None and float(r['sim_s'])>resume+1 and r['state']=='주행']
    m=dict(trial=out.name,status=s['status'],A_speed_before_emergence_km_h=max((float(r['speed_m_s'])*3.6 for r in pre),default=None),
           W_stop_command_s=start,A_actual_stop_s=None if stopped is None else float(stopped['sim_s']),
           A_stop_distance_m=None if stopped is None or not stopping else abs(float(stopped['x'])-float(stopping[0]['x'])),
           W_original_sidewalk_arrival_s=None if arrival is None else float(arrival['sim_s']),A_resume_s=resume,
           A_recovered_speed_km_h=max((float(r['speed_m_s'])*3.6 for r in after),default=None),
           W_max_y=max((r['W_pose']['y'] for r in ev),default=None),W_final_pose=s['W_trial']['final_pose'],
           min_A_child_body_gap_m=s['min_A_child_gap_m'],vehicle_or_other_collisions=len(s['collisions']),
           known_walking_ramp_contact_events=len(s['support_contacts']),visibility=s.get('W_visibility'),
           previous_M_B_criteria=base['criteria'],sim_s=s.get('sim_s'),wall_s=s.get('wall_s'))
    m['criteria']=dict(previous_M_B_preserved=base['all_criteria_passed'])
    if enabled:
        m['criteria'].update(hidden_before_emergence=s.get('W_visibility',{}).get('hidden_max_returns')==0,
            actual_emergency_stop=stopped is not None and any(float(r['brake'])>=.99 for r in stopping),
            no_centerline_crossing=m['W_max_y'] is not None and m['W_max_y']<0,
            physically_back_on_original_sidewalk=s['W_trial']['finished'] and m['W_final_pose']['y']<=s['scenario_config']['walker'].get('return_y',-7.2) and m['W_final_pose']['z']>.68,
            sensor_observed_return=g['retreat_observed'] and g['return_observed'],
            resume_after_return=arrival is not None and resume is not None and resume>=float(arrival['sim_s']),
            actual_reacceleration=m['A_recovered_speed_km_h'] is not None and m['A_recovered_speed_km_h']>10,
            measured_child_clearance=m['min_A_child_body_gap_m'] is not None and m['min_A_child_body_gap_m']>=.3)
        if s['scenario_config']['walker'].get('mode')=='cross':
            # 선택 무단횡단: 원래 보도 복귀 대신 반대편 보도 도착과 맞은편 차로 건너감 관측으로 판정
            wc=s['scenario_config']['walker'];c=m['criteria']
            for key in ('no_centerline_crossing','physically_back_on_original_sidewalk','sensor_observed_return','resume_after_return'):c.pop(key)
            crossed=next((r['sim_s'] for r in ev if r['W_pose']['y']>=0),None)
            m.update(W_centerline_cross_eval_s=crossed,W_opposite_sidewalk_arrival_s=m.pop('W_original_sidewalk_arrival_s'))
            c.update(crossed_to_opposite_sidewalk=s['W_trial']['finished'] and m['W_final_pose']['y']>=wc.get('cross_y',7.2)-.3 and m['W_final_pose']['z']>.68,
                sensor_observed_crossing=bool(g.get('crossed_observed')) and g['return_observed'],
                resume_after_child_left_lane=crossed is not None and resume is not None and resume>=crossed)
            if wc.get('freeze_s',0)>0:   # 선택: 차 앞에서 당황해 멈춤이 실제로 일어났고 그동안 A 는 서 있었는지
                fz=s['W_trial'].get('freeze_at');m.update(W_freeze_at_s=fz,W_freeze_s=wc['freeze_s'])
                c['child_froze_in_lane']=fz is not None and start is not None and resume is not None and start<=fz and fz+wc['freeze_s']<=resume
    else:
        m['criteria']['no_false_pedestrian_stop']=start is None and resume is None
    m['all_criteria_passed']=all(m['criteria'].values())
    (out/'verified-retreat.json').write_text(json.dumps(m,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(m,ensure_ascii=False,indent=2))
    return 0 if m['all_criteria_passed'] else 1


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path)
    raise SystemExit(verify(p.parse_args().output))
