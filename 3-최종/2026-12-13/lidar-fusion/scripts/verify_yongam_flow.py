"""기존 전체 시연 + 보도 복귀 뒤 재가속 + B의 주차 중 연속 주행 검사."""
import argparse
import contextlib
import csv
import io
import json
from pathlib import Path
import carla
from verify_yongam_entry_arrival import verify as verify_entry
from yongam_routes import rectangle

ROOT=Path(__file__).resolve().parents[1]


def adapt_walker_criteria(criteria,summary,own):
    criteria=dict(criteria);not_applicable={}
    if not summary['scenario_config'].get('walker',{}).get('enabled',True):
        for key in ('return_confirmed_before_release','faster_relaunch'):
            criteria.pop(key,None);not_applicable[key]='보행자 비출현 조건에는 보도 복귀/재출발 사건이 없음'
        guard=summary['crossing_guard']
        criteria['no_crossing_stop_when_walker_disabled']=guard['stop_at'] is None and guard['resume_at'] is None and all(r.get('W_guard_stop')!='True' for r in own)
    return criteria,not_applicable


def verify(out):
    with contextlib.redirect_stdout(io.StringIO()):verify_entry(out)
    base=json.loads((out/'verified-entry-arrival.json').read_text());summary=json.loads((out/'summary.json').read_text())
    rows=list(csv.DictReader((out/'vehicles.csv').open()));own=[r for r in rows if r['vehicle']=='A']
    resume=summary['crossing_guard']['resume_at']
    confirmed=next((float(r['sim_s']) for r in own if r['W_return_observed']=='True'),None)
    after=[r for r in own if resume is not None and float(r['sim_s'])>=resume]
    one=None if not after else min(after,key=lambda r:abs(float(r['sim_s'])-resume-1.))
    two=next((float(r['sim_s'])-resume for r in after if float(r['speed_m_s'])>=2.),None)
    background=list(csv.DictReader((out/'background-B-trace.csv').open())) if (out/'background-B-trace.csv').is_file() else []
    hold=[r for r in background if r['stage']=='final_hold']
    b=[r for r in rows if r['vehicle']=='B']+background
    m=carla.Map('B-flow-check',(ROOT/summary['scenario_config']['map_file']).read_text())
    passed_old_end=False;through=False;north=False;wrong=0;checked=0
    for row in b:
        x,y=float(row['x']),float(row['y']);wp=m.get_waypoint(carla.Location(x=x,y=y),False,carla.LaneType.Driving)
        if wp is not None:
            passed_old_end|=wp.road_id==8 and wp.lane_id==1 and wp.s<25
            through|=wp.road_id==235;north|=wp.road_id==7
        for x,y in rectangle({k:float(row[k]) for k in ('x','y','yaw')},(2.4,1.082)):
            wp=m.get_waypoint(carla.Location(x=x,y=y),False,carla.LaneType.Driving)
            if wp is not None and wp.road_id==7:
                checked+=1;wrong+=wp.lane_id<0
    metrics=dict(return_confirm_to_resume_s=None if confirmed is None or resume is None else resume-confirmed,
        speed_one_s_after_resume_m_s=None if one is None else float(one['speed_m_s']),time_to_two_m_s=two,
        B_background_samples=len(background),B_background_min_speed_m_s=min((float(r['speed_m_s']) for r in background),default=None),
        B_road7_checked_corners=checked,B_road7_wrong_lane_corners=wrong,
        background_minimum_gap_m=summary.get('background_B',{}).get('minimum_vehicle_gap_m'))
    criteria=dict(previous_full_scenario_passed=base['all_criteria_passed'],
        return_confirmed_before_release=metrics['return_confirm_to_resume_s'] is not None and .19<=metrics['return_confirm_to_resume_s']<=.35,
        faster_relaunch=one is not None and float(one['speed_m_s'])>2.5 and two is not None and two<.95,
        B_passes_previous_stop=passed_old_end,
        B_takes_through_connection=through and north,
        B_keeps_driving_while_A_parks=len(background)>100 and all(float(r['speed_m_s'])>1. for r in background),
        B_still_driving_at_final_A_hold=bool(hold) and all(float(r['speed_m_s'])>1. for r in hold),
        B_stays_in_correct_road7_lane=checked>0 and wrong==0)
    if summary['scenario_config'].get('t_lane_scenario'):
        for key in list(criteria):
            if key.startswith('B_'):criteria.pop(key)
        b=[r for r in rows if r['vehicle']=='B']
        lanes=[m.get_waypoint(carla.Location(x=float(r['x']),y=float(r['y'])),False,carla.LaneType.Driving) for r in b]
        criteria.update(B_takes_left_connector=any(w is not None and w.road_id==202 for w in lanes),
            B_leaves_along_south_road=any(w is not None and (w.road_id,w.lane_id)==(5,-1) and w.s>20 for w in lanes))
        metrics['B_mode']='T자 1차로 좌회전 대기 후 도로5로 출발. 이전 직진 연장과 다른 요청 조건.'
    criteria,not_applicable=adapt_walker_criteria(criteria,summary,own)
    result=dict(all_criteria_passed=all(criteria.values()),criteria=criteria,not_applicable=not_applicable,metrics=metrics,
        scope='실측 속도·진행 경로·일반 라이다 복귀 확인 시각을 저장 기록으로 평가. 보행자 정답 정보는 A 제어에 전달하지 않음.')
    (out/'verified-flow.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');print(json.dumps(result,ensure_ascii=False,indent=2))
    return int(not result['all_criteria_passed'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path);raise SystemExit(verify(p.parse_args().output))
