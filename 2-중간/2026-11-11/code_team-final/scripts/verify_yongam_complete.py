"""동일 A의 출발·기존 센서 대응·실제 하강·주차 완료를 저장 측정으로 검증."""
import argparse
import contextlib
import csv
import io
import json
import math
from pathlib import Path
import carla
from yongam_parking import ParkingSurface
from yongam_routes import rectangle
from verify_yongam_retreat import verify as verify_retreat

ROOT=Path(__file__).resolve().parents[1]


def verify(out):
    with contextlib.redirect_stdout(io.StringIO()):verify_retreat(out)
    prior=json.loads((out/'verified-retreat.json').read_text());s=json.loads((out/'summary.json').read_text())
    all_rows=list(csv.DictReader((out/'vehicles.csv').open()));rows=[r for r in all_rows if r['vehicle']=='A']
    m=carla.Map('verify-parking',(ROOT/s['scenario_config']['map_file']).read_text())
    pre=[r for r in csv.DictReader((out/'intro-vehicles.csv').open()) if r.get('vehicle','A')=='A']
    grade=[r for r in rows if -126<float(r['x'])<-124 and -46<float(r['y'])<-18]
    parking=s.get('parking',{});pose=parking.get('pose');body_inside=False;lane_centre_distance=None
    if pose:
        surface=ParkingSurface(m);o=surface.origin.location
        coords=[(75-(x-o.x)*surface.forward[0]-(y-o.y)*surface.forward[1],1.65+(x-o.x)*surface.right[0]+(y-o.y)*surface.right[1]) for x,y in rectangle(pose,(2.4,1.082))]
        body_inside=all(55<ss<85 and 3.302<t<3.3+surface.width(ss)-.002 for ss,t in coords)
        lane_centre_distance=abs(pose['x']-surface.m.get_waypoint_xodr(8,2,65).transform.location.x)
    end=[r for r in rows if float(r['remaining_m'])<1.5 and float(r['speed_m_s'])<.1]
    hold_s=0. if not end else float(end[-1]['sim_s'])-float(end[0]['sim_s'])
    metrics=dict(trial=out.name,status=s['status'],whole_sim_s=s.get('whole_sim_s'),
        intro_sim_s=s.get('intro',{}).get('sim_s'),same_A_id=parking.get('actor_id')==s.get('intro',{}).get('actor_id'),
        intro_peak_km_h=max((float(r['speed_m_s'])*3.6 for r in pre),default=None),
        downhill_samples=len(grade),downhill_peak_km_h=max((float(r['speed_m_s'])*3.6 for r in grade),default=None),
        downhill_brake_samples=sum(float(r['brake'])>0 for r in grade),
        downhill_limit_applied_samples=sum(float(r['target_speed_m_s'])<=4.5 for r in grade),
        measured_drop_m=None if len(grade)<2 else float(grade[0]['z'])-float(grade[-1]['z']),
        parking_pose=pose,parking_speed_m_s=parking.get('speed_m_s'),stopped_hold_s=hold_s,body_fully_inside_parking=body_inside,
        prior_hazard_criteria=prior['criteria'],known_ramp_support_contacts=len(s.get('support_contacts',[])))
    checked=0;opposing=[]
    for row in all_rows:
        if row['vehicle'] not in ('A','B'):continue
        p={k:float(row[k]) for k in ('x','y','yaw')}
        for x,y in rectangle(p,(2.4,1.082)):
            wp=m.get_waypoint(carla.Location(x=x,y=y,z=float(row['z'])),False,carla.LaneType.Driving|carla.LaneType.Parking)
            if wp is not None and wp.road_id==8 and 5<wp.s<159:
                checked+=1
                if wp.lane_id<0:opposing.append(dict(vehicle=row['vehicle'],sim_s=float(row['sim_s']),x=x,y=y,lane=wp.lane_id))
    metrics.update(outer_road8_body_samples=checked,opposing_lane_samples=len(opposing),opposing_examples=opposing[:5])
    metrics['criteria']=dict(prior_hazards_preserved=prior['all_criteria_passed'],same_A_continuous=metrics['same_A_id'],
        approach_completed=s.get('intro',{}).get('status')=='외곽 출발 완료',
        actual_downhill=metrics['measured_drop_m'] is not None and metrics['measured_drop_m']>.8,
        downhill_speed_bounded=bool(grade) and metrics['downhill_peak_km_h']<=18.,
        downhill_speed_control_active=bool(grade) and metrics['downhill_limit_applied_samples']>=len(grade)*.8,
        parking_body_inside=body_inside,actual_parking_stop=parking.get('speed_m_s',1e9)<.1 and hold_s>=.99,
        clean_restoration=not s['errors'] and not s['collisions'] and all(v.get('cleanup_status')=='성공' for v in s['cleanup'].values()),
        outer_body_not_in_opposing_lane=checked>0 and not opposing)
    if s.get('intro',{}).get('objects_spawned_before_driving'):
        metrics['criteria']['all_vehicles_present_before_departure']=s['intro']['actor_ids_at_start']==s.get('actor_ids_hazard_start')
        metrics['criteria']['parking_brake_held']=parking.get('hand_brake_confirmed',False) and parking.get('final_hold_s',0)>=2.
    if s.get('intro',{}).get('pressure_started_s') is not None:
        peaks=s['intro']['peak_speed_km_h'];gap=s['intro'].get('min_moving_A_M_body_gap_m')
        metrics.update(intro_peak_speeds_km_h=peaks,pressure_started_s=s['intro']['pressure_started_s'],min_moving_A_M_body_gap_m=gap)
        metrics['criteria'].update(faster_initial_A=peaks['A']>25.,M_accelerates_to_catch=peaks['M']>peaks['A']+5.,
            pressure_after_normal_start=s['intro']['pressure_started_s']>4.,close_but_noncontact_intro=gap is not None and .5<=gap<4.)
        if s['scenario_config'].get('short_start'):
            # 시작 위치 단축 조건은 긴 직선에서 최고속도 차를 만드는 종전 조건과 구분한다.
            mr=[r for r in csv.DictReader((out/'intro-vehicles.csv').open()) if r.get('vehicle')=='M']
            burst=[r for r in mr if r.get('burst_acceleration')=='True']
            metrics['criteria']['faster_initial_A']=peaks['A']>15.
            metrics['criteria']['M_accelerates_to_catch']=bool(burst) and max(float(r['speed_m_s']) for r in burst)>1.
            metrics['intro_criterion_scope']='짧은 출발: A15km/h 초과/실제 M 가속·근접 추종. 종전 긴 직선 최고속 차 비교와 별도.'
    if s['scenario_config'].get('rolling_handoff'):
        metrics['criteria']['no_artificial_handoff_stop']=s['intro'].get('handoff_speeds_m_s',{}).get('A',0)>1. and bool(rows) and float(rows[0]['speed_m_s'])>1.
    if s['scenario_config'].get('continuous_parking_entry'):
        limit=s['scenario_config']['outer_speed']['downhill_m_s']
        metrics['downhill_limit_applied_samples']=sum(float(r['target_speed_m_s'])<=limit for r in grade)
        metrics['final_parking_hold_s']=parking.get('final_hold_s',0)
        metrics['criteria']['downhill_speed_bounded']=bool(grade) and metrics['downhill_peak_km_h']<=limit*3.6+1.5
        metrics['criteria']['downhill_speed_control_active']=bool(grade) and sum(float(r['target_speed_m_s'])<=limit for r in grade)>=len(grade)*.8
        metrics['criteria']['actual_parking_stop']=parking.get('speed_m_s',1e9)<.1 and parking.get('hand_brake_confirmed',False) and parking.get('final_hold_s',0)>=2.
        approach=list(csv.DictReader((out/'parallel-trace.csv').open()))
        metrics['criteria']['moving_parking_entry']=bool(approach) and float(approach[0]['speed_m_s'])>.15 and float(rows[-1]['speed_m_s'])>.15
        metrics['downhill_target_limit_m_s']=limit
    metrics['all_criteria_passed']=all(metrics['criteria'].values())
    (out/'verified-complete.json').write_text(json.dumps(metrics,ensure_ascii=False,indent=2)+'\n');print(json.dumps(metrics,ensure_ascii=False,indent=2))
    return int(not metrics['all_criteria_passed'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path);raise SystemExit(verify(p.parse_args().output))
