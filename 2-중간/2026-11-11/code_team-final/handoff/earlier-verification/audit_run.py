"""주행 저장기록 감사. actor 정보는 사후 평가에만 사용하며 주행을 제어하지 않음."""
from pathlib import Path
import csv,json,sys,hashlib
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts'))
from yongam_random_motorcycle import measure

def audit(path):
 s=json.loads((path/'summary.json').read_text());cfg=s['scenario_config'];allrows=list(csv.DictReader((path/'vehicles.csv').open()));a=[r for r in allrows if r['vehicle']=='A'];events=s.get('events',[])
 mode='flow' if cfg.get('flow_turn') else 'quick' if cfg.get('entry_quick_pass') else 'v29'
 turning=[r for r in a if float(r['x'])>-8 and r.get('A_released')=='True']
 intervention=[r for r in turning if '라이다' in r.get('state','') and float(r['target_speed_m_s'])<3.99]
 low=[r for r in turning if r.get('turn_guard_stop')=='True' and float(r['speed_m_s'])<.1]
 zero=[r for r in turning if r.get('turn_guard_stop')=='True' and float(r['target_speed_m_s'])==0]
 mi=measure(path/'vehicles.csv')
 plan=s.get('M_random_runtime')
 run=dict(run=path.name,mode=mode,status=s.get('status'),motion_completed=s.get('motion_completed',False),errors=s.get('errors'),collisions=s.get('collisions'),
 sim_main_s=s.get('sim_s'),sim_whole_s=s.get('whole_sim_s'),wall_main_s=s.get('wall_s'),
 minimum_evaluation_body_gap_m=s.get('min_body_gap_m'),gap_definition='CARLA extent와 location 기반 XY 차체 사각형 사이 거리. 고정 A/W 사각형 단독 보행자 시험과 별도',
 max_rear_path_error_m=s.get('max_rear_error_m'),entry=s.get('entry_guard'),turn=s.get('turn_guard'),flow=s.get('flow_turn'),
 first_turn_zero_target_s=float(zero[0]['sim_s']) if zero else None,first_actual_turn_stop_s=float(low[0]['sim_s']) if low else None,
 flow_full_stop_field_definition='input turn_full_stop_at is zero target command, not measured stopped speed; use first_actual_turn_stop_s',
 motorcycle=mi,M_random=cfg.get('M_random'),M_plan=plan,M_blocked_since_s=s.get('M_random_blocked_s'),
 cleanup=s.get('cleanup'),settings_restored=s.get('settings_before')==s.get('settings_after'),actors_restored=s.get('actor_ids_before')==s.get('actor_ids_after'),
 snapshots=s.get('source_sha256'),config_sha256=s.get('config_sha256'),events=events)
 # 후보-시험 오토바이 대응은 실제 프레임과 actor 위치를 사후에만 대조한다.
 mrows={int(r['frame']):r for r in allrows if r['vehicle']=='M'}
 samples=matched=ghost=0
 cap_values=set();seen_modes=set()
 log=path/'telemetry.jsonl'
 if log.exists():
  for line in log.open():
   d=json.loads(line);risk=d.get('decision',{})
   if risk.get('kind')!='turn' or not risk.get('active'):continue
   samples+=1;seen_modes.add(risk.get('mode','stop'))
   if risk.get('speed_cap_m_s') is not None:cap_values.add(risk['speed_cap_m_s'])
   ghost+=('기억 위치' in d.get('reason',''))
   mr=mrows.get(d.get('frame'))
   if mr:
    import math
    if any(t['id'] in risk.get('ids',[]) and math.hypot((t['lo'][0]+t['hi'][0])/2-float(mr['x']),(t['lo'][1]+t['hi'][1])/2-float(mr['y']))<3. for t in d.get('tracks',[])):matched+=1
 run['evaluation_only_M_candidate_matches']=dict(active_samples=samples,center_within_3m_samples=matched,remembered_position_reason_samples=ghost,observed_modes=sorted(seen_modes),configured_tracking_caps_m_s=sorted(cap_values),definition='같은 frame의 실제 M 위치와 위험 후보 중심의 거리<3m. 후보 종류 인식 결과가 아니며 기억 번호 승계의 작동 여부는 이 지표만으로 확정하지 않음')
 run['motorcycle_raw_peak_km_h']=max((float(r['speed_m_s'])*3.6 for r in allrows if r['vehicle']=='M'),default=None)
 preentry=[r for r in a if '진입 전 후방' in r.get('sensor_reason','')]
 preentry_stopped=[r for r in preentry if float(r['speed_m_s'])<.1]
 run['preentry_yield']=dict(enabled=bool(cfg.get('flow_turn',{}).get('turn_preentry_rear_yield')),command_samples=len(preentry),actual_stop_pose=None if not preentry_stopped else {k:float(preentry_stopped[0][k]) for k in ['sim_s','x','y','yaw','speed_m_s']})
 # 초입 횡단보도 구간과 위험 정지 위치의 XY 겹침을 별도 점검. 법적 판단이 아님.
 import xml.etree.ElementTree as ET
 from yongam_routes import rectangle
 from t_junction_fixture import polygon_distance
 xml=ET.fromstring((ROOT/cfg['map_file']).read_text());road=xml.find("road[@id='1']");geo=road.find('planView/geometry');cw=road.find("objects/object[@type='crosswalk']")
 near=-float(geo.get('y'))+float(cw.get('s'))+float(cw.get('width'))/2
 far=near-float(cw.get('width'));center=float(geo.get('x'));half=float(cw.get('length'))/2
 strip=[(center-half,far),(center+half,far),(center+half,near),(center-half,near)]
 overlaps=[]
 for row in turning:
  if float(row['speed_m_s'])>=.1 or row.get('turn_guard_stop')!='True':continue
  pose={k:float(row[k]) for k in ['x','y','yaw']}
  if polygon_distance(rectangle(pose,(2.4,1.082)),strip)<1e-8:overlaps.append(row)
 run['approach_crosswalk_stationary_overlap']=dict(samples=len(overlaps),first_s=float(overlaps[0]['sim_s']) if overlaps else None,definition='초입 road1 횡단보도 XY 사각형과 A 평가 차체 사각형의 위험정지 중 겹침. 진입허가 이전 정지선 검사와 별도이며 법적 위반 판정은 아님')
 run['M_target_cruise_m_s']=cfg['vehicles']['M']['cruise_m_s']
 run['cleanup_confirmed']=bool(s.get('cleanup')) and all(v.get('cleanup_status')=='성공' for v in s['cleanup'].values())
 run['independent_motion_safety_passed']=bool(s.get('motion_completed')) and not s.get('errors') and not s.get('collisions') and run['cleanup_confirmed'] and run['settings_restored'] and run['actors_restored'] and s.get('min_body_gap_m',0)>=.5
 intro=s.get('intro',{})
 # Existing results label whole scenario time via intro elapsed + north transition + main; raw fields retained to avoid ambiguous sums.
 run['summary_timing_fields']={k:v for k,v in s.items() if ('sim' in k or 'intro' in k or 'whole' in k) and not isinstance(v,(dict,list))}
 (path/'handoff-audit.json').write_text(json.dumps(run,ensure_ascii=False,indent=2)+'\n')
 print(json.dumps({k:run[k] for k in ['run','mode','status','motion_completed','minimum_evaluation_body_gap_m','first_actual_turn_stop_s']},ensure_ascii=False));return run
if __name__=='__main__':audit(Path(sys.argv[1]))
