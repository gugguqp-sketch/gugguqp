"""기존 위험 대응·전체 완주 기준과 실제 후진/차량 사이 정차를 함께 판정."""
import argparse
import csv
import json
import math
from pathlib import Path
import carla
from verify_yongam_complete import verify as complete_verify
from yongam_parallel import Frame
from yongam_routes import rectangle
from t_junction_fixture import polygon_distance

ROOT=Path(__file__).resolve().parents[1]


def verify(out):
    complete_verify(out);s=json.loads((out/'summary.json').read_text());base=json.loads((out/'verified-complete.json').read_text());rows=list(csv.DictReader((out/'parallel-trace.csv').open()))
    parking=s.get('parking',{});cfg=s['scenario_config'];m=carla.Map('verify-parallel',(ROOT/cfg['map_file']).read_text());f=Frame(m,cfg['parallel_parking']['origin_s'])
    final=parking.get('pose');between=False;final_gaps={}
    if final:
        a=rectangle(final,(2.4,1.082));amin,amax=min(f.local(x,y)[0] for x,y in a),max(f.local(x,y)[0] for x,y in a)
        front=rectangle(s['parked_initial']['PF'],(2.4,1.082));rear=rectangle(s['parked_initial']['PR'],(2.4,1.082))
        between=amax<min(f.local(x,y)[0] for x,y in front) and amin>max(f.local(x,y)[0] for x,y in rear)
        final_gaps=dict(front_m=polygon_distance(a,front),rear_m=polygon_distance(a,rear))
    reverse_dist=0.;forward_dist=0.
    for a,b in zip(rows,rows[1:]):
        dx,dy=float(b['x'])-float(a['x']),float(b['y'])-float(a['y']);angle=math.radians(float(a['yaw']))
        if dx*math.cos(angle)+dy*math.sin(angle)<0:reverse_dist+=math.hypot(dx,dy)
        else:forward_dist+=math.hypot(dx,dy)
    criteria=dict(prior_complete=base['all_criteria_passed'],parallel_completed=parking.get('completed',False),
        same_A=bool(rows) and all(int(r['actor_id'])==s['intro']['actor_id'] for r in rows),
        actual_reverse=reverse_dist>5.,between_two_parked=between,
        minimum_clearance=bool(rows) and min(float(r['minimum_gap_m']) for r in rows)>=.5,
        fresh_lidar=bool(rows) and max(float(r['sensor_age_s']) for r in rows)<=.3,
        parallel_heading=abs(parking.get('final_local',{}).get('heading_error_deg',999))<=3.,
        handbrake=parking.get('hand_brake_confirmed',False) and parking.get('final_hold_s',0)>=2.)
    if cfg['parallel_parking'].get('entry_mode')=='forward_adjust':
        criteria['actual_reverse']=.4<reverse_dist<3.
        criteria['forward_entry']=forward_dist>7. and bool(rows) and rows[0]['reverse']=='False'
        criteria['two_extra_parked_cars']=all(n in s['parked_initial'] for n in ('PR2','PR3'))
    if 'parking-v3' in cfg['map_file']:criteria['steeper_downhill']=base['measured_drop_m']>2.7
    north_samples=0;north_wrong=0
    if cfg.get('M_return'):
        for row in csv.DictReader((out/'vehicles.csv').open()):
            if row['vehicle']!='M':continue
            for x,y in rectangle({k:float(row[k]) for k in ('x','y','yaw')},(1.1,.38)):
                if y>=-15:continue
                w=m.get_waypoint(carla.Location(x=x,y=y),False,carla.LaneType.Driving);north_samples+=1
                if w is None or (w.road_id,w.lane_id)!=(3,-1):north_wrong+=1
        criteria['M_correct_north_lane']=north_samples>100 and north_wrong==0
    result=dict(criteria=criteria,all_criteria_passed=all(criteria.values()),actual_reverse_distance_m=reverse_dist,
        M_north_samples=north_samples,M_wrong_north_samples=north_wrong,actual_forward_distance_m=forward_dist,final_gaps=final_gaps,whole_sim_s=s.get('whole_sim_s'),turn_guard=s['turn_guard'],min_parallel_gap_m=min((float(r['minimum_gap_m']) for r in rows),default=None))
    (out/'verified-parallel.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');print(json.dumps(result,ensure_ascii=False,indent=2));return int(not result['all_criteria_passed'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path);raise SystemExit(verify(p.parse_args().output))
