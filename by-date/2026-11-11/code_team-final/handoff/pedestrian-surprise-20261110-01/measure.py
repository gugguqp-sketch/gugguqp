from pathlib import Path
import csv,json,math
ROOT=Path(__file__).resolve().parents[2]

def measure(name):
 p=ROOT/'results'/name;s=json.loads((p/'summary.json').read_text());rows=[r for r in csv.DictReader((p/'vehicles.csv').open()) if r['vehicle']=='A'];w=s['W_trial'];guard=s['crossing_guard'];st=guard['stop_at']
 nearest=lambda t:min(rows,key=lambda r:abs(float(r['sim_s'])-t))
 guard_onset=nearest(st) if st is not None else None
 onset=next((r for r in rows if w['start_at'] is not None and st is not None and w['start_at']<=float(r['sim_s'])<=st and float(r['brake'])>=.8 and float(r['speed_m_s'])>.1),guard_onset)
 stopped=next((r for r in rows if onset is not None and float(r['sim_s'])>=float(onset['sim_s']) and float(r['speed_m_s'])<.1),None)
 start=nearest(w['start_at']) if w['start_at'] is not None else None
 result=dict(run=name,status=s['status'],errors=s['errors'],collisions=s['collisions'],walker_config=s['scenario_config']['walker'],W_start_s=w['start_at'],guard_stop_s=st,actual_stopped_s=None if stopped is None else float(stopped['sim_s']),resume_s=guard['resume_at'],minimum_A_W_body_gap_m=s['min_A_child_gap_m'],minimum_any_W_body_gap_m=s['min_child_body_gap_m'])
 for label,r in [('start',start),('brake',onset),('stopped',stopped)]:
  result[label]=None if r is None else {k:r[k] for k in ['sim_s','x','speed_m_s','brake','target_speed_m_s','sensor_reason','eval_A_child_gap_m']}
 if onset and stopped:
  dt=float(stopped['sim_s'])-float(onset['sim_s']);result['braking_time_s']=dt;result['braking_travel_m']=abs(float(stopped['x'])-float(onset['x']));result['mean_deceleration_m_s2']=(float(onset['speed_m_s'])-float(stopped['speed_m_s']))/dt if dt else None
 return result
if __name__=='__main__':
 import sys
 results=[measure(name) for name in sys.argv[1:]]
 (Path(__file__).parent/'measured.json').write_text(json.dumps(results,ensure_ascii=False,indent=2));print(json.dumps(results,ensure_ascii=False,indent=2))
