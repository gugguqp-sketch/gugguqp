from pathlib import Path
import json,csv,math,statistics,sys
ROOT=Path(__file__).resolve().parents[2]
results=[]
for name in sys.argv[1:]:
 p=ROOT/'results'/name;s=json.loads((p/'summary.json').read_text());route=s['routes']['A'];rows=[r for r in csv.DictReader((p/'vehicles.csv').open()) if r['vehicle']=='A'];groups={}
 for r in rows:
  if s['crossing_guard']['resume_at'] is None or float(r['sim_s'])<s['crossing_guard']['resume_at']:continue
  pt=min(route,key=lambda q:(q['x']-float(r['x']))**2+(q['y']-float(r['y']))**2)
  key='차로변경·T자접근' if pt['road_id']==4 and pt['s']>=78 else 'T자우회전' if pt['road_id']==201 else '후반도로8' if pt['road_id']==8 else '연결커브' if pt['road_id']==207 else str(pt['road_id'])
  groups.setdefault(key,[]).append(r)
 result=dict(run=name,status=s['status'],errors=s['errors'],collisions=s['collisions'],after_walker_to_parking_entry_s=float(rows[-1]['sim_s'])-s['crossing_guard']['resume_at'],groups={})
 for key,rs in groups.items():
  v=[float(r['speed_m_s'])*3.6 for r in rs];result['groups'][key]=dict(samples=len(rs),peak_kmh=max(v),mean_kmh=statistics.mean(v))
 results.append(result)
(Path(__file__).parent/'measured.json').write_text(json.dumps(results,ensure_ascii=False,indent=2));print(json.dumps(results,ensure_ascii=False,indent=2))
