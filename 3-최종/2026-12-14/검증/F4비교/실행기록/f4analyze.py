import json, csv, statistics as st, math
from pathlib import Path
R13=Path('<경로>/gugguqp/3-최종/2026-12-13/lidar-fusion/results'); R14=Path('<경로>/gugguqp/3-최종/2026-12-14/lidar-fusion/results')
runs=[json.loads(l) for l in open('<경로>/gugguqp/3-최종/2026-12-14/검증/F4비교/실행기록/runs.jsonl')]
base13={'D13':None,'D14':'demo-cross-truck-parking-20261213-181619-71105','D15':'demo-cross-truck-parking-20261213-181638-71354','C05':'demo-cross-truck-parking-20261213-165538-57400'}
import sys
base13['D13']=sys.argv[1]
rows=[]
for cid in ('D13','D14','D15','C05'):
    rows.append(('기준(12/13 기록)',cid,R13/base13[cid]))
for r in runs:
    if r['condition']!='기준재현': rows.append((r['condition'],r['case_id'],R14/r['folder']))
rows.append(('기준재현(12/14 코드·옵션끔)','D14',R14/[r for r in runs if r['condition']=='기준재현'][0]['folder']))
def bike_stats(f, s):
    obs=s.get('motorcycle_observed') or {}
    risk=s.get('motorcycle_risk') or {}
    t_obs=obs.get('sim_s'); t_risk=risk.get('sim_s')
    dist=None; ids=set(); hits_risk=None; first_hits=None
    for l in open(f/'telemetry.jsonl'):
        t=json.loads(l); sim=t.get('sim_s') or 0
        if t_obs is None: break
        if abs(sim-t_obs)<.026:
            ego=t.get('ego') or {}
            for tr in t.get('tracks') or []:
                if tr['id']==obs.get('track_id'):
                    cx=(tr['lo'][0]+tr['hi'][0])/2; cy=(tr['lo'][1]+tr['hi'][1])/2
                    dist=math.hypot(cx-ego.get('x',0),cy-ego.get('y',0)); first_hits=tr['hits']
        if t_obs-0.3<=sim<=(t_risk or t_obs)+.026:
            for tr in t.get('tracks') or []:
                cx=(tr['lo'][0]+tr['hi'][0])/2; cy=(tr['lo'][1]+tr['hi'][1])/2
                if tr['observed'] and -3<cx<0.5 and cy<-3 and tr['hits']>=1 and (tr['hi'][2]-tr['lo'][2])>1.0 and (tr['hi'][0]-tr['lo'][0])<2.6: ids.add(tr['id'])
                if t_risk is not None and abs(sim-t_risk)<.026 and tr['id']==risk.get('track_id'): hits_risk=tr['hits']
    return dist,first_hits,sorted(ids),hits_risk
out=[]
for cond,cid,f in rows:
    s=json.load(open(f/'summary.json'))
    obs=(s.get('motorcycle_observed') or {}).get('sim_s'); risk=(s.get('motorcycle_risk') or {}).get('sim_s')
    dist,fh,ids,hr=bike_stats(f,s)
    ft=list(csv.DictReader(open(f/'frame_times.csv')))
    def med(col,lo=5.,hi=10.):
        v=[float(x[col]) for x in ft if x[col] not in('',None) and lo<=float(x['sim_s'])<=hi]
        return round(st.median(v),1) if v else None
    out.append(dict(조건=cond,입력=cid,결과=s['outcome'],차체_최소간격_m=round(s['min_body_gap_m'],4),
        첫관측_s=obs,위험판단_s=risk,제동_s=s.get('motorcycle_brake_s'),오토바이_정지선_s=s.get('bike_line_s'),우리차_중앙선_s=s.get('ego_center_line_s'),
        첫관측_거리_m=round(dist,1) if dist else None,첫관측_hits=fh,위험_hits=hr,관측구간_후보ID수=len(ids),
        틱간격_중앙값_ms=(s.get('tick_spacing') or {}).get('median_ms'),필터_ms=med('filter'),추적_ms=med('tracking'),
        lidar_hz=(s.get('lidar') or {}).get('rotation_hz'),pps=(s.get('lidar') or {}).get('points_per_second'),
        추적갱신_s=(s.get('tracker') or {}).get('update_interval_s','(기본 .066)'),폴더=f.name))
p='<경로>/gugguqp/3-최종/2026-12-14/검증/F4비교/runs.csv'
with open(p,'w',newline='',encoding='utf-8-sig') as fh:
    w=csv.DictWriter(fh,fieldnames=list(out[0].keys())); w.writeheader(); w.writerows(out)
for o in out: print({k:v for k,v in o.items() if k not in('폴더','pps','lidar_hz')})
