"""A 좌회전 곡선을 접선이 연결되는 베지어 곡선으로 재설계. 오프라인 전용."""
import json,math,itertools,tempfile
from pathlib import Path
import carla
from refine_turn_routes import model
from search_turn_encounter_layout import contained,smooth
from check_turn_encounter_geometry import footprint
from t_junction_fixture import polygon_distance
ROOT=Path(__file__).resolve().parents[1]

def build(m,old,start_x,c1_len,c2_len,offset):
 base=old['paths']['A'];p0=min(base,key=lambda p:abs(p['x']-start_x));yaw=math.radians(p0['yaw'])
 # A 출구 방향으로 가면서 반대 차로 안쪽의 통과선을 사용한다.
 exitwp=m.get_waypoint(carla.Location(x=202.4,y=-182));end=exitwp.transform;ang=math.radians(end.rotation.yaw)
 p3=dict(x=end.location.x+offset*math.sin(ang),y=end.location.y-offset*math.cos(ang))
 p1=dict(x=p0['x']+c1_len*math.cos(yaw),y=p0['y']+c1_len*math.sin(yaw));p2=dict(x=p3['x']-c2_len*math.cos(ang),y=p3['y']-c2_len*math.sin(ang))
 pts=[dict(p) for p in base if p['x']<p0['x']]
 for i in range(101):
  t=i/100;v=1-t;pts.append({k:v**3*p0[k]+3*v*v*t*p1[k]+3*v*t*t*p2[k]+t**3*p3[k] for k in ['x','y']})
 for i in range(1,101):
  distance=i*.5;w=exitwp.next(distance)[0]
  if w.is_junction:raise RuntimeError('연장 구간에 다른 교차로 있음')
  t=w.transform;a=math.radians(t.rotation.yaw);d=offset*(1-smooth((distance-8)/34))
  pts.append(dict(x=t.location.x+d*math.sin(a),y=t.location.y-d*math.cos(a)))
 for i,p in enumerate(pts):
  a,b=pts[max(0,i-1)],pts[min(len(pts)-1,i+1)];p['yaw']=math.degrees(math.atan2(b['y']-a['y'],b['x']-a['x']))
 return pts

def main():
 out=Path(tempfile.mkdtemp(prefix='cross-turn-curve-',dir=ROOT/'results'));print(out,flush=True)
 m=carla.Map('Town04',(ROOT/'carla-0.9.15/CarlaUE4/Content/Carla/Maps/OpenDrive/Town04.xodr').read_text());old=json.loads((ROOT/'results/cross-turn-20261004-ratagwd5/preview-01/summary.json').read_text())
 previous=json.loads((ROOT/'results/cross-turn-plan-9x9noegt/plan.json').read_text());park=previous['parked'];report=dict(map='Town04_Opt',junction=1452,parked=park,criteria=previous['criteria'],selected={'B':previous['selected']['B']},attempts=[],scope='운동 모델 검사; 실제 주행 아님')
 for start_x,c1,c2,offset in itertools.product([194.5],[6.5,7.,7.5],[9.,10.,11.],[3.25,3.35]):
  pts=build(m,old,start_x,c1,c2,offset)
  # 비싼 운동 모델에 앞서 정적 확장 차체 및 주차 간격 검사.
  gaps=min(polygon_distance(footprint(p),footprint(park)) for p in pts)
  bad=sum(not contained(m,p) for p in pts)
  entry=dict(start_x=start_x,c1=c1,c2=c2,offset=offset,static_gap=gaps,static_bad=bad);report['attempts'].append(entry)
  if gaps<.3 or bad:continue
  stats,_=model(m,pts,footprint(park),dt=.04,coarse=True);entry['coarse']=stats
  if not stats['pass']:continue
  stats,tr=model(m,pts,footprint(park));entry['full']=stats
  print('곡선 후보',start_x,c1,c2,offset,stats,flush=True)
  if stats['pass']:
   report['selected']['A']=dict(points=pts,parameters=entry,stats=stats);(out/'A-trajectory.json').write_text(json.dumps(tr,indent=2));break
 report['status']='두 경로 모델 통과' if 'A' in report['selected'] else 'A곡선 미달'
 (out/'plan.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));(out/'executed_design_cross_turn_curve.py').write_bytes(Path(__file__).read_bytes());print(report['status'],flush=True)
if __name__=='__main__':main()
