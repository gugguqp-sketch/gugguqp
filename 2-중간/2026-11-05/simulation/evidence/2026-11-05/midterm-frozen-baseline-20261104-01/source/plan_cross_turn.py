"""왕복2차로 A좌회전 장애물 회피/B우회전 경로의 제한된 오프라인 검사."""
import json,math,itertools,tempfile,hashlib
from pathlib import Path
import carla
from refine_turn_routes import model
from search_turn_encounter_layout import smooth
from check_turn_encounter_geometry import footprint
from t_junction_fixture import polygon_distance
ROOT=Path(__file__).resolve().parents[1]

def shifted(pts,begin,end,amp,ret,length):
 out=[];arc=0
 for i,p in enumerate(pts):
  if i:arc+=math.hypot(p['x']-pts[i-1]['x'],p['y']-pts[i-1]['y'])
  d=-amp*smooth((arc-begin)/(end-begin))*(1-smooth((arc-ret)/length))
  a=math.radians(p['yaw']);out.append(dict(x=p['x']-d*math.sin(a),y=p['y']+d*math.cos(a)))
 for i,p in enumerate(out):
  a,b=out[max(0,i-1)],out[min(len(out)-1,i+1)];p['yaw']=math.degrees(math.atan2(b['y']-a['y'],b['x']-a['x']))
 return out

def main():
 out=Path(tempfile.mkdtemp(prefix='cross-turn-plan-',dir=ROOT/'results'));print(out,flush=True)
 source=ROOT/'carla-0.9.15/CarlaUE4/Content/Carla/Maps/OpenDrive/Town04.xodr';m=carla.Map('Town04',source.read_text())
 old=json.loads((ROOT/'results/cross-turn-20261004-ratagwd5/preview-01/summary.json').read_text());base=old['paths']['A'];end=m.get_waypoint(carla.Location(x=base[-1]['x'],y=base[-1]['y']))
 for i in range(1,71):
  ways=end.next(i*.5)
  if len(ways)!=1 or ways[0].is_junction:raise RuntimeError('경로 연장 분기')
  t=ways[0].transform;base.append(dict(x=t.location.x,y=t.location.y,yaw=t.rotation.yaw))
 park=dict(old['placement']['PARKED']);pa=math.radians(park['yaw']);park['x']-=.35*math.sin(pa);park['y']+=.35*math.cos(pa)
 from search_turn_encounter_layout import contained
 if not contained(m,park,dense=True):raise RuntimeError('주차 차량 도로 여유 미달')
 report=dict(scope='운동 모델 검사; 실제 주행 아님',map='Town04_Opt',junction=1452,parked=park,parked_right_shift_m=.35,source_hash=hashlib.sha256(source.read_bytes()).hexdigest(),criteria=dict(body_margin_m=.3,vehicle_gap_m=.3,rear_path_error_m=.25),attempts=[],selected={})
 for begin,end,amp in itertools.product([10.],[26.],[2.25,2.3,2.35]):
  pts=shifted(base,begin,end,amp,35.,26.)
  stats,_=model(m,pts,footprint(park),dt=.04,coarse=True)
  attempt=dict(begin=begin,end=end,amp=amp,return_start=35,return_length=26,coarse=stats);report['attempts'].append(attempt)
  if stats['pass']:
   stats,tr=model(m,pts,footprint(park));attempt['full']=stats
   if stats['pass']:
    report['selected']['A']=dict(points=pts,parameters=attempt,stats=stats);(out/'A-trajectory.json').write_text(json.dumps(tr,indent=2));print('A 모델 통과',stats,flush=True);break
  print('A 후보',begin,end,amp,'도로미달',stats['expanded_body_lane_query_failures'],'간격',round(stats['min_parked_gap_m'],3),flush=True)
 for amp in [0.,-.2,.2,-.35,.35]:
  pts=shifted(old['paths']['B'],4,12,amp,23,10)
  stats,_=model(m,pts,footprint(park),dt=.04,coarse=True);attempt=dict(who='B',amp=amp,coarse=stats);report['attempts'].append(attempt)
  if stats['pass']:
   stats,tr=model(m,pts,footprint(park));attempt['full']=stats
   if stats['pass']:
    report['selected']['B']=dict(points=pts,stats=stats,parameters=attempt);(out/'B-trajectory.json').write_text(json.dumps(tr,indent=2));print('B 모델 통과',stats,flush=True);break
  print('B 후보',amp,'도로미달',stats['expanded_body_lane_query_failures'],flush=True)
 if len(report['selected'])==2:
  tr={n:json.loads((out/(n+'-trajectory.json')).read_text()) for n in ['A','B']};waits=[]
  # 각 차량이 이미 회전한 자세에서 멈추었을 때 상대가 끝까지 통과할 공간을 검사한다.
  for n,other in [('A','B'),('B','A')]:
   for p in tr[n][::5]:
    angle=abs((p['yaw']-tr[n][0]['yaw']+180)%360-180)
    if not 8<=angle<=65:continue
    gap=min(polygon_distance(footprint(p),footprint(q)) for q in tr[other])
    if gap>=.3:waits.append(dict(waiting=n,progress=p['path_progress_m'],pose=p,gap=gap))
  report['waiting_candidates']=waits
 report['status']='두 경로 모델 통과' if len(report['selected'])==2 else '경로 모델 미달'
 (out/'plan.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));(out/'executed_plan_cross_turn.py').write_bytes(Path(__file__).read_bytes());print(report['status'],flush=True)
if __name__=='__main__':main()
