"""왕복2차로 십자 교차로: A 좌회전/B 우회전 정지 배치. 주행/양보 검증 아님."""
import argparse,json,time,traceback
from pathlib import Path
import carla
from minimal_drive_stop import pose,destroy_and_confirm
from two_vehicle_sequential_test import server_pid
from two_turn_encounter import settings_values

def run(out):
 out.mkdir(exist_ok=False);d={'status':'실패','errors':[],'cleanup':{},'scope':'정지 배치만; 주행·회피·양보 미검증; 충돌 센서 없음'}
 owned=[];w=None;camera=None
 try:
  d['pid']=server_pid();c=carla.Client('localhost',2000);c.set_timeout(45);w=c.get_world()
  if any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in w.get_actors()):raise RuntimeError('기존 동적 객체 있음')
  if not w.get_map().name.endswith('/Town04_Opt'):
   layers=carla.MapLayer(int(carla.MapLayer.Ground)|int(carla.MapLayer.Buildings)|int(carla.MapLayer.Walls))
   w=c.load_world('Town04_Opt',True,layers)
  c.set_timeout(5);m=w.get_map();j=next(a.get_junction() for a,b in m.get_topology() if a.is_junction and a.junction_id==1452)
  center=j.bounding_box.location
  traffic=[a for a in w.get_actors() if a.type_id.startswith('traffic.') and a.get_location().distance(center)<35]
  if any(a.type_id=='traffic.traffic_light' for a in traffic):raise RuntimeError('근처 신호등 존재')
  d.update(map=m.name,junction=1452,traffic=[dict(id=a.id,type=a.type_id,pose=pose(a.get_transform())) for a in traffic],
           actor_ids_before=sorted(a.id for a in w.get_actors()),settings_before=settings_values(w),paths={})
  camera=w.get_spectator().get_transform();specs=[]
  for n,rid,lane,color in [('A',1479,-1,'20,120,255'),('B',1488,-1,'255,130,20')]:
   a,b=next((a,b) for a,b in j.get_waypoints(carla.LaneType.Driving) if a.road_id==rid and a.lane_id==lane)
   start=a.previous(10)[0];specs.append((n,start,color));wp=start;pts=[];exited=False;after=0
   for _ in range(200):
    pts.append(pose(wp.transform))
    if exited:
     after+=.5
     if after>=10:break
    nxt=wp.next(.5);intended=[v for v in nxt if v.road_id==rid and v.lane_id==lane]
    if not nxt:raise RuntimeError('경로 단절')
    new=(intended or sorted(nxt,key=lambda v:abs((v.transform.rotation.yaw-wp.transform.rotation.yaw+180)%360-180)))[0]
    if wp.is_junction and wp.junction_id==1452 and not new.is_junction:exited=True
    if new.is_junction and new.junction_id==1452 and new.road_id!=rid:raise RuntimeError('회전 연결 오류')
    wp=new
   d['paths'][n]=pts
   if n=='A':park=b.next(5)[0]
  specs.append(('PARKED',park,'100,100,100'));d['placement']={}
  for n,wp,color in specs:
   t=wp.transform;t.location.z+=.3;bp=w.get_blueprint_library().find('vehicle.tesla.model3');bp.set_attribute('color',color);bp.set_attribute('role_name','cross_turn_preview_'+n)
   a=w.try_spawn_actor(bp,t)
   if a is None:raise RuntimeError(n+' 배치 실패')
   owned.append((n,a));a.apply_control(carla.VehicleControl(brake=1,hand_brake=True));d['placement'][n]=pose(t)
  w.get_spectator().set_transform(carla.Transform(carla.Location(x=center.x,y=center.y,z=center.z+43),carla.Rotation(pitch=-90,yaw=-90)))
  print('정지 배치 표시: 파란 A는 왼쪽에서 위쪽으로 좌회전 예정, 주황 B는 위쪽에서 왼쪽으로 우회전 예정. 회색 차량은 A 출구 차로 장애물 후보. 60초 후 정리.',flush=True)
  time.sleep(60);d['status']='배치 표시 완료'
 except (Exception,KeyboardInterrupt):d['errors'].append(traceback.format_exc());print(d['errors'][-1],flush=True)
 finally:
  for n,a in reversed(owned):
   item=d['cleanup'][n]={}
   try:destroy_and_confirm(w,a,item,5)
   except Exception:d['errors'].append(traceback.format_exc())
  if camera is not None:
   try:
    w.get_spectator().set_transform(camera);d.update(actor_ids_after=sorted(a.id for a in w.get_actors()),settings_after=settings_values(w))
    if d['actor_ids_before']!=d['actor_ids_after'] or d['settings_before']!=d['settings_after']:raise RuntimeError('복원 불일치')
   except Exception:d['errors'].append(traceback.format_exc())
  if d['errors']:d['status']='실패'
  (out/'summary.json').write_text(json.dumps(d,ensure_ascii=False,indent=2));(out/'executed_preview_cross_turn.py').write_bytes(Path(__file__).read_bytes())
 print(d['status'],flush=True);return bool(d['errors'])
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);raise SystemExit(run(p.parse_args().output))
