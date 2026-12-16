"""동시 직진 접근→정지 표지 대기→차량별 메시지 협의→순차 통과. 1회 제한 시험."""
import argparse,csv,json,math,queue,time,traceback
from pathlib import Path
import carla
import t_junction_passage_test as base
from minimal_drive_stop import pose,destroy_and_confirm
from two_vehicle_sequential_test import server_pid,ResourceSampler,sensor_listening
from two_turn_encounter import settings_values
from turn_route_follower import RouteFollower
from t_junction_geometry import curve_scale
from check_turn_encounter_geometry import footprint
from t_junction_fixture import polygon_distance
from search_turn_encounter_layout import contained
from crossroad_policy import CrossroadPolicy

def run(out,planfile):
 out.mkdir(exist_ok=False)
 plan=json.loads(planfile.read_text());result={'status':'실패','errors':[],'cleanup':{},'plan':plan,'resources':[],
 'scope':'자율–자율 기본 통신 모사, 직진 두 대, 동폭 도로 정지 표지. 수동 모사 미시험',
 'limits':{'simulation_s':210,'wall_s':270},'communication':'동일 컴퓨터 내 명시적 차량별 상태 메시지; 1표본 지연; 실제 무선/가림 없음'}
 world=None;camera=None;owned=[];vehicles={};sensors=[];events=[];q=queue.Queue();rows=[]
 def drain():
  while True:
   try:events.append(q.get_nowait())
   except queue.Empty:break
 try:
  pid=server_pid();c=carla.Client('localhost',2000);c.set_timeout(5);world=c.get_world();m=world.get_map()
  if not m.name.endswith('/'+plan['map']):raise RuntimeError('맵 불일치')
  if c.get_server_version()!='0.9.15' or c.get_client_version()!='0.9.15':raise RuntimeError('버전 불일치')
  if world.get_settings().synchronous_mode:raise RuntimeError('비동기 월드만 사용')
  actors=world.get_actors()
  if any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in actors):raise RuntimeError('기존 객체 있음')
  center=carla.Location(**plan['center'])
  if any(a.type_id=='traffic.traffic_light' and a.get_location().distance(center)<45 for a in actors):raise RuntimeError('근처 신호등 있음')
  result.update(server=c.get_server_version(),client=c.get_client_version(),pid=pid,map=m.name,
                actors_before=sorted(a.id for a in actors),settings_before=settings_values(world))
  camera=world.get_spectator().get_transform();wid=world.get_snapshot().id
  follower={};approach={};through={};policies={};geos={}
  for name,color in [('A','20,120,255'),('B','255,130,20')]:
   p=plan['paths'][name][0];t=carla.Transform(carla.Location(x=p['x'],y=p['y'],z=p['z']+.3),carla.Rotation(yaw=p['yaw']))
   bp=world.get_blueprint_library().find('vehicle.tesla.model3');bp.set_attribute('role_name','crossroad_'+name);bp.set_attribute('color',color)
   a=world.try_spawn_actor(bp,t)
   if a is None:raise RuntimeError(name+' 생성 실패')
   owned.append((name,a));vehicles[name]=a;a.apply_control(carla.VehicleControl(brake=1,hand_brake=True,manual_gear_shift=True,gear=1))
   s=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=a)
   owned.append((name+'_collision',s));sensors.append(s)
   def cb(e,n=name):q.put(dict(vehicle=n,frame=e.frame,sim_s=e.timestamp,other=e.other_actor.id))
   s.listen(cb)
  deadline=time.monotonic()+15;low=None
  while time.monotonic()<deadline:
   sn=world.wait_for_tick(5);now=sn.timestamp.elapsed_seconds
   stable=all(sn.find(a.id) and sn.find(a.id).get_velocity().length()<.05 for a in vehicles.values())
   low=(now if low is None else low) if stable else None
   if low is not None and now-low>=1:break
  else:raise RuntimeError('초기 안정화 실패')
  for n,a in vehicles.items():
   g=base.steering_geometry(a.get_physics_control(),a.get_transform(),a.bounding_box);geos[n]=g
   if abs(a.bounding_box.extent.x-2.39589)>.02 or abs(a.bounding_box.extent.y-1.081726)>.02:raise RuntimeError('차체 치수 불일치')
   follower[n]=RouteFollower(plan['paths'][n],g['wheelbase_m'],g['rear_x_m'],g['max_angle_deg'])
   approach[n]=base.StopController(0);policies[n]=CrossroadPolicy(n,pose(a.get_transform()))
  result['geometry']=geos;result['initial']={n:pose(a.get_transform()) for n,a in vehicles.items()}
  world.get_spectator().set_transform(carla.Transform(carla.Location(x=center.x,y=center.y,z=58),carla.Rotation(pitch=-90,yaw=0)))
  print('20초 후 파란 A와 주황 B 동시 출발. 정지 표지 앞 정지 후 메시지 협의로 차례로 통과합니다.',flush=True)
  time.sleep(20);drain()
  if events:raise RuntimeError('출발 전 충돌')
  start=world.get_snapshot().timestamp.elapsed_seconds;wall=time.monotonic();last=-1;report=-10;sample=-1
  sampler=ResourceSampler(pid);msgs={n:p.message(0) for n,p in policies.items()};base.CFG['cruise_m_s']=.8
  with (out/'vehicles.csv').open('x',newline='') as f:
   writer=None
   while time.monotonic()-wall<270:
    sn=world.wait_for_tick(5);now=sn.timestamp.elapsed_seconds-start
    if sn.id!=wid:raise RuntimeError('월드 변경')
    if now-last<.02:continue
    last=now
    if now>210:raise RuntimeError('시뮬레이션 시간 제한')
    states={}
    for n,a in vehicles.items():
     st=sn.find(a.id)
     if st is None:raise RuntimeError('차량 사라짐')
     states[n]=dict(pose(st.get_transform()),speed=st.get_velocity().length())
    gap=polygon_distance(footprint(states['A']),footprint(states['B']));drain()
    if events:raise RuntimeError('충돌 센서 이벤트')
    if gap<.7:raise RuntimeError('차체 간격0.7m 미달')
    if not all(sensor_listening(s) for s in sensors):raise RuntimeError('충돌 센서 수신 중단')
    pending={}
    for n,other in [('A','B'),('B','A')]:
     st=states[n];lim=plan['limits'][n];g=geos[n];p=policies[n]
     steer,info=follower[n].update(st['x'],st['y'],math.radians(st['yaw']),now,curve_scale(g['steering_curve'],st['speed']))
     progress=info['path_progress_m']
     if info['rear_path_error_m']>.25 or not contained(m,st,dense=True):raise RuntimeError(n+' 도로/경로 여유 미달')
     if st['speed']>1.5:raise RuntimeError(n+' 속도 제한')
     p.step(now,approach[n].phase=='DONE',progress>=lim['clear'],msgs[other])
     if p.phase=='APPROACH':controller=approach[n];target=lim['stop']
     elif p.phase in ('GO','CLEARED'):
      if n not in through:through[n]=base.StopController(progress)
      controller=through[n];target=lim['finish']
     else:controller=None
     if controller:
      # 기존 속도 제어기의 전역 목표값을 호출 직전 지정. 실행은 단일 스레드.
      base.CFG.update(target_front_s_m=target,stop_line_s_m=target+.5)
      u,_,_=controller.update(now,progress,st['speed']);u['steer']=steer
      if n in through and through[n].phase=='DONE':p.phase='DONE';p.reason='통과 후 정지 유지'
     else:u=dict(throttle=0.,brake=1.,steer=0.,hand_brake=True)
     if p.phase in ('APPROACH','STOPPED','YIELD') and progress>lim['stop']+.5:raise RuntimeError('허가 전 정지 위치 침범')
     row=dict(vehicle=n,frame=sn.frame,sim_s=now,wall_s=time.monotonic()-wall,x_m=st['x'],y_m=st['y'],yaw_deg=st['yaw'],speed_m_s=st['speed'],phase=p.phase,reason=p.reason,
              peer_phase=msgs[other]['phase'],peer_message_time=msgs[other]['time'],ready_at=p.ready_at,**info,**u,pair_gap_m=gap)
     pending[n]=(u,row)
    if all(plan['limits'][n]['entry']-2.43<pending[n][1]['path_progress_m']<plan['limits'][n]['clear'] for n in vehicles):raise RuntimeError('두 차량 교차로 동시 점유')
    for n,(u,row) in pending.items():
     vehicles[n].apply_control(carla.VehicleControl(**u,manual_gear_shift=True,gear=1))
     if writer is None:writer=csv.DictWriter(f,fieldnames=list(row));writer.writeheader()
     writer.writerow(row);rows.append(row)
    msgs={n:p.message(now) for n,p in policies.items()}
    if now-sample>=1:result['resources'].append(sampler.read(time.monotonic()-wall,now));sample=now
    if now-report>=10:
     print(f'{now:.1f}초 A:{policies["A"].phase} B:{policies["B"].phase} 차체간격:{gap:.2f}m',flush=True);report=now
    if all(p.phase=='DONE' for p in policies.values()):
     result.update(status='성공',sim_s=now,wall_s=time.monotonic()-wall)
     print('두 차량 통과·최종 정지 완료. 15초 표시 후 시험 객체만 정리.',flush=True);time.sleep(15);break
   else:raise RuntimeError('실제 시간 제한')
 except (Exception,KeyboardInterrupt):result['errors'].append(traceback.format_exc());print(result['errors'][-1],flush=True)
 finally:
  for a in vehicles.values():
   try:a.apply_control(carla.VehicleControl(brake=1,hand_brake=True))
   except Exception:result['errors'].append(traceback.format_exc())
  time.sleep(.5);drain()
  for s in sensors:
   try:s.stop()
   except Exception:result['errors'].append(traceback.format_exc())
  for n,a in reversed(owned):
   item=result['cleanup'][n]={}
   try:destroy_and_confirm(world,a,item,5)
   except Exception:result['errors'].append(traceback.format_exc())
  if camera is not None:
   try:
    world.get_spectator().set_transform(camera);result.update(actors_after=sorted(a.id for a in world.get_actors()),settings_after=settings_values(world))
    if result['actors_before']!=result['actors_after'] or result['settings_before']!=result['settings_after']:raise RuntimeError('설정/객체 복원 불일치')
   except Exception:result['errors'].append(traceback.format_exc())
  result.update(rows=len(rows),collisions=events)
  if events or result['errors']:result['status']='실패'
  with (out/'summary.json').open('x') as f:json.dump(result,f,ensure_ascii=False,indent=2)
  for n in ['crossroad_trial.py','crossroad_policy.py','prepare_crossroad.py','turn_route_follower.py','t_junction_passage_test.py','two_turn_encounter.py','search_turn_encounter_layout.py','check_turn_encounter_geometry.py','t_junction_fixture.py','minimal_drive_stop.py','two_vehicle_sequential_test.py','t_junction_geometry.py']:
   (out/('executed_'+n)).write_bytes(Path(__file__).with_name(n).read_bytes())
 print(result['status'],out,flush=True)
 return 0 if result['status']=='성공' else 1
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--plan',type=Path,required=True);a=p.parse_args();raise SystemExit(run(a.output,a.plan))
