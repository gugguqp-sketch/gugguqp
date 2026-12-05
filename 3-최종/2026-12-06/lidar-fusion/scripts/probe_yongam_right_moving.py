"""T자 대기 지점의 일반 라이다 후보와 차단 원인을 기록하는 짧은 정지 검사."""
import carla,csv,json,queue,time
from pathlib import Path
from yongam_lidar_follow import WestLidar,world_points
from yongam_t_lane_scenario import right_path_clear

out=Path('results/right-clear-probe-20261103-02');out.mkdir(exist_ok=False)
p=Path('results/complete-signal-20261103-14');s=json.loads((p/'summary.json').read_text());rows=list(csv.DictReader((p/'vehicles.csv').open()));last={n:next(r for r in reversed(rows) if r['vehicle']==n) for n in ('A','B')}
c=carla.Client('localhost',2000);c.set_timeout(20);w=c.get_world();owned=[];q=queue.Queue();sensor=None
try:
 for n in ('A','B'):
  r=dict(last[n])
  if n=='A':r['x']='-104.0';r['y']='-4.98'
  bp=w.get_blueprint_library().find('vehicle.tesla.model3');bp.set_attribute('role_name','right_clear_probe_'+n)
  a=w.spawn_actor(bp,carla.Transform(carla.Location(x=float(r['x']),y=float(r['y']),z=.3),carla.Rotation(yaw=float(r['yaw']))));owned.append(a);a.apply_control(carla.VehicleControl(brake=1,hand_brake=True))
 for _ in range(30):w.wait_for_tick(5)
 bp=w.get_blueprint_library().find('sensor.lidar.ray_cast')
 for k,v in dict(channels='32',range='45',points_per_second='128000',rotation_frequency='10',upper_fov='5',lower_fov='-35',sensor_tick='0',noise_stddev='0',dropoff_general_rate='0').items():bp.set_attribute(k,v)
 sensor=w.spawn_actor(bp,carla.Transform(carla.Location(z=2.2)),attach_to=owned[0]);sensor.listen(lambda x:q.put((x.timestamp,x.transform,bytes(x.raw_data))))
 perception=WestLidar(roi=(-160.,160.,-180.,100.));end=time.monotonic()+4;reports=[]
 route=s['routes']['A']
 while time.monotonic()<end:
  a=owned[0];pose=a.get_transform();speed=a.get_velocity().length()
  a.apply_control(carla.VehicleControl(throttle=.32 if speed<2.3 else 0.,brake=.15 if speed>2.5 else 0.,manual_gear_shift=True,gear=1))
  ts,tr,raw=q.get(timeout=5);updated=perception.ingest_points(ts,world_points(tr,raw,(-160,160,-180,110)))
  if updated:
   index=min(range(len(route)),key=lambda i:(route[i]['x']-pose.location.x)**2+(route[i]['y']-pose.location.y)**2);blocks=[]
   clear=right_path_clear(route,index,dict(x=pose.location.x,y=pose.location.y),perception.tracks,blocks.append)
   reports.append(dict(clear=clear,x=pose.location.x,y=pose.location.y,blocks=blocks))
  if pose.location.x<-109:break
 (out/'report.json').write_text(json.dumps(reports,indent=2));blocked=[r for r in reports if not r['clear']];print(json.dumps(dict(samples=len(reports),blocked=blocked),indent=2)[:4500])

finally:
 if sensor is not None:sensor.stop();sensor.destroy()
 for a in reversed(owned):a.destroy()
 w.wait_for_tick(5)
