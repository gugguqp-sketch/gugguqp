"""동일 서버에서 M/차량/센서 생성→저속 이동→정리→설정 복원을 반복 확인한다."""
import argparse
import json
from pathlib import Path
import queue
import time
import traceback
import carla
from carla_trial_cleanup import cleanup_owned
from cross_turn_encounter_trial import settings_values


def run(out,cycles=3):
    out.mkdir(parents=True,exist_ok=False);records=[];c=carla.Client('localhost',2000);c.set_timeout(5);w=c.get_world()
    if w.get_settings().synchronous_mode or any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in w.get_actors()):raise RuntimeError('다른 시험 객체/동기식 작업 존재')
    initial_ids=sorted(a.id for a in w.get_actors());initial_settings=settings_values(w);original=w.get_settings()
    initial_view=w.get_spectator().get_transform()
    for i in range(1,cycles+1):
        owned=[];hits=queue.Queue();scans=queue.Queue();r=dict(cycle=i,status='실패',errors=[])
        try:
            s=w.get_settings();s.synchronous_mode=True;s.fixed_delta_seconds=.05;s.substepping=True;s.max_substep_delta_time=.01;s.max_substeps=10;w.apply_settings(s)
            for name,model,position in [('A','vehicle.tesla.model3',6.),('M','vehicle.kawasaki.ninja',31.4)]:
                bp=w.get_blueprint_library().find(model);bp.set_attribute('role_name','cleanup_probe_'+name)
                tr=w.get_map().get_waypoint_xodr(1,1,position).transform;tr.location.z+=.3
                v=w.try_spawn_actor(bp,tr)
                if v is None:raise RuntimeError(name+' 생성 실패')
                owned.append((name,v));v.apply_control(carla.VehicleControl(brake=1))
                cs=w.spawn_actor(w.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=v);owned.append((name+'_collision',cs));cs.listen(lambda e:hits.put(e.frame))
            a=owned[0][1];m=owned[2][1]
            bp=w.get_blueprint_library().find('sensor.lidar.ray_cast')
            for k,value in dict(channels='32',range='45',points_per_second='64000',rotation_frequency='10',upper_fov='5',lower_fov='-35',sensor_tick='0').items():bp.set_attribute(k,value)
            lidar=w.spawn_actor(bp,carla.Transform(carla.Location(z=2.2)),attach_to=a);owned.append(('A_lidar',lidar));lidar.listen(lambda d:scans.put(d.frame))
            for _ in range(30):w.tick(5);time.sleep(.01)
            anchor=m.get_location();peak=0.
            for _ in range(60):
                m.apply_control(carla.VehicleControl(throttle=.22,manual_gear_shift=True,gear=1));w.tick(5);peak=max(peak,m.get_velocity().length());time.sleep(.01)
            r.update(M_travel_m=m.get_location().distance(anchor),M_peak_m_s=peak,lidar_frames=scans.qsize(),collision_count=hits.qsize())
            if not hits.empty():raise RuntimeError('시험 중 충돌')
            for name,v in owned:
                if name in ('A','M'):v.apply_control(carla.VehicleControl(brake=1))
            for _ in range(30):w.tick(5);time.sleep(.01)
            r['cleanup']=cleanup_owned(c,w,owned,original,out/('cycle-'+str(i)+'-cleanup.json'))
            r.update(settings_restored=settings_values(w)==initial_settings,actor_ids_restored=sorted(a.id for a in w.get_actors())==initial_ids)
            start=time.monotonic();frames=[]
            while time.monotonic()-start<3:frames.append(w.wait_for_tick(5).frame)
            r.update(server_alive_after_idle=c.get_server_version()=='0.9.15',idle_observed_frames=len(frames))
            if not all(r[k] for k in ('settings_restored','actor_ids_restored','server_alive_after_idle')):raise RuntimeError('복원/서버 생존 확인 실패')
            r['status']='성공'
        except Exception:r['errors'].append(traceback.format_exc())
        records.append(r);(out/'summary.json').write_text(json.dumps(dict(status='성공' if len(records)==cycles and all(r['status']=='성공' for r in records) else '실패',cycles=records),ensure_ascii=False,indent=2))
        print('생성·주행·정리 반복',i,r['status'],r['errors'],flush=True)
        if r['status']!='성공':return 1
    w.get_spectator().set_transform(initial_view)
    return 0


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--cycles',type=int,default=3)
    a=p.parse_args();raise SystemExit(run(a.output,a.cycles))
