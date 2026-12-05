"""통합 전에 같은 후진 제어기를 실제 차량 세 대·일반 라이다로 검증."""
import argparse
import json
from pathlib import Path
import queue
import traceback
import carla
from carla_trial_cleanup import cleanup_owned
from minimal_drive_stop import pose
from t_junction_fixture import polygon_distance
from t_junction_passage_test import steering_geometry
from yongam_routes import rectangle
from yongam_parallel import Frame,layout,run as manoeuvre

ROOT=Path(__file__).resolve().parents[1]


def run(out,config):
    out.mkdir(parents=True,exist_ok=False);cfg=json.loads(config.read_text());owned=[];collision=queue.Queue();scans=queue.Queue();ev=queue.Queue();result=dict(completed=False,errors=[]);original=None
    c=carla.Client('localhost',2000);c.set_timeout(10);w=c.get_world();result.update(scenario_config=cfg,actual_map=w.get_map().name)
    (out/'scenario-config.json').write_text(config.read_text())
    try:
        if w.get_settings().synchronous_mode or any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in w.get_actors()):raise RuntimeError('다른 시험 실행 중')
        original=w.get_settings();settings=w.get_settings();settings.synchronous_mode=True;settings.fixed_delta_seconds=.05;w.apply_settings(settings)
        m=w.get_map();f=Frame(m);p=layout(cfg);cars={}
        for name,point in [('A',f.point(p['stage_u'],p['stage_v']))]+[(v['name'],pose(m.get_waypoint_xodr(8,2,v['s']).transform)) for v in cfg['parallel_parking']['parked']]:
            model=next((v.get('model','vehicle.tesla.model3') for v in cfg['parallel_parking']['parked'] if v['name']==name),'vehicle.tesla.model3')
            bp=w.get_blueprint_library().find(model);bp.set_attribute('role_name','parallel_test_'+name);bp.set_attribute('color','20,120,255' if name=='A' else '150,150,150')
            a=w.spawn_actor(bp,carla.Transform(carla.Location(x=point['x'],y=point['y'],z=point['z']+.3),carla.Rotation(yaw=point['yaw'])));cars[name]=a;owned.append((name,a));a.apply_control(carla.VehicleControl(brake=1,hand_brake=name!='A'))
            s=w.spawn_actor(w.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=a);owned.append((name+'_collision',s));s.listen(lambda e:collision.put(dict(frame=e.frame,other=e.other_actor.id)))
        bp=w.get_blueprint_library().find('sensor.lidar.ray_cast')
        for k,v in dict(channels='32',range='45',points_per_second='64000',rotation_frequency='10',upper_fov='5',lower_fov='-35',sensor_tick='0',noise_stddev='0',dropoff_general_rate='0.0').items():bp.set_attribute(k,v)
        sensor=w.spawn_actor(bp,carla.Transform(carla.Location(z=2.2)),attach_to=cars['A']);owned.append(('lidar',sensor));sensor.listen(lambda d:scans.put((d.timestamp,d.transform,bytes(d.raw_data))))
        for _ in range(60):w.tick(10)
        anchors={n:a.get_location() for n,a in cars.items() if n!='A'}
        def evaluate(poly):
            gaps=[]
            for n,a in cars.items():
                if n=='A':continue
                if a.get_location().distance(anchors[n])>.1:raise RuntimeError('정차 차량 이동')
                b=a.bounding_box;q=rectangle(pose(a.get_transform()),(b.extent.x,b.extent.y),(b.location.x,b.location.y));gaps.append(polygon_distance(poly,q))
            return dict(minimum_gap_m=min(gaps))
        a=cars['A'];geo=steering_geometry(a.get_physics_control(),a.get_transform(),a.bounding_box)
        while not scans.empty():scans.get_nowait()
        result.update(manoeuvre(w,a,geo,cfg,scans,ev,collision,out,evaluate))
        a.apply_control(carla.VehicleControl(brake=1,hand_brake=True));hold=a.get_location()
        for _ in range(40):
            w.tick(10)
            if a.get_location().distance(hold)>.05:raise RuntimeError('주차 유지 실패')
        result['handbrake_confirmed']=a.get_control().hand_brake;result['hold_s']=2.
    except Exception:result['errors'].append(traceback.format_exc());print(result['errors'][-1],flush=True);result['completed']=False
    finally:
        if original is not None:result['cleanup']=cleanup_owned(c,w,owned,original,out/'cleanup.json')
        result['collisions']=[]
        while not collision.empty():result['collisions'].append(collision.get_nowait())
        (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps(result,ensure_ascii=False),flush=True)
    return int(not result['completed'] or bool(result['collisions']))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--config',type=Path,default=ROOT/'configs/yongam/complete-v6.json');a=p.parse_args();raise SystemExit(run(a.output,a.config))
