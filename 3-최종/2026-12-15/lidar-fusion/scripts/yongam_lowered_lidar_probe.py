"""-2m 평지에서 실제 일반 라이다 반사점의 상대 높이 필터 확인. 제어 성공 시험 아님."""
import argparse
import json
from pathlib import Path
import queue
import traceback
import carla
from carla_trial_cleanup import cleanup_owned
from yongam_lidar_follow import world_points
from minimal_drive_stop import pose
from yongam_routes import rectangle
from validated_road_surface import inside


def run(out):
    out.mkdir(parents=True,exist_ok=False);c=carla.Client('localhost',2000);c.set_timeout(10);w=c.get_world();m=w.get_map();original=w.get_settings()
    if original.synchronous_mode or any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in w.get_actors()):raise RuntimeError('진행 중 시험 존재')
    before=sorted(a.id for a in w.get_actors());owned=[];q=queue.Queue();result=dict(status='실패',scope='일반 라이다 원시 측정의 높이 필터 확인. 표적 정답 상태는 평가 영역 지정에만 사용',errors=[])
    try:
        s=w.get_settings();s.synchronous_mode=True;s.fixed_delta_seconds=.05;w.apply_settings(s);cars={}
        for name,ss in [('A',100.),('target',88.)]:
            tr=m.get_waypoint_xodr(8,1,ss).transform
            if abs(tr.location.z+2)>.05:raise RuntimeError('-2m 평지 맵 확인 실패')
            tr.location.z+=.3;bp=w.get_blueprint_library().find('vehicle.tesla.model3');v=w.try_spawn_actor(bp,tr)
            if v is None:raise RuntimeError('평가 차량 생성 실패')
            owned.append((name,v));cars[name]=v;v.apply_control(carla.VehicleControl(brake=1,hand_brake=True))
        for _ in range(40):w.tick(10)
        bp=w.get_blueprint_library().find('sensor.lidar.ray_cast')
        for k,v in dict(channels='32',range='45',points_per_second='64000',rotation_frequency='10',upper_fov='5',lower_fov='-35',sensor_tick='0',noise_stddev='0',dropoff_general_rate='0.0').items():bp.set_attribute(k,v)
        sensor=w.spawn_actor(bp,carla.Transform(carla.Location(z=2.2)),attach_to=cars['A']);owned.append(('lidar',sensor));sensor.listen(lambda d:q.put((d.transform,bytes(d.raw_data))))
        target=cars['target'];b=target.bounding_box;poly=rectangle(pose(target.get_transform()),(b.extent.x,b.extent.y),(b.location.x,b.location.y));samples=[]
        for _ in range(30):
            w.tick(10)
            while not q.empty():
                tr,raw=q.get_nowait();g=tr.location.z-2.2
                old=world_points(tr,raw,(-160,160,-180,110));new=world_points(tr,raw,(-160,160,-180,110),ground_z=g)
                samples.append(dict(ground_estimate_z=g,absolute_filter_target_points=sum(inside(p[:2],poly) for p in old),relative_filter_target_points=sum(inside(p[:2],poly) for p in new)))
        result['samples']=samples
        result['absolute_filter_target_points']=sum(p['absolute_filter_target_points'] for p in samples);result['relative_filter_target_points']=sum(p['relative_filter_target_points'] for p in samples)
        if not samples or result['relative_filter_target_points']<20:raise RuntimeError('낮아진 도로의 실제 표적 반사점 확인 미달')
        result['status']='낮아진 도로의 실제 일반 라이다 표적 반사점 확인'
    except Exception:result['errors'].append(traceback.format_exc())
    finally:
        try:
            result['cleanup']=cleanup_owned(c,w,owned,original,out/'cleanup-stages.json');result['actors_restored']=sorted(a.id for a in w.get_actors())==before
            if not result['actors_restored']:raise RuntimeError('평가 객체 복원 불일치')
        except Exception:result['errors'].append(traceback.format_exc())
        if result['errors']:result['status']='실패'
        (out/'report.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('samples','cleanup')},ensure_ascii=False,indent=2))
    return int(result['status']=='실패')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);raise SystemExit(run(p.parse_args().output))
