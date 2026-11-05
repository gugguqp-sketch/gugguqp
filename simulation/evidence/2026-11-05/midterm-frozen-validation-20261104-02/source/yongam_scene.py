"""용암 맵의 밝기·배경 준비. 배경은 별도 manifest로 관리한다."""
import argparse
import hashlib
import json
from pathlib import Path
import queue
import sys
import time
import carla

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'maps/yongam-v1'))
import load_map


def apply_scene(out):
    out.mkdir(parents=True,exist_ok=False)
    c=carla.Client('localhost',2000);c.set_timeout(120);world=c.get_world()
    if any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in world.get_actors()):
        raise RuntimeError('실행 객체 존재: 맵 전환 중단')
    if world.get_settings().synchronous_mode:raise RuntimeError('다른 동기식 시험 존재')
    xodr=(ROOT/'maps/yongam-v1/yongam_map.xodr').read_text()
    result=dict(xodr_sha256=hashlib.sha256(xodr.encode()).hexdigest(),actors=[],errors=[],
                purpose='밝기·도로 외곽 배경 구성. 위험 대응 시나리오 성공과 구분',
                weather_before=str(world.get_weather()),markings_rgb=[1,1,1],
                decoration_policy='도로·보도 바깥의 소수 배경. 설치 자산 재사용; 실제 한국 건물 재현 아님')
    # 기존 영구 디버그 선은 지우는 API가 없으므로 객체 없는 월드를 재생성한다.
    world=c.generate_opendrive_world(xodr,carla.OpendriveGenerationParameters(**load_map.GEN_PARAMS))
    world.wait_for_tick(20)
    weather=carla.WeatherParameters(cloudiness=20,precipitation=0,precipitation_deposits=0,
        wetness=0,wind_intensity=5,sun_azimuth_angle=45,sun_altitude_angle=55,
        fog_density=0,fog_distance=1000,fog_falloff=0,dust_storm=0)
    world.set_weather(weather)
    load_map.WHITE=carla.Color(1,1,1);load_map.YELLOW=carla.Color(1,1,0)
    result['paint_calls']=load_map.paint_markings(world,xodr)
    # 실제 패키지에 있는 StaticMesh만 사용한다. 파일 존재와 API 생성 결과를 모두 확인.
    assets=dict(house='Carla/Static/Building/SM_House04',
                tree='Carla/Static/Vegetation/Trees/SM_TreePine_3')
    ground=world.get_blueprint_library().find('static.prop.mesh')
    ground.set_attribute('mesh_path','/Engine/BasicShapes/Plane.Plane')
    ground.set_attribute('scale','500');ground.set_attribute('mass','0')
    ground.set_attribute('role_name','yongam_scenery_ground')
    actor=world.try_spawn_actor(ground,carla.Transform(carla.Location(x=0,y=-20,z=-.08)))
    if actor is None:raise RuntimeError('배경 지면 생성 실패')
    result['actors'].append(dict(id=actor.id,type=actor.type_id,kind='ground',asset='/Engine/BasicShapes/Plane.Plane',x=0,y=-20,z=-.08,scale=500))
    specs=[]
    for x in (-28,-55,-82):
        specs.extend([('house',x,-25,90,.65),('house',x,25,-90,.65)])
    specs.extend([('house',20,-32,180,.65),('house',20,32,180,.65)])
    for x in (-22,-40,-65,-88):
        specs.extend([('tree',x,-12,0,.85),('tree',x,12,0,.85)])
    for kind,x,y,yaw,scale in specs:
        mesh=assets[kind];file=ROOT/'carla-0.9.15/CarlaUE4/Content'/(mesh+'.uasset')
        if not file.exists():raise RuntimeError('자산 파일 없음: '+str(file))
        bp=world.get_blueprint_library().find('static.prop.mesh')
        bp.set_attribute('mesh_path','/Game/'+mesh+'.'+Path(mesh).name)
        bp.set_attribute('scale',str(scale));bp.set_attribute('mass','0')
        bp.set_attribute('role_name','yongam_scenery_'+kind)
        actor=world.try_spawn_actor(bp,carla.Transform(carla.Location(x=x,y=y,z=.15),carla.Rotation(yaw=yaw)))
        if actor is None:
            result['errors'].append(f'{kind} 배치 실패 {x},{y}');continue
        result['actors'].append(dict(id=actor.id,type=actor.type_id,kind=kind,asset=mesh,
                                   x=x,y=y,yaw=yaw,scale=scale))
    for x,y,yaw in [(-33,-9,0),(-70,9,180)]:
        bp=world.get_blueprint_library().find('static.prop.bench01')
        bp.set_attribute('role_name','yongam_scenery_bench')
        actor=world.try_spawn_actor(bp,carla.Transform(carla.Location(x=x,y=y,z=.15),carla.Rotation(yaw=yaw)))
        if actor is not None:result['actors'].append(dict(id=actor.id,type=actor.type_id,kind='bench',x=x,y=y,yaw=yaw))
    result['weather_after']=str(world.get_weather())
    result['status']='배경 생성' if not result['errors'] else '일부 배치 실패'
    for item in result['actors']:
        actor=world.get_actor(item['id']);box=actor.bounding_box
        item['bbox']=dict(extent=[box.extent.x,box.extent.y,box.extent.z],offset=[box.location.x,box.location.y,box.location.z])
    (out/'manifest.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    # 센서 영상에서 도색·배경을 실제 확인한다. 카메라 인식이나 FPS 측정이 아니다.
    bp=world.get_blueprint_library().find('sensor.camera.rgb')
    bp.set_attribute('image_size_x','800');bp.set_attribute('image_size_y','600');bp.set_attribute('sensor_tick','.2')
    views=[('overview',carla.Transform(carla.Location(x=-24,y=36,z=40),carla.Rotation(pitch=-42,yaw=-35))),
           ('approach',carla.Transform(carla.Location(x=1.65,y=32,z=6),carla.Rotation(pitch=-12,yaw=-90)))]
    for name,transform in views:
        q=queue.Queue(maxsize=2)
        sensor=world.spawn_actor(bp,transform)
        try:
            sensor.listen(lambda image,q=q:q.put_nowait(image) if not q.full() else None)
            # 첫 프레임 이후 노출이 적응한 영상을 받는다.
            deadline=time.monotonic()+5;last=None
            while time.monotonic()<deadline:last=q.get(timeout=2)
            if last is None:raise RuntimeError('영상 수신 실패')
            last.save_to_disk(str(out/(name+'.png')))
        finally:
            sensor.stop();sid=sensor.id;sensor.destroy();world.wait_for_tick(5)
            if world.get_snapshot().find(sid) is not None:raise RuntimeError('미리보기 센서 잔류')
    world.get_spectator().set_transform(views[1][1])
    print(json.dumps({k:v for k,v in result.items() if k!='actors'},ensure_ascii=False,indent=2))
    print('배경 객체',len(result['actors']),'개. 기록',out,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    apply_scene(p.parse_args().output)
