"""시험이 끝난 맵의 출발·내리막·주차 주변 화면 저장. 주행 결과 평가와 별도."""
import argparse
import math
from pathlib import Path
import carla
from yongam_urban_scene import capture


def run(out):
    out.mkdir(parents=True,exist_ok=False);client=carla.Client('localhost',2000);client.set_timeout(10);w=client.get_world()
    if w.get_settings().synchronous_mode or any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in w.get_actors()):raise RuntimeError('진행 중 시험 존재')
    m=w.get_map();view=w.get_spectator().get_transform()
    try:
        for name,rid,lane,ss in [('start-street',5,-1,85.),('south-corner',1,1,45.99),('downhill-street',8,1,156.),('parking-street',8,1,85.)]:
            t=m.get_waypoint_xodr(rid,lane,ss).transform;a=math.radians(t.rotation.yaw)
            cam=carla.Transform(carla.Location(x=t.location.x-8*math.cos(a),y=t.location.y-8*math.sin(a),z=t.location.z+5),carla.Rotation(yaw=t.rotation.yaw,pitch=-17))
            capture(w,out,name,cam)
    finally:w.get_spectator().set_transform(view)
    print('외곽 배경 화면 저장',out)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);run(p.parse_args().output)
