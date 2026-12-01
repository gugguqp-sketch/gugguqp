"""설치 자산을 임시 표시하고 촬영 후 제거한다. 실행 중 시험이 없어야 한다."""
import argparse
import json
import math
from pathlib import Path
import queue
import time
import carla


def run(out,assets,opposite=False):
    out.mkdir(parents=True,exist_ok=False)
    c=carla.Client('localhost',2000);c.set_timeout(10);w=c.get_world()
    if w.get_settings().synchronous_mode or any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in w.get_actors()):raise RuntimeError('다른 시험 진행 중')
    before=set(a.id for a in w.get_actors());original=w.get_spectator().get_transform();report=[]
    try:
        for asset in assets:
            a=s=None
            try:
                path='Carla/Static/Building/'+asset
                bp=w.get_blueprint_library().find('static.prop.mesh');bp.set_attribute('mesh_path','/Game/'+path+'.'+Path(asset).name)
                bp.set_attribute('scale','1');bp.set_attribute('mass','0');bp.set_attribute('role_name','yongam_asset_probe')
                a=w.spawn_actor(bp,carla.Transform(carla.Location(x=160,y=100,z=30)))
                w.wait_for_tick(5)
                b=a.bounding_box;center=a.get_transform().transform(carla.Location(x=b.location.x,y=b.location.y,z=b.location.z));r=max(b.extent.x,b.extent.y,b.extent.z)
                sign=-1 if opposite else 1
                pos=carla.Location(x=center.x+r*1.6*sign,y=center.y-r*2*sign,z=center.z+r*.4)
                dx,dy,dz=center.x-pos.x,center.y-pos.y,center.z-pos.z
                tr=carla.Transform(pos,carla.Rotation(pitch=math.degrees(math.atan2(dz,math.hypot(dx,dy))),yaw=math.degrees(math.atan2(dy,dx))))
                w.get_spectator().set_transform(tr)
                bp=w.get_blueprint_library().find('sensor.camera.rgb');bp.set_attribute('image_size_x','640');bp.set_attribute('image_size_y','480');bp.set_attribute('sensor_tick','.2')
                q=queue.Queue(maxsize=2);s=w.spawn_actor(bp,tr);s.listen(lambda im,q=q:q.put_nowait(im) if not q.full() else None)
                end=time.monotonic()+2;image=None
                while time.monotonic()<end:image=q.get(timeout=2)
                image.save_to_disk(str(out/(Path(asset).name+'.png')))
                report.append(dict(asset=path,extent=[b.extent.x,b.extent.y,b.extent.z],offset=[b.location.x,b.location.y,b.location.z]))
                print(asset,'촬영 완료',flush=True)
            finally:
                if s:s.stop();s.destroy()
                if a:a.destroy()
                w.wait_for_tick(5)
    finally:
        w.get_spectator().set_transform(original)
        (out/'dimensions.json').write_text(json.dumps(dict(models=report,actor_ids_restored=before==set(a.id for a in w.get_actors())),indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--opposite',action='store_true');p.add_argument('assets',nargs='+')
    args=p.parse_args();run(args.output,args.assets,args.opposite)
