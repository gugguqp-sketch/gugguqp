"""바닥 객체를 제거하기 전후 비교. 재생성 가능하도록 속성을 기록한다."""
import carla,json
from pathlib import Path
from yongam_urban_scene import capture
out=Path('results/ground-visibility-20261103-01');out.mkdir(exist_ok=False)
c=carla.Client('localhost',2000);c.set_timeout(30);w=c.get_world()
a=next(a for a in w.get_actors() if a.attributes.get('role_name')=='yongam_scenery_ground')
tr=carla.Transform(carla.Location(x=-28,y=72,z=7),carla.Rotation(pitch=-23,yaw=0))
capture(w,out,'before',tr)
attrs=a.attributes; t=a.get_transform();print(a.id,attrs,t,flush=True)
a.destroy();w.wait_for_tick(5)
capture(w,out,'without',tr)
bp=w.get_blueprint_library().find('static.prop.mesh')
for k in ('mesh_path','scale','mass','role_name'):bp.set_attribute(k,attrs[k])
a=w.spawn_actor(bp,t);w.wait_for_tick(5)
print('restored',a.id,flush=True)
