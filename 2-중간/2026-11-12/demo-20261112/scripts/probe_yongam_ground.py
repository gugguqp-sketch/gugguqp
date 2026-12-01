"""기존 바닥 자산 2개만 임시 배치해 육안 확인하고 제거한다."""
from pathlib import Path
import json
import carla
from yongam_urban_scene import capture
out=Path('results/ground-assets-20261103-04');out.mkdir(exist_ok=False)
c=carla.Client('localhost',2000);c.set_timeout(30);w=c.get_world()
actors=[]; rows=[]
try:
    for i,p in enumerate(['/Game/Carla/Static/Building/00_Opt/SM_concreteFloor_01_Opt.SM_concreteFloor_01_Opt','/Game/Carla/Static/Building/00_Opt/SM_concreteFloorT5_02_Opt.SM_concreteFloorT5_02_Opt']):
        bp=w.get_blueprint_library().find('static.prop.mesh')
        for k,v in dict(mesh_path=p,scale='1',mass='0',role_name='yongam_scenery_ground_probe').items():bp.set_attribute(k,v)
        old=set(w.get_names_of_all_objects())
        a=w.spawn_actor(bp,carla.Transform(carla.Location(x=400+i*80,y=0,z=10),carla.Rotation(pitch=0)));actors.append(a);w.wait_for_tick(5)
        rows.append(dict(asset=p,box=str(a.bounding_box),names=sorted(set(w.get_names_of_all_objects())-old)))
        tex=carla.TextureColor(2,2)
        for x in range(2):
            for y in range(2):tex.set(x,y,carla.Color(112,112,108,255))
        for name in rows[-1]['names']:w.apply_color_texture_to_object(name,carla.MaterialParameter.Diffuse,tex)
        capture(w,out,f'asset-{i}',carla.Transform(carla.Location(x=400+i*80,y=-12,z=30),carla.Rotation(pitch=-60,yaw=90)))
    (out/'assets.json').write_text(json.dumps(rows,indent=2));print(rows)
finally:
    for a in actors:a.destroy()
    w.wait_for_tick(5)
