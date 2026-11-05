"""참고 사진의 상가형 교차로 분위기를 기존 자산으로 구성한다.

도로 연결은 원본 OpenDRIVE 유지. 실측 도시 복제나 센서 검증 완료가 아니다.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import queue
import sys
import time
import carla

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'maps/yongam-v1'))
import load_map


def vector(v):return [v.x,v.y,v.z]


def mesh_offset(box,scale):
    # 0.9.15 실측: extent는 배율 적용, location은 원래 메시 단위로 반환된다.
    return box.location.x*scale,box.location.y*scale,box.location.z*scale


def paint_clean_facade(world,center,normal,width,height,paint_wall=True):
    """보이는 외벽에 밝은 면·창문·출입문을 표시한다. 시각 장식이며 원본 재질은 보존."""
    nx,ny=normal;hx,hy=ny,-nx
    def point(u,z,depth):return carla.Location(x=center[0]+hx*u+nx*depth,y=center[1]+hy*u+ny*depth,z=z)
    def panel(cx,z0,z1,panel_width,color,depth):
        count=max(1,math.ceil((z1-z0)/.10))
        for row in range(count+1):
            z=z0+(z1-z0)*row/count
            world.debug.draw_line(point(cx-panel_width/2,z,depth),point(cx+panel_width/2,z,depth),.21,carla.Color(*color),0,True)
    if paint_wall:panel(0,.18,height+.15,width,(1,1,1),.035)
    floors=max(3,min(5,round(height/3.1)))
    pitch=height/floors;columns=max(2,min(8,int(width/3)))
    for level in range(floors):
        for col in range(columns):
            x=-width/2+width*(col+.5)/columns
            door=level==0 and col==columns//2
            low=.25 if door else level*pitch+.55
            high=(2.4 if door else level*pitch+pitch-.65)
            ww=1.15 if door else min(2.1,width/columns-.6)
            panel(x,low,high,ww,(0,0,0),.055)
            if not door:
                world.debug.draw_line(point(x,low,.065),point(x,high,.065),.045,carla.Color(1,1,1),0,True)
                mid=(low+high)/2
                world.debug.draw_line(point(x-ww/2,mid,.065),point(x+ww/2,mid,.065),.04,carla.Color(1,1,1),0,True)
            else:
                world.debug.draw_line(point(x+.35,1,.07),point(x+.35,1.3,.07),.04,carla.Color(1,1,1),0,True)
    return dict(center=center,normal=normal,width_m=width,height_m=height,visual_only=True,floors_drawn=floors)


def paint_shop_sign(world,glyph,center,normal,width,index):
    """실제 3D 벽면의 한글 표시. 충돌·라이다 형상이 없는 시각 장식이다."""
    nx,ny=normal;hx,hy=ny,-nx
    height=width*glyph['height_px']/glyph['width_px']
    palettes=[((1,1,0),(0,0,0)),((1,1,1),(0,0,0)),((0,0,1),(1,1,1)),
              ((0,1,0),(1,1,1)),((1,1,1),(0,0,0)),((0,0,0),(1,1,1)),
              ((1,0,0),(1,1,1)),((1,1,1),(0,0,0))]
    bg,fg=palettes[index%len(palettes)]
    def point(u,z,depth):return carla.Location(x=center[0]+hx*u+nx*(depth+.12),y=center[1]+hy*u+ny*(depth+.12),z=center[2]+z)
    count=max(1,math.ceil(height/.05))
    for row in range(count+1):
        z=-height/2+height*row/count
        world.debug.draw_line(point(-width/2,z,0),point(width/2,z,0),.055,carla.Color(*bg),0,True)
    pixel=width/glyph['width_px']
    for row,start,end in glyph['spans']:
        z=height/2-(row+.5)*pixel
        world.debug.draw_line(point((start-glyph['width_px']/2)*pixel,z,.025),
                              point((end-glyph['width_px']/2)*pixel,z,.025),
                              pixel*1.05,carla.Color(*fg),0,True)
    return dict(text=glyph['text'],center=center,normal=normal,width_m=width,source='3D 디버그 선 한글 간판; 시각 전용')


def capture(world,out,name,transform):
    world.get_spectator().set_transform(transform)
    bp=world.get_blueprint_library().find('sensor.camera.rgb')
    for k,v in dict(image_size_x='960',image_size_y='640',sensor_tick='.2').items():bp.set_attribute(k,v)
    q=queue.Queue(maxsize=2);sensor=world.spawn_actor(bp,transform)
    try:
        sensor.listen(lambda im:q.put_nowait(im) if not q.full() else None)
        end=time.monotonic()+3;image=None
        while time.monotonic()<end:image=q.get(timeout=2)
        image.save_to_disk(str(out/(name+'.png')))
    finally:
        sensor.stop();sid=sensor.id
        if not sensor.destroy():raise RuntimeError('촬영 센서 제거 실패')
        world.wait_for_tick(5)
        if world.get_snapshot().find(sid) is not None:raise RuntimeError('촬영 센서 잔류')


def run(out,config):
    out.mkdir(parents=True,exist_ok=False)
    cfg=json.loads(config.read_text());c=carla.Client('localhost',2000);c.set_timeout(120);w=c.get_world()
    actors=w.get_actors()
    if w.get_settings().synchronous_mode or any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in actors):raise RuntimeError('실행 중인 시험 존재')
    if any(a.type_id.startswith('static.prop.') and not a.attributes.get('role_name','').startswith('yongam_scenery_') for a in actors):raise RuntimeError('다른 작업의 배경 객체 존재')
    text=(ROOT/cfg.get('map_file','maps/yongam-v1/yongam_map.xodr')).read_text()
    result=dict(status='구성 중',actors=[],errors=[],reference='사용자가 제공한 한국 상가 교차로 사진의 분위기',
        xodr_sha256=hashlib.sha256(text.encode()).hexdigest(),config=cfg,
        limitations='한국 간판/실측 외벽 재현 아님. 배경 변경 후 가림·센서 성능 재검증 필요',
        replaced_scenery_ids=[a.id for a in actors if a.attributes.get('role_name','').startswith('yongam_scenery_')])
    params=dict(load_map.GEN_PARAMS);params['wall_height']=.15
    result['generation_parameters']=params
    w=c.generate_opendrive_world(text,carla.OpendriveGenerationParameters(**params));w.wait_for_tick(20)
    if cfg.get('elevation_aware'):
        from yongam_scene_height import HeightWorld
        w=HeightWorld(w)
    weather=carla.WeatherParameters(cloudiness=35,precipitation=0,wetness=0,wind_intensity=5,
        sun_azimuth_angle=120,sun_altitude_angle=55,fog_density=0,fog_distance=1000,fog_falloff=0)
    w.set_weather(weather)
    load_map.WHITE=carla.Color(1,1,1);load_map.YELLOW=carla.Color(1,1,0)
    result['paint_calls']=load_map.paint_markings(w,text,clear_ranges=cfg.get('marking_clear_ranges'))

    def mesh(asset,scale,role,transform=None):
        bp=w.get_blueprint_library().find('static.prop.mesh')
        bp.set_attribute('mesh_path',asset);bp.set_attribute('scale',str(scale));bp.set_attribute('mass','0');bp.set_attribute('role_name','yongam_scenery_'+role)
        actor=w.spawn_actor(bp,transform or carla.Transform(carla.Location(z=100)))
        w.wait_for_tick(5)
        return actor

    def place(actor,cx,cy,yaw,ground_z,kind,asset):
        if cfg.get('elevation_aware'):
            from yongam_scene_height import surface
            ground_z+=surface(w.get_map(),cx,cy)
        # 바운딩 박스는 yaw=0에서 읽는다. 0.9.15의 회전된 prop bbox 문제를 피한다.
        box=actor.bounding_box;ex,ey,ez=box.extent.x,box.extent.y,box.extent.z
        scale=float(actor.attributes.get('scale','1')) if actor.type_id=='static.prop.mesh' else 1.
        ox,oy,oz=mesh_offset(box,scale)
        angle=math.radians(yaw);cc,ss=math.cos(angle),math.sin(angle)
        wx,wy=abs(cc)*ex+abs(ss)*ey,abs(ss)*ex+abs(cc)*ey
        tr=carla.Transform(carla.Location(x=cx-ox*cc+oy*ss,y=cy-ox*ss-oy*cc,z=ground_z-oz+ez),carla.Rotation(yaw=yaw))
        # static.prop.mesh에는 생성 후 set_transform이 적용되지 않는 것을 실제 확인.
        # 치수 확인용 객체를 제거하고 최종 좌표에 바로 생성한다.
        bp=w.get_blueprint_library().find(actor.type_id)
        for key in ('mesh_path','scale','mass','role_name'):
            if bp.has_attribute(key) and key in actor.attributes:bp.set_attribute(key,actor.attributes[key])
        old_id=actor.id
        if not actor.destroy():raise RuntimeError('치수 확인 객체 제거 실패')
        w.wait_for_tick(5)
        if w.get_snapshot().find(old_id) is not None:raise RuntimeError('치수 확인 객체 잔류')
        render_before=set(w.get_names_of_all_objects())
        placed=w.spawn_actor(bp,tr);w.wait_for_tick(5)
        actual=placed.get_transform()
        if actual.location.distance(tr.location)>.02:raise RuntimeError('실제 배치 좌표 불일치')
        item=dict(id=placed.id,kind=kind,asset=asset,center=[cx,cy],yaw=yaw,
            transform=dict(x=tr.location.x,y=tr.location.y,z=tr.location.z),
            actual_transform=dict(x=actual.location.x,y=actual.location.y,z=actual.location.z),
            half_size_xy=[wx,wy],height_m=2*ez,normalized_box=dict(extent=[ex,ey,ez],offset=[ox,oy,oz]))
        item['scale']=scale
        item['expected_visual_bottom_z']=tr.location.z+oz-ez
        item['render_objects']=sorted(set(w.get_names_of_all_objects())-render_before)
        result['actors'].append(item)
        return wx,wy

    names_before=set(w.get_names_of_all_objects())
    ground_z=cfg.get('ground_z',-.12)
    ground_asset=cfg.get('ground_asset','/Engine/BasicShapes/Plane.Plane')
    ground_scale=cfg.get('ground_scale',2000)
    # 콘크리트 판에는 두께가 있다. 설정 높이는 판의 윗면으로 유지한다.
    # 가장 낮은 도로보다 아래에 두어 경사 도로/보도를 덮지 않는다.
    ground_origin_z=ground_z
    if cfg.get('ground_asset'):
        probe=mesh(ground_asset,ground_scale,'ground_size')
        _,_,oz=mesh_offset(probe.bounding_box,ground_scale)
        ground_origin_z=ground_z-oz-probe.bounding_box.extent.z
        if not probe.destroy():raise RuntimeError('바닥 치수 확인 객체 제거 실패')
        w.wait_for_tick(5)
    ground=mesh(ground_asset,ground_scale,'ground',carla.Transform(carla.Location(x=0,y=-20,z=ground_origin_z)))
    if cfg.get('ground_visual_only'):
        # 확대된 자산의 간소화 충돌체는 시각 면보다 위로 돌출한다.
        # 배경 판은 장식만 담당하고 실제 도로/보도 충돌체를 사용한다.
        ground.set_collisions(False)
    result['actors'].append(dict(id=ground.id,kind='ground',asset=ground_asset,scale=ground_scale,z=ground_origin_z,top_z=ground_z,
        visual_only=cfg.get('ground_visual_only',False)))
    names_after=set(w.get_names_of_all_objects())
    result['ground_texture_objects']=sorted(names_after-names_before)
    texture=carla.TextureColor(8,8)
    for x in range(8):
        for y in range(8):texture.set(x,y,carla.Color(125+(x+y)%3,128+(x+y)%3,124+(x+y)%3,255))
    for name in names_after-names_before:w.apply_color_texture_to_object(name,carla.MaterialParameter.Diffuse,texture)

    # 보도 뒤에 건물의 실제 외곽을 맞춘다. 주차/보행 위험 장면을 위한 차도는 비운다.
    if cfg.get('layout')=='korean-shops':
        specs=cfg['building_mix']
        for sy in (-1,1):
            for sx in (-1,1):
                edge=8.
                variant=(0 if sx<0 else 1)+(0 if sy<0 else 2)
                for index in range(8):
                    spec=specs[(index+variant if cfg.get('varied_sides') else index)%len(specs)]
                    factor=[.96,1.03,1.,.94][variant] if cfg.get('varied_sides') else 1.
                    asset=spec['asset'];a=mesh(asset,spec['scale']*factor,'commercial')
                    ex,ey=a.bounding_box.extent.x,a.bounding_box.extent.y
                    if edge+2*ex>114:
                        a.destroy();w.wait_for_tick(5);break
                    place(a,sx*(edge+ex),sy*(11+ey),0 if sy<0 else 180,.15,'commercial',asset)
                    edge+=2*ex+3
        # 남북 접근로도 양쪽을 채우되 남쪽 순환도로와 중앙 횡단보도는 비운다.
        for sx in (-1,1):
            for y in cfg.get('approach_stations',[-58,-45,45,58]):
                spec=cfg.get('approach_building',specs[0]);asset=spec['asset'];a=mesh(asset,spec['scale'],'commercial')
                ex,ey=a.bounding_box.extent.x,a.bounding_box.extent.y
                place(a,sx*(8+cfg.get('approach_setback_m',0.)+ey),y,-90 if sx<0 else 90,.15,'commercial',asset)
        glyphs=json.loads((ROOT/'maps/yongam-v1/signs/text-spans.json').read_text())
        result['shop_signs']=[];result['facade_refurbishment']=[]
        buildings=[a for a in result['actors'] if a['kind']=='commercial']
        paint_texture=None
        if cfg.get('neutral_texture'):
            paint_texture=carla.TextureColor(8,8)
            for px in range(8):
                for py in range(8):paint_texture.set(px,py,carla.Color(175,181,185,255))
        for index,item in enumerate(buildings):
            x,y=item['center'];ex,ey=item['half_size_xy']
            sign_base=(index*5+(1 if x>0 else 0)+(3 if y>0 else 0)) if cfg.get('varied_sides') else index*2
            is_ns=abs(item['yaw'])==90
            normal=(-1 if x>0 else 1,0) if is_ns else (0,-1 if y>0 else 1)
            face=[x+normal[0]*(ex+.13),y+normal[1]*(ey+.13)]
            width=min(9,(2*ey if is_ns else 2*ex)-1)
            if cfg.get('refurbish'):
                if paint_texture is not None:
                    for render_name in item['render_objects']:
                        w.apply_color_texture_to_object(render_name,carla.MaterialParameter.Diffuse,paint_texture)
                primary_width=2*ey if is_ns else 2*ex
                result['facade_refurbishment'].append(paint_clean_facade(w,face,normal,primary_width,item['height_m'],paint_texture is None))
                side_normal=(0,-1 if y>0 else 1) if is_ns else (-1 if x>0 else 1,0)
                side_face=[x+side_normal[0]*(ex+.13),y+side_normal[1]*(ey+.13)]
                side_width=2*ex if is_ns else 2*ey
                result['facade_refurbishment'].append(paint_clean_facade(w,side_face,side_normal,side_width,item['height_m'],paint_texture is None))
            if cfg.get('side_signs',cfg.get('refurbish')):
                side_normal=(0,-1 if y>0 else 1) if is_ns else (-1 if x>0 else 1,0)
                side_face=[x+side_normal[0]*(ex+.13),y+side_normal[1]*(ey+.13)]
                side_width=2*ex if is_ns else 2*ey
                which=(sign_base+4)%len(glyphs)
                result['shop_signs'].append(paint_shop_sign(w,glyphs[which],[side_face[0],side_face[1],3.1],side_normal,min(9,side_width-1),which))
                # 옆면 출입문은 윤곽만 표시하여 원래 외벽과 창문을 가리지 않는다.
                nx,ny=side_normal;hx,hy=ny,-nx
                def dp(u,z):return carla.Location(x=side_face[0]+nx*.05+hx*u,y=side_face[1]+ny*.05+hy*u,z=z)
                door=[dp(-.6,.18),dp(-.6,2.45),dp(.6,2.45),dp(.6,.18)]
                for aa,bb in zip(door,door[1:]):w.debug.draw_line(aa,bb,.045,carla.Color(0,0,0),0,True)
                w.debug.draw_line(dp(.4,1),dp(.4,1.3),.045,carla.Color(1,1,1),0,True)
            for level in range(2 if item['height_m']<10.5 else 3):
                which=(sign_base+level)%len(glyphs)
                center=[face[0],face[1],2.8+level*3.1]
                result['shop_signs'].append(paint_shop_sign(w,glyphs[which],center,normal,width,which))
    else:
        for sy in (-1,1):
            for sx in (-1,1):
                spec=cfg['corner_glass'] if sx*sy>0 else cfg['corner_midrise']
                asset=spec['asset'];a=mesh(asset,spec['scale'],'commercial')
                box=a.bounding_box;ex,ey=box.extent.x,box.extent.y
                cx=sx*(8+ex);cy=sy*(11+ey)
                place(a,cx,cy,0 if sy<0 else 180,.15,'commercial',asset)
            for x in (-66,-99,66,99):
                spec=cfg['street_midrise'];asset=spec['asset'];a=mesh(asset,spec['scale'],'commercial')
                ex,ey=a.bounding_box.extent.x,a.bounding_box.extent.y
                if abs(x)+ex>115:
                    a.destroy();w.wait_for_tick(5);continue
                place(a,x,sy*(11+ey),0 if sy<0 else 180,.15,'commercial',asset)

    tree_asset=cfg.get('tree_asset','/Game/Carla/Static/Vegetation/Trees/SM_TreePine_3.SM_TreePine_3')
    for x in (-32,-52,-78,-106,32,52,78,106):
        for sy in (-1,1):
            a=mesh(tree_asset,cfg.get('tree_scale',.55),'tree')
            place(a,x,sy*9.1,0,.15,'tree',tree_asset)
    for bpname,x,y,yaw in [('static.prop.bench01',-42,-9.1,0),('static.prop.bench01',42,9.1,180),
                          ('static.prop.trashcan01',-44,-9.1,0),('static.prop.trashcan01',44,9.1,0)]:
        bp=w.get_blueprint_library().find(bpname);bp.set_attribute('role_name','yongam_scenery_street_furniture')
        a=w.spawn_actor(bp,carla.Transform(carla.Location(z=100)));w.wait_for_tick(5)
        place(a,x,y,yaw,.15,'street_furniture',bpname)
    # 건물의 직사각 외곽이 중앙 접근 차도와 겹치지 않는지 확인한다.
    bad=[]
    for item in result['actors']:
        if item['kind'] not in ('commercial','tree','street_furniture'):continue
        x,y=item['center'];ex,ey=item['half_size_xy']
        if abs(y)-ey<6.7 or (item['kind']=='commercial' and abs(x)-ex<5.9):bad.append(item['id'])
    result['road_overlap_ids']=bad
    if bad:result['errors'].append('배경 차도 중첩 검사 실패')
    if cfg.get('audit_approach_footprints'):
        audit=[];m=w.get_map()
        for item in result['actors']:
            if item['kind']!='commercial' or abs(item['yaw'])!=90:continue
            x,y=item['center'];ex,ey=item['normalized_box']['extent'][:2];a=math.radians(item['yaw']);cc,ss=math.cos(a),math.sin(a)
            # 바닥 둘레뿐 아니라 내부도 검사: 시작 동서 도로와의 겹침을 놓치지 않는다.
            ex+=.3;ey+=.3;nu,nv=math.ceil(2*ex/.75),math.ceil(2*ey/.75);hits=[]
            for i in range(nu+1):
                for j in range(nv+1):
                    u=-ex+2*ex*i/nu;v=-ey+2*ey*j/nv;xx=x+u*cc-v*ss;yy=y+u*ss+v*cc
                    wp=m.get_waypoint(carla.Location(x=xx,y=yy),False,carla.LaneType.Driving|carla.LaneType.Sidewalk|carla.LaneType.Parking)
                    if wp:hits.append(dict(x=xx,y=yy,road=wp.road_id,lane=wp.lane_id))
            audit.append(dict(id=item['id'],center=[x,y],overlap_samples=len(hits),examples=hits[:3]))
        result['approach_footprint_audit']=audit
        if any(a['overlap_samples'] for a in audit):
            result['errors'].append('남북 상가 바닥이 차도/보도/주차면과 겹침')
            (out/'manifest.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
            raise RuntimeError(result['errors'][-1])
    if cfg.get('outer_environment'):
        from yongam_outer_scenery import install as install_outer
        result['outer_environment']=install_outer(w,c,cfg,mesh,place,paint_shop_sign,existing=result['actors'])
    if cfg.get('pedestrian_environment'):
        from yongam_sidewalks import install
        result['pedestrian_environment']=install(w,c)
    if cfg.get('t_crosswalks'):
        from yongam_t_crosswalks import paint_crosswalks
        result['t_crosswalks']=paint_crosswalks(w)
    if cfg.get('direction_markings'):
        from yongam_direction_markings import paint
        result['direction_markings']=paint(w,ROOT/cfg['direction_markings'])
    result['status']='도시형 배경 구성 완료' if not result['errors'] else '검증 실패'
    result['total_actor_count']=len(result['actors'])+len(result.get('pedestrian_environment',{}).get('objects',[]))+len(result.get('outer_environment',{}).get('objects',[]))
    result['position_audit']='배율 적용 중심 오프셋 계산, 최종 위치 직접 생성 후 실제 좌표 확인'
    (out/'manifest.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    (out/'executed_yongam_urban_scene.py').write_bytes(Path(__file__).read_bytes())
    if cfg.get('t_crosswalks'):
        (out/'executed_yongam_t_crosswalks.py').write_bytes((ROOT/'scripts/yongam_t_crosswalks.py').read_bytes())
    if cfg.get('direction_markings'):
        (out/'executed_yongam_direction_markings.py').write_bytes((ROOT/'scripts/yongam_direction_markings.py').read_bytes())
    if cfg.get('outer_environment'):(out/'executed_yongam_outer_scenery.py').write_bytes((ROOT/'scripts/yongam_outer_scenery.py').read_bytes())
    if cfg.get('pedestrian_environment'):(out/'executed_yongam_sidewalks.py').write_bytes((ROOT/'scripts/yongam_sidewalks.py').read_bytes())
    (out/'scene-config.json').write_text(config.read_text())
    (out/'executed-map.xodr').write_text(text)
    views=[('approach',carla.Transform(carla.Location(x=1.65,y=29,z=5),carla.Rotation(pitch=-8,yaw=-90))),
           ('junction',carla.Transform(carla.Location(x=2,y=11,z=3),carla.Rotation(pitch=-3,yaw=-100))),
           ('west-street',carla.Transform(carla.Location(x=-16,y=-1.65,z=5),carla.Rotation(pitch=-8,yaw=180))),
           ('overview',carla.Transform(carla.Location(x=-45,y=40,z=65),carla.Rotation(pitch=-48,yaw=-30)))]
    for name,tr in views:capture(w,out,name,tr)
    w.get_spectator().set_transform(views[0][1])
    print(result['status'],'객체',result['total_actor_count'],'차도 중첩',bad,'결과',out,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--config',type=Path,required=True)
    args=p.parse_args();run(args.output,args.config)
