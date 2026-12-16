"""외곽 주행 구간 상가·가로수·낮은 식재·벤치·점자 보행로 배치.

시연용 분위기이며 한국 보도 시설 기준을 충족했다고 인증하는 도구가 아니다.
"""
import json
import math
from pathlib import Path
import carla
from yongam_parking import ParkingSurface
from yongam_routes import rectangle
from t_junction_fixture import polygon_distance


def install(world,client,cfg,mesh,place,sign,existing=()):
    m=world.get_map();surface=ParkingSurface(m);objects=[];buildings=[]
    dims=json.loads((Path(__file__).resolve().parents[1]/'maps/yongam-sidewalk-v1/landscape-assets.json').read_text())
    hedge=next(d for d in dims if 'SM_hedge_T03_24' in d['asset']);tree=next(d for d in dims if 'SM_Maple_S_v7' in d['asset'])
    glyphs=json.loads((Path(__file__).resolve().parents[1]/'maps/yongam-v1/signs/text-spans.json').read_text())
    custom_glyphs=None;custom_signs=[]
    if cfg.get('outer_road8_signs'):
        custom_glyphs=json.loads((Path(__file__).resolve().parents[1]/cfg['outer_road8_signs']).read_text())
        names=[g['text'] for g in custom_glyphs]
        if len(names)!=len(set(names)):raise ValueError('외곽 상호 중복')
    def road_sign(rid,glyph,center,normal,width,index):
        if rid==8 and custom_glyphs is not None:
            n=len(custom_signs)
            if n>=len(custom_glyphs):raise RuntimeError('외곽 전용 상호 수가 부족함')
            record=sign(world,custom_glyphs[n],center,normal,width,(n+1)%8)
            custom_signs.append(record);return record
        return sign(world,glyph,center,normal,width,index)
    def point(rid,lane,s,offset):
        t=m.get_waypoint_xodr(rid,lane,s).transform;a=math.radians(t.rotation.yaw)
        return t.location.x-math.sin(a)*offset,t.location.y+math.cos(a)*offset,t.rotation.yaw
    def park_width(rid,lane,s):return surface.width(s) if rid==8 and lane==1 else 0.
    occupied=[rectangle(dict(x=a['center'][0],y=a['center'][1],yaw=a['yaw']),a['normalized_box']['extent'][:2]) for a in existing if a['kind']=='commercial']
    reserved = [rectangle(dict(x=(x0+x1)/2, y=(y0+y1)/2, yaw=0), ((x1-x0)/2, (y1-y0)/2))
                for x0, y0, x1, y1 in cfg.get('outer_reserved_areas', ())]
    skipped=[]
    # 보행/차도와 분리한 바깥 면에 실제 건물을 생성한다.
    start_stations=cfg.get('outer_start_stations',([25.,50.] if cfg.get('west_frontage') else [])+[85.,110.,135.,158.])
    for rid,stations in [(5,start_stations),(8,[25.,50.,75.,100.,145.])]:
        for lane in (-1,1):
            for index,ss in enumerate(stations):
                spec=dict(cfg['building_mix'][(index+(0 if lane<0 else 1))%len(cfg['building_mix'])])
                if rid==8 and lane==-1:spec['scale']*=cfg.get('parking_left_building_scale_factor',1.)
                a=mesh(spec['asset'],spec['scale'],'outer_commercial')
                ex,ey=a.bounding_box.extent.x,a.bounding_box.extent.y
                x,y,yaw=point(rid,lane,ss,1.65+park_width(rid,lane,ss)+4.+1.2+ey)
                # 계획한 외곽에서 기존 도로/보도와 겹치는 후보는 배치하지 않는다.
                rad=math.radians(yaw);co,si=math.cos(rad),math.sin(rad)
                body=rectangle(dict(x=x,y=y,yaw=yaw),(ex,ey))
                if any(polygon_distance(body, area) < .20 for area in reserved):
                    skipped.append(dict(road=rid, lane=lane, s=ss, reason='지하 주차층과 겹치는 지상 상가'))
                    a.destroy()
                    world.wait_for_tick(5)
                    continue
                if rid==5 and cfg.get('outer_building_gap_m') and any(polygon_distance(body,p)<cfg['outer_building_gap_m'] for p in occupied):
                    skipped.append(dict(road=rid,lane=lane,s=ss,reason='기존 상가와2m 이격 미달'));a.destroy();world.wait_for_tick(5);continue
                if rid==8 and lane==-1 and cfg.get('parking_left_building_gap_m') and any(polygon_distance(body,p)<cfg['parking_left_building_gap_m'] for p in occupied):
                    skipped.append(dict(road=rid,lane=lane,s=ss,reason='주차 구간 왼쪽 상가 최소 간격 미달'));a.destroy();world.wait_for_tick(5);continue
                samples=[(x+u*co-v*si,y+u*si+v*co) for u in (-ex,0,ex) for v in (-ey,0,ey)]
                if any(m.get_waypoint(carla.Location(x=xx,y=yy,z=0),project_to_road=False,lane_type=carla.LaneType.Driving|carla.LaneType.Sidewalk|carla.LaneType.Parking) for xx,yy in samples):
                    a.destroy();world.wait_for_tick(5);continue
                minimum_gap=min((polygon_distance(body,p) for p in occupied),default=None)
                place(a,x,y,yaw,.15,'outer_commercial',spec['asset']);buildings.append(dict(road=rid,lane=lane,s=ss,center=[x,y],half_extents=[ex,ey],yaw=yaw,minimum_existing_building_gap_m=minimum_gap))
                occupied.append(body)
                nx,ny=math.sin(rad),-math.cos(rad);front=[x+nx*(ey+.15),y+ny*(ey+.15)]
                for floor in range(2):
                    i=(index*5+(4 if lane>0 else 0)+floor+rid)%len(glyphs)
                    road_sign(rid,glyphs[i],[front[0],front[1],2.8+3.1*floor],(nx,ny),min(8.5,2*ex-1),i)
    if cfg.get('west_frontage'):
        # 서쪽 도로 진행 정면을 채우되 외곽 T 교차로의 보도/차도를 침범하지 않는다.
        spec=cfg['building_mix'][2];a=mesh(spec['asset'],spec['scale'],'west_frontage')
        ex,ey=a.bounding_box.extent.x,a.bounding_box.extent.y;x,y,yaw=-138.-ey,0.,90.
        samples=[(x-v,y+u) for u in (-ex,0,ex) for v in (-ey,0,ey)]
        if any(m.get_waypoint(carla.Location(x=xx,y=yy),False,carla.LaneType.Driving|carla.LaneType.Sidewalk|carla.LaneType.Parking) for xx,yy in samples):
            a.destroy();world.wait_for_tick(5);raise RuntimeError('서쪽 정면 건물 배치가 도로/보도와 겹침')
        place(a,x,y,yaw,.15,'west_frontage',spec['asset']);buildings.append(dict(road=4,center=[x,y],kind='west_frontage'))
        for floor,i in enumerate((10,4)):sign(world,glyphs[i],[x+ey+.15,y,2.8+3.1*floor],(1.,0.),min(8.5,2*ex-1),i)
    if cfg.get('west_straight_buildings'):
        # 동서 왕복4차로의 바깥 차로를 기준으로 보도 뒤에 배치한다.
        for lane in (-2,2):
            for index,ss in enumerate((68.,96.)):
                spec=dict(cfg['building_mix'][2] if index==0 else cfg['building_mix'][0])
                if index==1:spec['scale']=.6
                a=mesh(spec['asset'],spec['scale'],'west_straight_commercial');ex,ey=a.bounding_box.extent.x,a.bounding_box.extent.y
                x,y,yaw=point(4,lane,ss,1.65+4.+.6+ey);rad=math.radians(yaw)
                body=rectangle(dict(x=x,y=y,yaw=yaw),(ex,ey))
                if any(polygon_distance(body,p)<2. for p in occupied):
                    skipped.append(dict(road=4,lane=lane,s=ss,reason='상가 간격2m 미달'));a.destroy();world.wait_for_tick(5);continue
                samples=body+[(x,y)]
                if any(m.get_waypoint(carla.Location(x=xx,y=yy),False,carla.LaneType.Driving|carla.LaneType.Sidewalk|carla.LaneType.Parking) for xx,yy in samples):
                    a.destroy();world.wait_for_tick(5);raise RuntimeError('서쪽 직선 상가의 도로/보도 중첩')
                place(a,x,y,yaw,.15,'west_straight_commercial',spec['asset']);occupied.append(body)
                buildings.append(dict(road=4,lane=lane,s=ss,center=[x,y],kind='west_straight_commercial'))
                nx,ny=math.sin(rad),-math.cos(rad)
                names=(11,9) if lane<0 else (2,7)
                for floor,i in enumerate(names):sign(world,glyphs[i],[x+nx*(ey+.15),y+ny*(ey+.15),2.8+3.1*floor],(nx,ny),min(8.,2*ex-1),i)
    for index,spec in enumerate(cfg.get('outer_extra_buildings',[])):
        rid,lane,ss=spec['road'],spec['lane'],spec['s']
        asset=cfg['building_mix'][2]['asset'];a=mesh(asset,spec.get('scale',.35),'outer_extra_commercial')
        ex,ey=a.bounding_box.extent.x,a.bounding_box.extent.y;found=None
        for step in range(17):
            setback=1.+step*1.5
            x,y,yaw=point(rid,lane,ss,1.65+park_width(rid,lane,ss)+4.+setback+ey)
            rad=math.radians(yaw);co,si=math.cos(rad),math.sin(rad)
            body=rectangle(dict(x=x,y=y,yaw=yaw),(ex+.3,ey+.3))
            if any(polygon_distance(body, area) < .20 for area in reserved):
                continue
            minimum_gap=cfg.get('parking_left_building_gap_m',2.) if rid==8 and lane==-1 else 2.
            if any(polygon_distance(body,p)<minimum_gap for p in occupied):continue
            # 모서리9점만으로 놓치던 곡선 보도와의 겹침을1m 이하 격자로 확인한다.
            nu,nv=math.ceil(2*(ex+.3)),math.ceil(2*(ey+.3))
            samples=[(x+u*co-v*si,y+u*si+v*co) for u in [-ex-.3+2*(ex+.3)*i/nu for i in range(nu+1)] for v in [-ey-.3+2*(ey+.3)*i/nv for i in range(nv+1)]]
            if any(m.get_waypoint(carla.Location(x=xx,y=yy),False,carla.LaneType.Driving|carla.LaneType.Sidewalk|carla.LaneType.Parking) for xx,yy in samples):continue
            found=(x,y,yaw,body,setback);break
        if found is None:
            skipped.append(dict(road=rid,lane=lane,s=ss,reason='추가 상가의 보도/도로/기존 건물 이격 미확보'));a.destroy();world.wait_for_tick(5);continue
        x,y,yaw,body,setback=found;place(a,x,y,yaw,.15,'outer_extra_commercial',asset);occupied.append(body)
        buildings.append(dict(road=rid,lane=lane,s=ss,center=[x,y],kind='outer_extra_commercial',setback_m=setback,footprint_grid_clear=True))
        rad=math.radians(yaw);nx,ny=math.sin(rad),-math.cos(rad)
        for floor in range(2):
            i=(index*3+floor+3)%len(glyphs)
            road_sign(rid,glyphs[i],[x+nx*(ey+.15),y+ny*(ey+.15),2.4+2.7*floor],(nx,ny),min(6.,2*ex-1),i)
    commands=[];records=[]
    for rid,stations in [(5,range(78,160,12)),(8,range(20,159,12))]:
        for lane in (-1,1):
            for index,ss in enumerate(stations):
                if rid==8 and (110<ss<135 or (lane==1 and 42<ss<103)):continue
                for d,scale,offset,kind in [(hedge,.22,.75,'hedge')]+([(tree,.65,1.1,'tree')] if index%2==0 else []):
                    x,y,yaw=point(rid,lane,float(ss),1.65+park_width(rid,lane,ss)+offset)
                    co,si=math.cos(math.radians(yaw)),math.sin(math.radians(yaw));ox,oy,oz=[v*scale for v in d['offset']];ez=d['extent'][2]*scale
                    z=m.get_waypoint_xodr(rid,lane,ss).transform.location.z
                    tr=carla.Transform(carla.Location(x=x-ox*co+oy*si,y=y-ox*si-oy*co,z=z+.15-oz+ez),carla.Rotation(yaw=yaw))
                    bp=world.get_blueprint_library().find('static.prop.mesh');bp.set_attribute('mesh_path',d['asset']);bp.set_attribute('scale',str(scale));bp.set_attribute('mass','0');bp.set_attribute('role_name','yongam_scenery_outer_'+kind)
                    commands.append(carla.command.SpawnActor(bp,tr));records.append(dict(kind=kind,road=rid,lane=lane,s=ss,center=[x,y],asset=d['asset']))
    replies=client.apply_batch_sync(commands,False);world.wait_for_tick(5)
    for rec,r in zip(records,replies):
        if r.has_error():raise RuntimeError('외곽 식재 생성 실패: '+r.error)
        rec['id']=r.actor_id;objects.append(rec)
    for rid,lane,ss in [(5,-1,112.),(5,1,135.),(8,-1,50.)]:
        x,y,yaw=point(rid,lane,ss,1.65+park_width(rid,lane,ss)+3.5)
        bp=world.get_blueprint_library().find('static.prop.bench01');bp.set_attribute('role_name','yongam_scenery_outer_bench')
        a=world.spawn_actor(bp,carla.Transform(carla.Location(z=100)));world.wait_for_tick(5)
        place(a,x,y,yaw,.15,'outer_bench','static.prop.bench01')
    # 연석 경계·회색 보도 줄눈과 짧은 점자 블록으로 차도와 구분한다.
    draws=0
    for rid,start,end in [(5,70.,162.),(8,18.,160.)]:
        for lane in (-1,1):
            previous={}
            for i in range(int((end-start)/.75)+1):
                ss=start+i*.75;edge=1.65+park_width(rid,lane,ss)
                for offset in (0.,.5,1.,1.5,2.,2.5,3.,3.5,4.):
                    x,y,_=point(rid,lane,ss,edge+offset)
                    if offset in previous:
                        px,py=previous[offset]
                        world.debug.draw_line(carla.Location(x=px,y=py,z=.16),carla.Location(x=x,y=y,z=.16),.025 if offset==0 else .003,carla.Color(0,0,0),0,True);draws+=1
                        if offset==0:
                            world.debug.draw_line(carla.Location(x=px,y=py,z=.075),carla.Location(x=x,y=y,z=.075),.035,carla.Color(0,0,0),0,True)
                    previous[offset]=(x,y)
                x,y,_=point(rid,lane,ss,edge+.08);xx,yy,_=point(rid,lane,ss,edge+3.95)
                world.debug.draw_line(carla.Location(x=x,y=y,z=.168),carla.Location(x=xx,y=yy,z=.168),.003,carla.Color(0,0,0),0,True);draws+=1
            for i in range(int((end-start)/.42)):
                ss=start+i*.42
                for offset in (-.10,0,.10):
                    x,y,_=point(rid,lane,ss,1.65+park_width(rid,lane,ss)+2.5+offset)
                    xx,yy,_=point(rid,lane,ss+.30,1.65+park_width(rid,lane,ss+.30)+2.5+offset)
                    world.debug.draw_line(carla.Location(x=x,y=y,z=.181),carla.Location(x=xx,y=yy,z=.181),.032,carla.Color(1,1,0),0,True);draws+=1
    if cfg.get('parking_edge_line'):
        # 사진의 갓길처럼 도로 진행 방향으로 이어지는 흰색 경계 실선. 사각 주차 칸 없음.
        for i in range(100):
            ss=45+i*.5
            x,y,_=point(8,1,ss,1.65);xx,yy,_=point(8,1,ss+.5,1.65)
            world.debug.draw_line(carla.Location(x=x,y=y,z=.035),carla.Location(x=xx,y=yy,z=.035),.065,carla.Color(1,1,1),0,True);draws+=1
    return dict(buildings=buildings,objects=objects,visual_lines=draws,walkway_width_m=4.,parking_entry_clear=True,skipped_buildings=skipped,custom_road8_signs=custom_signs,
        reference='서울시 가로 설계 자료의 보행공간/시설물 공간 분리 및 가로수·띠녹지·벤치 구성 참고. 규격 인증 아님')
