"""넓힌 실제 보도 위 포장 줄눈·점자블록 시각 표시와 횡단보도 기둥·일반 구간 식재 배치.

포장/점자 표시는 렌더 장식이며 물리 돌기나 차선 인식 데이터가 아니다.
보도 충돌 형상은 새 OpenDRIVE, 기둥과 식재는 실제 CARLA 메시를 사용한다.
"""
import math
import json
from pathlib import Path
import carla
from yongam_scene_height import surface


def install(world,client):
    m=world.get_map();draws=0;placed=[]
    def line(a,b,width=.005,color=(0,0,0),z=.172):
        nonlocal draws
        world.debug.draw_line(carla.Location(x=a[0],y=a[1],z=z),carla.Location(x=b[0],y=b[1],z=z),width,carla.Color(*color),0,True);draws+=1
    def rib(a,b):
        dx,dy=b[0]-a[0],b[1]-a[1];length=math.hypot(dx,dy);nx,ny=-dy/length,dx/length
        for offset in (-.12,-.06,0,.06,.12):line((a[0]+nx*offset,a[1]+ny*offset),(b[0]+nx*offset,b[1]+ny*offset),.043,(1,1,0),.181)
    def marks(start,end,spacing=.5):
        count=int(round((end-start)/spacing))
        return [start+i*spacing for i in range(count+1)]
    # 건물 앞면까지 이어지는 보도. 회색 기본 보도에 포장 줄눈을 표시한다.
    for sx in (-1,1):
        for sy in (-1,1):
            for x in marks(10.4,114.9):line((sx*x,sy*6.75),(sx*x,sy*10.95))
            for y in marks(6.75,10.75):line((sx*10.4,sy*y),(sx*114.9,sy*y))
            for y in marks(13.7,62.7):line((sx*3.45,sy*y),(sx*7.95,sy*y))
            for x in marks(3.45,7.95):line((sx*x,sy*13.7),(sx*x,sy*62.7))
            rib((sx*10.3,sy*8.2),(sx*114.8,sy*8.2))
            rib((sx*4.9,sy*13.6),(sx*4.9,sy*62.5))
            # 반경7m 연석 안쪽1.6m 위치를 따라 두 직선 보행로를 연결한다.
            for offset in (-.12,-.06,0,.06,.12):
                radius=5.4+offset
                pts=[(sx*(10.3-radius*math.cos(i*math.pi/80)),sy*(13.6-radius*math.sin(i*math.pi/80))) for i in range(41)]
                for a,b in zip(pts,pts[1:]):line(a,b,.043,(1,1,0),.181)
            # 횡단보도 끝의 경고 패드와 주 보행로 분기. 접근 통로에는 울타리 없음.
            rib((sx*4.9,sy*16.6),(sx*3.65,sy*16.6))
            rib((sx*13.3,sy*8.2),(sx*13.3,sy*6.95))
            for i in range(5):
                for j in range(9):
                    for x,y in [(sx*(3.5+i*.1),sy*(16.2+j*.1)),(sx*(12.9+j*.1),sy*(6.8+i*.1))]:
                        world.debug.draw_point(carla.Location(x=x,y=y,z=.185),.075,carla.Color(1,1,0),0,True);draws+=1
    # 모서리의 실제 Sidewalk 영역에서만 줄눈을 연장한다. 차도 위에 그리지 않는다.
    def is_walk(x,y):
        p=carla.Location(x=x,y=y,z=0)
        return m.get_waypoint(p,project_to_road=False,lane_type=carla.LaneType.Sidewalk) is not None and m.get_waypoint(p,project_to_road=False,lane_type=carla.LaneType.Driving) is None
    for sx in (-1,1):
        for sy in (-1,1):
            for x in marks(3.5,10.):
                run=None
                for y in [6.7+i*.1 for i in range(70)]:
                    if is_walk(sx*x,sy*y):
                        if run is None:run=y
                    elif run is not None:
                        if y-run>.12:line((sx*x,sy*run),(sx*x,sy*(y-.1)))
                        run=None
                if run is not None:line((sx*x,sy*run),(sx*x,sy*13.6))
            for y in marks(6.8,13.3):
                run=None
                for x in [3.4+i*.1 for i in range(70)]:
                    if is_walk(sx*x,sy*y):
                        if run is None:run=x
                    elif run is not None:
                        if x-run>.12:line((sx*run,sy*y),(sx*(x-.1),sy*y))
                        run=None
                if run is not None:line((sx*run,sy*y),(sx*10.3,sy*y))
    dimensions=json.loads((Path(__file__).resolve().parents[1]/'maps/yongam-sidewalk-v1/landscape-assets.json').read_text())
    by_asset={d['asset']:d for d in dimensions}
    specs=planned_objects();commands=[];records=[]
    for spec in specs:
        d=by_asset[spec['asset']];scale=spec['scale'];ex,ey,ez=[v*scale for v in d['extent']];ox,oy,oz=[v*scale for v in d['offset']]
        yaw=spec['yaw'];rad=math.radians(yaw);co,si=math.cos(rad),math.sin(rad);x,y=spec['center']
        tr=carla.Transform(carla.Location(x=x-ox*co+oy*si,y=y-ox*si-oy*co,z=surface(m,x,y)+.15-oz+ez),carla.Rotation(yaw=yaw))
        wx,wy=abs(co)*ex+abs(si)*ey,abs(si)*ex+abs(co)*ey
        if (spec['kind']!='tree' and ((abs(y)<13.6 and abs(y)-wy<6.65) or (abs(x)<10.3 and abs(x)-wx<3.35))):raise RuntimeError('보행 시설 차도 침범 계획 검출')
        bp=world.get_blueprint_library().find('static.prop.mesh');bp.set_attribute('mesh_path',spec['asset']);bp.set_attribute('scale',str(scale));bp.set_attribute('mass','0');bp.set_attribute('role_name','yongam_scenery_sidewalk_'+spec['kind'])
        commands.append(carla.command.SpawnActor(bp,tr));records.append(dict(**spec,transform=dict(x=tr.location.x,y=tr.location.y,z=tr.location.z),half_size_xy=[wx,wy],height_m=ez*2))
    responses=client.apply_batch_sync(commands,False);world.wait_for_tick(5)
    for item,response in zip(records,responses):
        if response.has_error():raise RuntimeError('보행 시설 생성 실패: '+response.error)
        item['id']=response.actor_id;actual=world.get_actor(response.actor_id).get_transform().location
        if math.dist([actual.x,actual.y,actual.z],list(item['transform'].values()))>.03:raise RuntimeError('보행 시설 실제 좌표 불일치')
        placed.append(item)
    return dict(status='넓은 보도·점자 표시·횡단보도 기둥·일반 구간 낮은 식재',visual_draw_calls=draws,objects=placed,
        bollard_count=sum(p['kind']=='bollard' for p in placed),plant_count=sum(p['kind'] in ('hedge','grass','tree') for p in placed),fence_count=0,
        crosswalk_openings='점자 경고 패드 정면은 비우고 착지 구간 양옆과 모서리에 기둥 배치',
        pedestrian_opening='서쪽 x=-67.5m 주변에 식재를 두지 않아 출현·횡단 통로 유지',
        limitations='줄눈/점자표시는 시각 장식. 기둥과 식재는 실제 메시이며 접근성 규격 인증이나 실측 복제가 아니다.')


def planned_objects():
    result=[]
    def add(kind,path,scale,x,y,yaw=0.):
        result.append(dict(kind=kind,asset=path,scale=scale,center=[x,y],yaw=yaw))
    bollard='/Game/Carla/Static/Pole/SM_Lights/SM_Bollard01.SM_Bollard01'
    hedge='/Game/Carla/Static/Vegetation/Unique/SM_hedge_T03_24.SM_hedge_T03_24'
    grass='/Game/Carla/Static/Vegetation/Grass/SM_Grass.SM_Grass'
    tree='/Game/Carla/Static/Vegetation/Trees/SM_Maple_S_v7.SM_Maple_S_v7'
    for sx in (-1,1):
        for sy in (-1,1):
            # 횡단보도 중앙의 점자 경고 패드와 진입 폭은 유지한다.
            for y in (15.,18.2):add('bollard',bollard,1.25,sx*3.8,sy*y)
            for x in (11.7,14.9):add('bollard',bollard,1.25,sx*x,sy*7.1)
            for angle in (20,45,70):
                a=math.radians(angle);add('bollard',bollard,1.25,sx*(10.3-6.5*math.cos(a)),sy*(13.6-6.5*math.sin(a)))
            # 관목 약0.49m, 풀 약0.28m. 보행로 및 횡단보도에서 떨어진 식재 띠.
            for station in (24,38,52,60,76,90,104):
                for offset in (-1.,0.,1.):add('hedge',hedge,.22,sx*(station+offset),sy*7.23,0 if sy<0 else 180)
                for offset in (-1.6,1.6):add('grass',grass,.55,sx*(station+offset),sy*7.23)
            for station in (26,40,54):
                for offset in (-1.,0.,1.):add('hedge',hedge,.22,sx*3.93,sy*(station+offset),90)
                for offset in (-1.6,1.6):add('grass',grass,.55,sx*3.93,sy*(station+offset))
                add('tree',tree,.7,sx*6.5,sy*station)
    return result
