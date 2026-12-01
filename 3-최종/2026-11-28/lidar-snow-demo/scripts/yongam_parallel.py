"""지도에 지정한 평행주차 공간의 후진 S 진입. 자기 상태·일반 라이다만 제어 입력.

빈 공간 자동 탐색기는 아니다. 정차 차량 실제 상태는 별도 평가에만 사용한다.
"""
import csv
import json
import math
import time
import carla
from minimal_drive_stop import pose
from yongam_routes import rectangle
from yongam_parking import ParkingSurface
from yongam_lidar_follow import world_points
from t_junction_fixture import polygon_distance


def layout(cfg):
    p=cfg['parallel_parking'];r=p['radius_m'];delta=3.15-p['staging_lateral_m']
    if p.get('entry_mode')=='forward_adjust':
        return dict(origin_s=p['origin_s'],goal_u=p['goal_u_m'],goal_v=2.85,
                    stage_u=p.get('stage_u_m',-6.5),stage_v=p['staging_lateral_m'])
    theta=math.acos(1-delta/(2*r));goal=p['goal_u_m']
    return dict(origin_s=p['origin_s'],goal_u=goal,goal_v=3.15,
                stage_u=goal+2*r*math.sin(theta),stage_v=p['staging_lateral_m'])


class Frame:
    def __init__(self,m,s=66.):
        t=m.get_waypoint_xodr(8,1,s).transform
        self.x,self.y,self.z=t.location.x,t.location.y,t.location.z
        self.yaw=math.radians(t.rotation.yaw);self.c,self.s=math.cos(self.yaw),math.sin(self.yaw)

    def local(self,x,y):
        dx,dy=x-self.x,y-self.y
        return dx*self.c+dy*self.s,-dx*self.s+dy*self.c

    def point(self,u,v,phi=0.):
        return dict(x=self.x+u*self.c-v*self.s,y=self.y+u*self.s+v*self.c,z=self.z,
                    yaw=math.degrees(self.yaw+phi))


def arcs(start_u,start_v,goal_u=-.35,goal_v=3.15,rear_x=-1.386,step=.025):
    """후진 뒤 차축의 두 원호와 차체 중심을 함께 계산. 실제 actor 위치 변경 없음."""
    d=start_u-goal_u;delta=goal_v-start_v
    if d<4 or delta<1:raise ValueError('후진 주차 시작 위치가 부적절함')
    radius=(d*d+delta*delta)/(4*delta);theta=2*math.atan2(delta,d)
    segments=[]
    for seg in (0,1):
        points=[];count=math.ceil(radius*theta/step)
        for i in range(count+1):
            a=theta*i/count if seg==0 else theta*(1-i/count)
            phi=-a
            if seg==0:ru=start_u+rear_x-radius*math.sin(a);rv=start_v+radius*(1-math.cos(a))
            else:ru=goal_u+rear_x+radius*math.sin(a);rv=goal_v-radius*(1-math.cos(a))
            points.append(dict(ru=ru,rv=rv,u=ru-rear_x*math.cos(phi),v=rv-rear_x*math.sin(phi),phi=phi,
                               distance=radius*theta*i/count,curvature=(-1 if seg==0 else 1)/radius))
        segments.append(points)
    return segments,radius


def forward_adjust_plan(start_u,start_v,rear_x=-1.386,goal_u=2.,radius=10.):
    """앞으로 오른쪽 S 진입 후 약1m 후진하며 평행 정렬. 미리 정한 지도 공간용."""
    entry_v=2.8;theta=math.acos(1-(entry_v-start_v)/(2*radius));d=2*radius*math.sin(theta)
    end_u=start_u+d;segments=[]
    if end_u-goal_u<.6:raise ValueError('짧은 후진 정렬 여유 부족')
    for seg in (0,1):
        pts=[];count=math.ceil(radius*theta/.025)
        for i in range(count+1):
            a=theta*i/count if seg==0 else theta*(1-i/count)
            ru=start_u+rear_x+radius*math.sin(a) if seg==0 else end_u+rear_x-radius*math.sin(a)
            rv=start_v+radius*(1-math.cos(a)) if seg==0 else entry_v-radius*(1-math.cos(a))
            pts.append(dict(ru=ru,rv=rv,u=ru-rear_x*math.cos(a),v=rv-rear_x*math.sin(a),phi=a,
                distance=radius*theta*i/count,curvature=(1 if seg==0 else -1)/radius))
        segments.append(pts)
    # 뒤 차축의 완만한 S로5cm만 갓길 쪽에 맞추며 후진한다.
    pts=[];length=end_u-goal_u;distance=0.
    for i in range(101):
        t=i/100;b=10*t**3-15*t**4+6*t**5;db=30*t*t-60*t**3+30*t**4
        ru=end_u+rear_x-length*t;rv=entry_v+.05*b;phi=math.atan2(-.05*db,length)
        if pts:distance+=math.hypot(ru-pts[-1]['ru'],rv-pts[-1]['rv'])
        pts.append(dict(ru=ru,rv=rv,u=ru-rear_x*math.cos(phi),v=rv-rear_x*math.sin(phi),phi=phi,distance=distance,curvature=0.))
    for i in range(1,len(pts)-1):pts[i]['curvature']=(pts[i+1]['phi']-pts[i-1]['phi'])/(pts[i+1]['distance']-pts[i-1]['distance'])
    return segments+[pts],radius


def flow_plan(start_u,start_v,rear_x=-1.386,goal_u=2.):
    """곡률이 연속인 한 전진 S 경로. 갓길 진입 중 조향 전환 정지가 없다."""
    segments=[];end_u=start_u+10.3
    for u0,v0,u1,v1,gear in [(start_u+rear_x,start_v,end_u+rear_x,2.72,1),(end_u+rear_x,2.72,goal_u+rear_x,2.85,-1)]:
        dx=u1-u0;dy=v1-v0;count=math.ceil(abs(dx)/.025);pts=[];distance=0.
        for i in range(count+1):
            t=i/count;b=10*t**3-15*t**4+6*t**5;db=30*t*t-60*t**3+30*t**4
            ru=u0+dx*t;rv=v0+dy*b;phi=math.atan2(gear*dy*db,gear*dx)
            if pts:distance+=math.hypot(ru-pts[-1]['ru'],rv-pts[-1]['rv'])
            pts.append(dict(ru=ru,rv=rv,u=ru-rear_x*math.cos(phi),v=rv-rear_x*math.sin(phi),phi=phi,distance=distance,curvature=0.))
        for i in range(1,len(pts)-1):pts[i]['curvature']=(pts[i+1]['phi']-pts[i-1]['phi'])/(pts[i+1]['distance']-pts[i-1]['distance'])
        segments.append(pts)
    return segments,0.


def run(world,ego,geo,cfg,scans,eval_scans,collision,out,evaluate,initial_observation=None,background_step=None,telemetry=None,telemetry_origin=0.):
    """evaluate는 평가 전용으로 매 프레임 호출하며 제어값을 반환하지 않는다."""
    m=world.get_map();surface=ParkingSurface(m);params=layout(cfg);frame=Frame(m,params['origin_s'])
    t=ego.get_transform();u,v=frame.local(t.location.x,t.location.y)
    if abs((t.rotation.yaw-math.degrees(frame.yaw)+180)%360-180)>4:raise RuntimeError('평행주차 접근 각도 오차')
    forward_mode=cfg['parallel_parking'].get('entry_mode')=='forward_adjust'
    segments,radius=forward_adjust_plan(u,v,geo['rear_x_m'],params['goal_u'],cfg['parallel_parking']['radius_m']) if forward_mode else arcs(u,v,params['goal_u'],params['goal_v'],geo['rear_x_m'])
    gears=[1,1,-1] if forward_mode else [-1,-1]
    if cfg.get('flow_parking'):
        segments,radius=flow_plan(u,v,geo['rear_x_m'],params['goal_u']);gears=[1,-1]
    (out/'parallel-plan.json').write_text(json.dumps(dict(frame=vars(frame),radius_m=radius,segments=segments),indent=2))
    rows=[];start=world.get_snapshot().timestamp.elapsed_seconds;wall=time.monotonic();latest=None;points=[]
    if initial_observation is not None:latest,points=initial_observation
    seg=0;presteer_until=start+.65;low=None;travel=0.;last_xy=(t.location.x,t.location.y);minimum=1e9
    if cfg.get('continuous_parking_entry'):presteer_until=start
    outcome=dict(completed=False,actor_id=ego.id,mode='전진 갓길 진입·짧은 후진 정렬' if forward_mode else '앞뒤 정차 차량 사이 후진 평행주차',radius_m=radius,
                 perception='일반 라이다 점군의 현재/짧은 미래 차체 점유 검사. 지도 지정 주차 공간; 빈 공간 탐색 아님')
    try:
        while time.monotonic()-wall<90:
            loop=time.monotonic();world.tick(10);absolute=world.get_snapshot().timestamp.elapsed_seconds;now=absolute-start
            if cfg.get('fixed_camera'):
                from yongam_follow_camera import fixed_follow
                fixed_follow(world.get_spectator(),ego.get_transform())
            if background_step is not None:background_step()
            while not scans.empty():
                ts,tr,raw=scans.get_nowait();latest=ts
                points=world_points(tr,raw,(-160.,160.,-180.,110.),ground_z=tr.location.z-2.2)
            while not eval_scans.empty():eval_scans.get_nowait()
            if latest is None and now<.5:
                # 전진 제어기가 마지막 큐를 소비했을 수 있다. 새 측정까지 정지 유지.
                ego.apply_control(carla.VehicleControl(brake=1))
                if not collision.empty():raise RuntimeError('후진 전환 대기 중 충돌')
                time.sleep(.02);continue
            if latest is None or absolute-latest>.3:raise RuntimeError('후진 중 라이다 시각 지연')
            if not collision.empty():raise RuntimeError('후진 중 충돌 이벤트')
            t=ego.get_transform();speed=ego.get_velocity().length();pp=pose(t);u,v=frame.local(t.location.x,t.location.y)
            phi=(math.radians(t.rotation.yaw)-frame.yaw+math.pi)%(2*math.pi)-math.pi
            rx=u+geo['rear_x_m']*math.cos(phi);ry=v+geo['rear_x_m']*math.sin(phi)
            poly=rectangle(pp,(ego.bounding_box.extent.x,ego.bounding_box.extent.y),(ego.bounding_box.location.x,ego.bounding_box.location.y))
            if not all(surface.contains(*p) for p in poly):raise RuntimeError('후진 차체 주행/주차 면 이탈')
            for x,y in poly:
                if frame.local(x,y)[1]<-1.65:raise RuntimeError('후진 중 반대 차로 진입')
            metrics=evaluate(poly);minimum=min(minimum,metrics['minimum_gap_m'])
            if metrics['minimum_gap_m']<.5:raise RuntimeError('평행주차 평가 차체 간격0.5m 미달')
            path=segments[seg];idx=min(range(len(path)),key=lambda i:math.hypot(rx-path[i]['ru'],ry-path[i]['rv']));p=path[idx]
            error=math.hypot(rx-p['ru'],ry-p['rv']);remaining=path[-1]['distance']-p['distance']
            if error>.45:raise RuntimeError('후진 뒤 차축 경로 오차0.45m 초과')
            gear=gears[seg];ff=math.atan(geo['wheelbase_m']*p['curvature']*gear)
            heading=(p['phi']-phi+math.pi)%(2*math.pi)-math.pi
            lateral=-(rx-p['ru'])*math.sin(p['phi'])+(ry-p['rv'])*math.cos(p['phi'])
            steer=max(-.7,min(.7,(ff+gear*(2. if gear>0 else 1.5)*heading-.6*lateral)/math.radians(geo['max_angle_deg'])))
            phase=('전진 우측 진입' if seg==0 else '전진 반대 조향' if seg==1 else '짧은 후진 평행 정렬') if forward_mode else '우측 후진 진입' if seg==0 else '반대 조향 정렬'
            target=min(cfg.get('parking_forward_m_s',1.) if gear>0 else cfg.get('parking_reverse_m_s',.65),math.sqrt(max(0.,2*cfg.get('parking_decel_m_s2',.6)*(remaining-.04))))
            brake=0.;throttle=0.
            # 현재와 0.4초 후 차체를 확장해 관측 점이 닿을 때 정지한다.
            sensor_clear=True
            for dt in (0.,.4):
                future=dict(pp,x=pp['x']+gear*speed*dt*math.cos(math.radians(pp['yaw'])),y=pp['y']+gear*speed*dt*math.sin(math.radians(pp['yaw'])))
                aa=math.radians(future['yaw']);cc,ss=math.cos(aa),math.sin(aa)
                for q in points:
                    dx,dy=q[0]-future['x'],q[1]-future['y']
                    if abs(dx*cc+dy*ss)<2.6 and abs(-dx*ss+dy*cc)<1.25:sensor_clear=False;break
            if absolute<presteer_until:brake=1.;phase='정지 조향 준비'
            elif not sensor_clear:brake=1.;phase='라이다 주차 공간 위험 정지'
            elif remaining<.075:brake=1.
            elif speed>target+.05:brake=min(.5,max(.08,.5*(speed-target)))
            else:throttle=max(.065,min(cfg.get('parking_throttle_limit',.25),.5*(target-speed)))
            control=carla.VehicleControl(throttle=throttle,brake=brake,steer=steer,reverse=gear<0,manual_gear_shift=True,gear=gear)
            ego.apply_control(control)
            step=math.dist(last_xy,(t.location.x,t.location.y));last_xy=(t.location.x,t.location.y)
            if ego.get_velocity().x*math.cos(math.radians(pp['yaw']))+ego.get_velocity().y*math.sin(math.radians(pp['yaw']))<-.05:travel+=step
            rows.append(dict(sim_s=now,absolute_sim_s=absolute,actor_id=ego.id,**pp,u=u,v=v,speed_m_s=speed,
                segment=seg,phase=phase,remaining_m=remaining,rear_error_m=error,throttle=throttle,brake=brake,steer=steer,reverse=gear<0,
                sensor_age_s=absolute-latest,sensor_clear=sensor_clear,**metrics))
            if telemetry is not None:
                display=dict(rows[-1],frame=world.get_snapshot().frame,sim_s=absolute-telemetry_origin,state=phase,
                    target_speed_m_s=target,lidar_age_s=absolute-latest,sensor_reason='주차 진행공간 관측 확인' if sensor_clear else '주차 진행공간 점유')
                telemetry.publish(display,points,[],[],0,decision=dict(active=not sensor_clear,ids=[],kind='parking',label='주차 측정점 점유',source='원시 측정점'),
                    evaluation=dict(telemetry.evaluation,parking_min_body_gap_m=minimum))
            if not cfg.get('fixed_camera'):
                cam_yaw=math.radians(pp['yaw']) if cfg.get('fixed_camera') else frame.yaw;back=12 if cfg.get('fixed_camera') else 7
                world.get_spectator().set_transform(carla.Transform(carla.Location(x=t.location.x-back*math.cos(cam_yaw),y=t.location.y-back*math.sin(cam_yaw),z=t.location.z+6),carla.Rotation(yaw=math.degrees(cam_yaw),pitch=-23 if cfg.get('fixed_camera') else -32)))
            if remaining<.075 and speed<.06:
                if low is None:low=absolute
                if absolute-low>=cfg.get('parking_stop_confirm_s',.3):
                    if seg<len(segments)-1:seg+=1;presteer_until=absolute+cfg.get('parking_gear_prepare_s',.65);low=None;print('평행주차: 다음 조향/기어 단계',seg,flush=True)
                    else:
                        if abs(phi)>math.radians(3) or abs(v-params['goal_v'])>.22 or abs(u-params['goal_u'])>.3:raise RuntimeError('최종 평행주차 위치/방향 오차')
                        if not all(1.65<frame.local(x,y)[1]<4.65 for x,y in poly):raise RuntimeError('주차 차체 전체가 Parking 차로 안에 있지 않음')
                        outcome.update(completed=True,pose=pp,speed_m_s=speed,reverse_distance_m=travel,min_body_gap_m=minimum,
                            sim_s=now,wall_s=time.monotonic()-wall,final_local=dict(u=u,v=v,heading_error_deg=math.degrees(phi)))
                        return outcome
            else:low=None
            time.sleep(max(0.,cfg.get('fixed_delta_s',.05)-(time.monotonic()-loop)))
        raise RuntimeError('평행주차 시간 초과')
    finally:
        with (out/'parallel-trace.csv').open('x',newline='') as f:
            if rows:w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
        (out/'parallel-summary.json').write_text(json.dumps(outcome,ensure_ascii=False,indent=2))
