"""B의 화면 밖 직진 연장과 A 주차 중 배경 차량의 실제 제어·안전 검사."""
import csv
import math
import carla
from minimal_drive_stop import pose
from yongam_extended_routes import chain
from yongam_routes import rectangle,road_contains
from t_junction_fixture import polygon_distance
from yongam_complete_support import outer_target
from turn_route_follower import RouteFollower
from t_junction_passage_test import steering_geometry


class NorthApproach:
    """A 정지선 도착 전에 C/B가 물리 제어로 미리 접근하게 하는 시험 운영기."""
    def __init__(self,vehicles,routes,profiles,m,start_remaining):
        self.vehicles=vehicles;self.routes=routes;self.profiles=profiles;self.map=m;self.threshold=start_remaining
        self.followers={};self.started_at=None;self.rows=[]

    def update(self,now,remaining):
        if self.started_at is None:
            if remaining>self.threshold:return
            self.started_at=now
            for n in ('C','B'):
                v=self.vehicles[n];g=steering_geometry(v.get_physics_control(),v.get_transform(),v.bounding_box)
                self.followers[n]=RouteFollower(self.routes[n],g['wheelbase_m'],g['rear_x_m'],g['max_angle_deg'],lookahead=2.7)
            print(f'{now:.1f}초: 북쪽 C/B가 A 도착 전 선행 접근 시작',flush=True)
        states={};polys={}
        for n,v in self.vehicles.items():
            b=v.bounding_box;t=v.get_transform();states[n]=(t,v.get_velocity().length())
            polys[n]=rectangle(pose(t),(b.extent.x,b.extent.y),(b.location.x,b.location.y))
        for n in ('C','B'):
            v=self.vehicles[n];t,speed=states[n]
            steer,info=self.followers[n].update(t.location.x,t.location.y,math.radians(t.rotation.yaw),now)
            if info['rear_path_error_m']>.5 or not all(road_contains(self.map,*q) for q in polys[n]):raise RuntimeError('북쪽 선행 접근 차체/경로 이탈')
            if speed>self.profiles[n]['max_speed_m_s']:raise RuntimeError('북쪽 선행 접근 속도 초과')
            for other,q in polys.items():
                if other!=n and polygon_distance(polys[n],q)<.5:raise RuntimeError('북쪽 선행 접근 차량 간격0.5m 미달')
            desired=self.profiles[n]['cruise_m_s']
            p=self.routes[n][min(self.followers[n].index,len(self.routes[n])-1)]
            if n=='B':
                gap=min(q[1] for q in polys['C'])-max(q[1] for q in polys['B'])
                desired=min(desired,max(0.,states['C'][1]+.7*(gap-2.-.7*speed)))
                if p['road_id']==107:desired=min(desired,self.profiles[n]['turn_m_s'])
            u=carla.VehicleControl(steer=steer,manual_gear_shift=True,gear=1)
            if desired<=0:u.brake=1.
            elif speed>desired+.15:u.brake=min(.35,max(.08,.22*(speed-desired)))
            else:u.throttle=max(.06,min(.45,.45*(desired-speed)))
            v.apply_control(u)
            self.rows.append(dict(vehicle=n,sim_s=now,**pose(t),speed_m_s=speed,target_m_s=desired,**info))

    def save(self,out):
        with (out/'north-prestart.csv').open('x',newline='') as f:
            if self.rows:
                w=csv.DictWriter(f,fieldnames=list(self.rows[0]));w.writeheader();w.writerows(self.rows)
        return dict(started_at_intro_s=self.started_at,samples=len(self.rows),scope='C/B 시나리오 관리용 선행 접근. A 판단에는 실제 위치/미래 출발 조건을 전달하지 않음.')


def continuation(m,rear_x=-1.386):
    # 235는 같은 진행 방향 직진 연결로다. 236(남쪽 우회전)은 선택하지 않는다.
    points=chain(m,[(8,1),(235,-1),(7,1)],1.-rear_x,5.-rear_x,step=.25)
    def blend(t):
        t=max(0.,min(1.,t));return 10*t**3-15*t**4+6*t**5
    for p in points:
        d=.3*blend((180-p['s'])/15)*blend((p['s']-110)/15) if p['road_id']==7 else 0.
        a=math.radians(p['yaw']);p['x']-=math.sin(a)*d;p['y']+=math.cos(a)*d
    angles=[math.radians(p['yaw']) for p in points]
    for i in range(1,len(points)-1):angles[i]=math.atan2(points[i+1]['y']-points[i-1]['y'],points[i+1]['x']-points[i-1]['x'])
    for p,a in zip(points,angles):
        p['x']-=rear_x*math.cos(a);p['y']-=rear_x*math.sin(a);p['yaw']=math.degrees(a)
    return points


class BackgroundB:
    def __init__(self,actor,follower,route,m,vehicles,parked,walker,profile,outer_speeds=None):
        self.actor=actor;self.follower=follower;self.route=route;self.map=m;self.others=[v for n,v in vehicles.items() if n!='B']+list(parked.values())
        self.walker=walker;self.profile=profile;self.rows=[];self.minimum=1e9;self.outer_speeds=outer_speeds

    def update(self,now,stage):
        v=self.actor;t=v.get_transform();speed=v.get_velocity().length();pp=pose(t);b=v.bounding_box
        steer,info=self.follower.update(t.location.x,t.location.y,math.radians(t.rotation.yaw),now)
        poly=rectangle(pp,(b.extent.x,b.extent.y),(b.location.x,b.location.y))
        samples=poly+[((a[0]+b[0])/2,(a[1]+b[1])/2) for a,b in zip(poly,poly[1:]+poly[:1])]
        if info['rear_path_error_m']>.5 or not all(road_contains(self.map,*q) for q in samples):raise RuntimeError('주차 중 B 차체/경로 이탈')
        for x,y in samples:
            wp=self.map.get_waypoint(carla.Location(x=x,y=y),False,carla.LaneType.Driving)
            if wp is not None and wp.road_id in (7,8) and wp.lane_id<0:raise RuntimeError('주차 중 B 반대 차로 침범')
        if speed>self.profile['max_speed_m_s']:raise RuntimeError('주차 중 B 속도 상한 초과')
        if info['remaining_m']<10:raise RuntimeError('A 주차 완료 전 B 연장 경로가 부족함')
        for other in self.others:
            ob=other.bounding_box;q=rectangle(pose(other.get_transform()),(ob.extent.x,ob.extent.y),(ob.location.x,ob.location.y))
            gap=polygon_distance(poly,q);self.minimum=min(self.minimum,gap)
            if gap<.5:raise RuntimeError('주차 중 B와 다른 차량 간격0.5m 미달')
        if self.walker is not None:
            ob=self.walker.bounding_box;q=rectangle(pose(self.walker.get_transform()),(ob.extent.x,ob.extent.y),(ob.location.x,ob.location.y))
            if polygon_distance(poly,q)<.3:raise RuntimeError('주차 중 B와 보행자 간격0.3m 미달')
        cap=outer_target(self.route,self.follower.index,'B',self.outer_speeds,speed)
        desired=min(self.profile['cruise_m_s'],cap if cap is not None else self.profile['cruise_m_s'])
        u=carla.VehicleControl(steer=steer,manual_gear_shift=True,gear=1)
        if speed>desired+.15:u.brake=min(.35,max(.08,.22*(speed-desired)))
        else:u.throttle=max(.06,min(.45,.45*(desired-speed)))
        v.apply_control(u)
        self.rows.append(dict(sim_s=now,stage=stage,**pp,speed_m_s=speed,target_m_s=desired,brake=u.brake,throttle=u.throttle,steer=steer,**info))

    def save(self,out):
        with (out/'background-B-trace.csv').open('x',newline='') as f:
            if self.rows:
                writer=csv.DictWriter(f,fieldnames=list(self.rows[0]));writer.writeheader();writer.writerows(self.rows)
        return dict(samples=len(self.rows),minimum_vehicle_gap_m=None if self.minimum==1e9 else self.minimum,
            minimum_speed_m_s=min((r['speed_m_s'] for r in self.rows),default=None),scope='A 주차/최종 정지 유지 중 B의 실제 연속 주행. 위치 강제 변경/객체 삭제 없음.')
