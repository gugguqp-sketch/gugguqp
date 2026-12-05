"""A 주차 중에도 교차로를 빠져나온 B의 기존 경로 추종/안전 평가를 계속한다."""
import math
import carla
from minimal_drive_stop import pose
from yongam_routes import rectangle,road_contains
from t_junction_fixture import polygon_distance

class ParkingBackgroundB:
    def __init__(self,world,vehicles,parked,walker,follower,profile,cfg,origin):
        self.world,self.vehicles,self.parked,self.walker=world,vehicles,parked,walker
        self.vehicle=vehicles['B'];self.follower=follower;self.profile=profile
        self.cfg,self.origin=cfg,origin;self.map=world.get_map();self.low=None
        self.report=dict(completed=False,rows=[],minimum_body_gap_m=1e9)

    @staticmethod
    def body(v):
        b=v.bounding_box
        return rectangle(pose(v.get_transform()),(b.extent.x,b.extent.y),(b.location.x,b.location.y))

    def update(self):
        now=self.world.get_snapshot().timestamp.elapsed_seconds-self.origin
        v=self.vehicle;t=v.get_transform();speed=v.get_velocity().length()
        steer,info=self.follower.update(t.location.x,t.location.y,math.radians(t.rotation.yaw),now)
        w=self.map.get_waypoint(t.location)
        if w is None or w.road_id!=5:raise RuntimeError('주차 배경 B가 교차로 출구 직선 밖에 있음')
        if info['rear_path_error_m']>.5 or speed>self.profile['max_speed_m_s']:raise RuntimeError('주차 중 B 경로/속도 제한 초과')
        body=self.body(v)
        samples=body+[((a[0]+b[0])/2,(a[1]+b[1])/2) for a,b in zip(body,body[1:]+body[:1])]
        if not all(road_contains(self.map,*q) for q in samples):raise RuntimeError('주차 중 B 차체 주행영역 이탈')
        gap=min(polygon_distance(body,self.body(other)) for n,other in {**self.vehicles,**self.parked}.items() if n!='B')
        self.report['minimum_body_gap_m']=min(self.report['minimum_body_gap_m'],gap)
        if gap<.5:raise RuntimeError('주차 중 B 차체 간격0.5m 미달')
        if self.walker is not None and polygon_distance(body,self.body(self.walker))<.3:raise RuntimeError('주차 중 B/보행자 간격0.3m 미달')
        target=min(self.cfg['outer_speed'].get('B_post_turn_m_s',self.profile['cruise_m_s']),max(.45,.7*info['remaining_m']))
        final=info['remaining_m']<1.2
        u=carla.VehicleControl(steer=steer,manual_gear_shift=True,gear=1)
        if final or self.report['completed']:u.brake=1.
        elif speed>target+.15:u.brake=min(.35,max(.08,.22*(speed-target)))
        else:u.throttle=max(.06,min(.45,.45*(target-speed)))
        v.apply_control(u)
        if final and speed<.1:
            if self.low is None:self.low=now
            if now-self.low>=self.profile.get('final_hold_s',1.):self.report['completed']=True
        else:self.low=None
        self.report['rows'].append(dict(sim_s=now,pose=pose(t),speed_m_s=speed,remaining_m=info['remaining_m'],rear_path_error_m=info['rear_path_error_m'],throttle=u.throttle,brake=u.brake,steer=u.steer))
