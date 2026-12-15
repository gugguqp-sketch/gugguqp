"""주차층 센서 연결 및 표시·채점. 제어기는 raw_data와 시간만 받는다."""
from queue import Queue
import math
import carla
from lidar_space import Space
from yongam_deck_parking import DeckParking, edge_margins


def deck_sensor(world,owned,ego,dt):
    bp=world.get_blueprint_library().find('sensor.lidar.ray_cast')
    for k,v in dict(channels=64,range=26,points_per_second=round(24000/dt),
                    rotation_frequency=1/dt,upper_fov=25,lower_fov=-40,
                    dropoff_general_rate=0,dropoff_zero_intensity=0,noise_stddev=0).items():
        bp.set_attribute(k,str(v))
    sensor=world.spawn_actor(bp,carla.Transform(carla.Location(z=1.72)),attach_to=ego)
    owned.append(('deck-lidar',sensor))
    q=Queue()
    sensor.listen(q.put)
    return q


class SensorParking(DeckParking):
    def __init__(self,road,geometry,box,dt):
        super().__init__(road,geometry,box,dt)
        self.model=Space(geometry,2*box.extent.x,2*box.extent.y,box.location.x,dt)
        self.events=self.model.events
        self.queue=None

    def control(self,packet,now):
        a=self.model
        turn,gas,brake,reverse=a.step(packet.raw_data if packet else None,now)
        self.phase,self.blocked,self.missing=a.phase,a.blocked,a.missing
        return carla.VehicleControl(steer=turn,throttle=gas,brake=brake,reverse=reverse,
                                    hand_brake=self.phase=='parked')

    def display_and_grade(self,pose,camera):
        a=self.model
        s,t=self.local(pose.location)
        if self.phase in ('scan','approach','no-space','lost'):
            camera.update(pose,s)
        if a.target is None:return
        self.bay=float(s+a.target-a.nav.pose[0])
        if self.phase!='parked':return
        # 실제 위치로 정차 후에만 채점
        idx=round((s-56.1)/2.74-.5)
        if not 0<=idx<8:return
        nearest=round(56.1+(idx+.5)*2.74,2)
        edges=edge_margins([self.local(v) for v in self.box.get_world_vertices(pose)],nearest)
        self.error=dict(edge_m=edges,center_m=abs(s-nearest),depth_m=abs(t-5.94),
                        yaw_deg=abs((pose.rotation.yaw-self.base.rotation.yaw+270)%360-180),
                        line_margin_m=min(edges.values()),slot=idx+1)

    def report(self):
        a=self.model
        return dict(phase=self.phase,bay_s=self.bay,events=self.events,error=self.error,
                    mode='pillar-lidar',gap_m=a.gap,radius_m=a.radius,
                    observed_pillars=len(a.nav.landmarks),missing=self.missing,
                    verified=bool(self.error and self.error['line_margin_m']>0 and self.error['yaw_deg']<5))
