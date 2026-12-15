"""주차선 지도와 LiDAR의 실제 반사점을 함께 쓰는 지하 주차층 후진 제어."""
import math
from struct import iter_unpack

import carla
from yongam_parking_gate_scene import road_transform, interpolate_pose

# 주차선 간격과 바닥 좌표만 사용한다. 주차 차량 목록은 읽지 않는다.
BAYS = tuple(round(56.1 + (i+.5)*2.74, 2) for i in range(1, 7))
RADIUS = 4.5
DEPTH = 6.02


def edge_margins(corners, bay):
    """주차 완료 후 차체 모서리와 네 경계 사이의 부호 있는 거리(m)."""
    return dict(low_s=min(v-bay+1.37 for v,u in corners),
                high_s=min(bay+1.37-v for v,u in corners),
                aisle=min(u-3.48 for v,u in corners),
                back=min(8.4-u for v,u in corners))


def stop_at_center(margins,speed,dt):
    remaining=(margins['back']-margins['aisle'])/2
    return remaining <= speed*dt*.5 + min(.006,speed**2/(2*16.))


class DeckParking:
    def __init__(self, road, geometry, box, dt):
        self.base = road_transform(road, 60., 0., .025)
        self.f = self.base.get_forward_vector()
        self.r = self.base.get_right_vector()
        self.rear = -geometry['rear_x_m']
        self.wheelbase = geometry['wheelbase_m']
        self.max_angle = math.radians(geometry['max_angle_deg'])
        self.box = box
        self.dt = dt
        self.phase = 'scan'
        self.bay = None
        self.hits = {b:0 for b in BAYS}
        self.seen = {b:set() for b in BAYS}
        self.scans = {b:0 for b in BAYS}
        self.still = self.missing = self.blocked = 0
        self.steer = 0.
        self.events = {}
        self.error = None

    def local(self, p):
        d = p-self.base.location
        return 60+d.x*self.f.x+d.y*self.f.y, d.x*self.r.x+d.y*self.r.y

    def observe(self, packet, station):
        self.missing = self.missing+1 if packet is None else 0
        if packet is None or self.phase in ("settle","parked"):
            return
        matrix = packet.transform.get_matrix()
        def row(v, offset):
            return [v.x*matrix[0][i]+v.y*matrix[1][i] for i in range(3)]+[offset]
        s, t = self.local(packet.transform.location)
        a,b,c,d = row(self.f,s)
        e,f,g,h = row(self.r,t)
        j,k,l,m = matrix[2]
        m -= self.base.location.z
        counts = {}
        obstacles = 0
        for x,y,z,_ in iter_unpack('<ffff',packet.raw_data):
            height = j*x+k*y+l*z+m
            if self.phase == 'reverse':
                if -3.12 < x < -self.box.extent.x-.09 and abs(y)<1.04 and .15<height<1.9:
                    obstacles += 1
                continue
            u = e*x+f*y+g*z+h
            if not 3.5<u<8.42:
                continue
            v = a*x+b*y+c*z+d
            idx = int((v-56.1)/2.74)-1
            if not 0 <= idx < len(BAYS):
                continue
            bay = BAYS[idx]
            if abs(v-bay)>1.19 or abs(station-bay)>5.5:
                continue
            if .16<height<1.95:
                self.hits[bay] += 1
            elif abs(height)<.09:
                self.seen[bay].add((int((v-bay+1.2)/.8),int((u-3.5)/1.64)))
                counts[bay] = counts.get(bay,0)+1
        for bay,n in counts.items():
            if n>=8:
                self.scans[bay]+=1
        if self.phase=='reverse':
            self.blocked = 5 if obstacles>=3 else max(0,self.blocked-1)

    def clear(self,bay):
        return self.hits[bay]<3 and len(self.seen[bay])==9 and self.scans[bay]>=3

    def update(self,pose,packet,speed,now):
        s,t=self.local(pose.location)
        yaw=math.radians((pose.rotation.yaw-self.base.rotation.yaw+180)%360-180)
        self.observe(packet,s)
        if self.phase=='scan':
            self.bay=next((b for b in BAYS if b-1<s<b+4 and self.clear(b)),None)
            if self.bay is not None:
                self.phase='approach'
                self.events['selected_s']=now
        if self.phase=='approach' and not self.clear(self.bay):
            self.bay=None
            self.phase='scan'
        if self.phase in ('scan','approach'):
            self.stop = self.bay+RADIUS+self.rear if self.bay else 75.
            if s<self.stop-.04:
                return None
            self.phase='shift' if self.bay else 'no-space'
        if self.phase=='shift':
            self.still=self.still+1 if speed<.05 else 0
            if self.still*self.dt>=.45 and self.clear(self.bay) and not self.missing:
                self.phase='reverse'
                self.events['reverse_s']=now
        if self.phase=='reverse' and t>DEPTH-.45:
            # 차축 원점 대신 차체 네 모서리로 깊이를 맞춘다. 다음 틱과 정지 관성을 반영한다.
            margins=edge_margins([self.local(p) for p in self.box.get_world_vertices(pose)],self.bay)
            if stop_at_center(margins,speed,self.dt) or t>=DEPTH-.045:
                self.phase='settle'
        if self.phase=='settle' and speed<.04:
            self.phase='parked'
            self.events['parked_s']=now
            corners=[self.local(p) for p in self.box.get_world_vertices(pose)]
            edges=edge_margins(corners,self.bay)
            self.error=dict(edge_m={k:round(v,4) for k,v in edges.items()},
                            center_m=round(abs(s-self.bay),3), depth_m=round(abs(t-DEPTH),3),
                            yaw_deg=round(abs(math.degrees(yaw)+90),2),
                            line_margin_m=round(min(min(1.37-abs(v-self.bay),u-3.48,8.4-u)
                                                    for v,u in corners),3))
        if self.phase!='reverse' or self.missing or self.blocked:
            return carla.VehicleControl(brake=.8,hand_brake=self.phase=='parked',
                                        reverse=self.phase in ('settle','parked'))
        # 뒷차축 중심을 기준으로 원호를 따라 후진한 뒤 주차선과 평행하게 정렬한다.
        x=s-self.rear*math.cos(yaw)-self.bay
        y=t-self.rear*math.sin(yaw)
        theta=min(math.pi/2,max(0.,math.atan2(RADIUS-x,RADIUS-y)))
        ahead=theta+1.52/RADIUS
        if ahead<math.pi/2:
            tx,ty=RADIUS*(1-math.sin(ahead)),RADIUS*(1-math.cos(ahead))
        else:
            tx,ty=0.,max(y,RADIUS-(math.pi/2-theta)*RADIUS)+1.52
        dx,dy=tx-x,ty-y
        angle=math.atan2(2*self.wheelbase*(dy*math.cos(yaw)-dx*math.sin(yaw)),dx*dx+dy*dy)
        self.steer+=max(-2*self.dt,min(2*self.dt,max(-1.,min(1.,angle/self.max_angle))-self.steer))
        err=min(1.55,max(.82,(DEPTH-t)*1.25))-speed
        return carla.VehicleControl(reverse=True,steer=self.steer,
                                    throttle=min(.36,max(0.,err*.46)),brake=min(.4,max(0.,-err*.5)))

    def draw(self,world,camera,pose):
        if not self.bay:
            return
        def point(v,u,z):
            return self.base.location+self.f*(v-60)+self.r*u+carla.Vector3D(z=z)
        corners=[point(self.bay+i,j,.05) for i,j in ((-1.32,3.5),(1.32,3.5),(1.32,8.36),(-1.32,8.36))]
        for a,b in zip(corners,corners[1:]+corners[:1]):
            world.debug.draw_line(a,b,thickness=.045,color=carla.Color(4,110,66),life_time=self.dt*2)
        if self.phase in ('shift','reverse','settle','parked'):
            eye=point(self.bay-2.9,-2.65,3.22)
            delta=pose.location-eye
            target=carla.Transform(eye,carla.Rotation(pitch=-math.degrees(math.atan2(delta.z*-1-.65,math.hypot(delta.x,delta.y))),
                                                       yaw=math.degrees(math.atan2(delta.y,delta.x))))
            camera.pose=interpolate_pose(camera.pose,target,1-math.exp(-self.dt/.6))
            camera.spectator.set_transform(camera.pose)

    def report(self):
        return dict(phase=self.phase,bay_s=self.bay,events=self.events,error=self.error,
                    evidence={b:dict(obstacle_points=self.hits[b],floor_cells=len(self.seen[b]),
                                     scans=self.scans[b]) for b in BAYS},
                    verified=bool(self.error and self.error['line_margin_m']>0 and self.error['yaw_deg']<5))
