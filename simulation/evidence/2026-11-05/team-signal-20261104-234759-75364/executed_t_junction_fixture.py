"""정차 승용차와 대기 차량. 통행 순서를 결정하지 않는 시험 배치 도우미."""
import json
import math
from pathlib import Path
import time
import traceback

import carla
from minimal_drive_stop import pose, scalar_attributes
from path_tracking_geometry import hull
from two_vehicle_sequential_test import sensor_listening

ROOT = Path(__file__).resolve().parents[1]
LAYOUT = ROOT/'results/t-junction-20260928-152652-ydq6soya/town03-layout.json'


def polygon(box, transform, ref):
    yaw = math.radians(ref.rotation.yaw)
    out = []
    for v in box.get_world_vertices(transform):
        dx, dy = v.x-ref.location.x, v.y-ref.location.y
        out.append((25+dx*math.cos(yaw)+dy*math.sin(yaw), 1.75-dx*math.sin(yaw)+dy*math.cos(yaw)))
    return hull(out)


def polygon_distance(a, b):
    """볼록 다각형의 분리축 검사 후 선분 사이 최소 거리. 겹침/접촉은0."""
    separated = False
    for poly in (a, b):
        for p, q in zip(poly, poly[1:]+poly[:1]):
            axis = (-(q[1]-p[1]), q[0]-p[0])
            pa = [v[0]*axis[0]+v[1]*axis[1] for v in a]
            pb = [v[0]*axis[0]+v[1]*axis[1] for v in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                separated = True
                break
        if separated:break
    if not separated:
        return 0.0
    def point_segment(p, u, v):
        dx, dy = v[0]-u[0], v[1]-u[1]
        d2 = dx*dx+dy*dy
        t = max(0.,min(1.,((p[0]-u[0])*dx+(p[1]-u[1])*dy)/d2)) if d2 else 0.
        ex,ey=p[0]-u[0]-t*dx,p[1]-u[1]-t*dy
        return ex*ex+ey*ey
    return math.sqrt(min(point_segment(p,u,v) for x,y in ((a,b),(b,a)) for p in x for u,v in zip(y,y[1:]+y[:1])))


class Fixture:
    def __init__(self, world, ref, owned, events, waiting_spec=None):
        self.world, self.ref = world, ref
        self.actors, self.sensors, self.anchors = {}, {}, {}
        waiting_spec = waiting_spec or ('B','vehicle.tesla.model3',90,-1.75,180)
        self.metadata = dict(layout_source=str(LAYOUT), policy=waiting_spec[0]+'고정 대기; 통행 협의 아님',
                             parked_control=dict(throttle=0, brake=1, hand_brake=True))
        layout = json.loads(LAYOUT.read_text())
        if layout['status']!='계획 치수 확인':
            raise RuntimeError('정차 차량 배치 측정 미완료')
        plan = layout['plan']
        yaw = math.radians(ref.rotation.yaw)
        specs = [('obstacle','vehicle.tesla.model3',plan['obstacle_actor_s_m'],plan['obstacle_actor_n_m'],0),
                 waiting_spec]
        for name, model, s, n, turn in specs:
            bp = world.get_blueprint_library().find(model)
            bp.set_attribute('role_name','obstacle_passage_'+name)
            t = carla.Transform(carla.Location(x=ref.location.x+(s-25)*math.cos(yaw)-(n-1.75)*math.sin(yaw),
                                y=ref.location.y+(s-25)*math.sin(yaw)+(n-1.75)*math.cos(yaw),z=ref.location.z+.5),
                                carla.Rotation(yaw=ref.rotation.yaw+turn))
            a = world.try_spawn_actor(bp,t)
            if a is None:
                raise RuntimeError(name+' 생성 실패; 재시도 없음')
            owned.append((name,a));self.actors[name]=a
            a.apply_control(carla.VehicleControl(throttle=0,brake=1,hand_brake=True))
            self.metadata[name]=dict(id=a.id,model=a.type_id,spawn=pose(t),
                                    bbox=dict(extent=scalar_attributes(a.bounding_box.extent),location=scalar_attributes(a.bounding_box.location)))
            sensor = world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=a)
            owned.append((name+'_collision_sensor',sensor));self.sensors[name]=sensor
            def callback(e, label=name):
                try:
                    events.put(dict(source=label,frame=e.frame,sim_time_s=e.timestamp,other_id=e.other_actor.id,
                                    other_type=e.other_actor.type_id,impulse=scalar_attributes(e.normal_impulse)))
                except Exception:
                    events.put(dict(source=label,callback_error=traceback.format_exc()))
            sensor.listen(callback)
        start=time.monotonic();low=None
        while time.monotonic()-start<15:
            snap=world.wait_for_tick(3)
            actors=[snap.find(a.id) for a in self.actors.values()]
            if any(a is None for a in actors):raise RuntimeError('배치 차량 상태 누락')
            stopped=all(a.get_velocity().length()<=.05 for a in actors)
            now=snap.timestamp.elapsed_seconds
            low=(now if low is None else low) if stopped else None
            if low is not None and now-low>=2:
                for name,a in self.actors.items():
                    t=snap.find(a.id).get_transform();self.anchors[name]=t
                    self.metadata[name]['settled_pose']=pose(t)
                break
        else:raise RuntimeError('배치 차량 안정화 실제15초 제한')

    def observe(self, snap, moving_box, moving_transform):
        moving=polygon(moving_box,moving_transform,self.ref)
        data={}
        for name,a in self.actors.items():
            state=snap.find(a.id)
            if state is None:raise RuntimeError(name+' 상태 누락')
            t=state.get_transform();old=self.anchors[name]
            data.update({name+'_x_m':t.location.x,name+'_y_m':t.location.y,name+'_z_m':t.location.z,
                         name+'_yaw_deg':t.rotation.yaw,name+'_speed_m_s':state.get_velocity().length(),
                         name+'_drift_m':math.hypot(t.location.x-old.location.x,t.location.y-old.location.y),
                         name+'_yaw_drift_deg':abs((t.rotation.yaw-old.rotation.yaw+180)%360-180),
                         name+'_gap_m':polygon_distance(moving,polygon(a.bounding_box,t,self.ref)),
                         name+'_sensor_active':sensor_listening(self.sensors[name]) and snap.find(self.sensors[name].id) is not None})
        return data

    def validate(self,data):
        for name in self.actors:
            if data[name+'_speed_m_s']>.1 or data[name+'_drift_m']>.1 or data[name+'_yaw_drift_deg']>.5:
                raise RuntimeError(name+' 정지 유지 실패')
            if data[name+'_gap_m']<.3:raise RuntimeError(name+' 실제 차체 간격0.3m 미달')
            if not data[name+'_sensor_active']:raise RuntimeError(name+' 충돌 센서 상태 누락')

    def stop_sensors(self):
        for s in self.sensors.values():
            s.stop()
            if sensor_listening(s):raise RuntimeError('배치 차량 센서 수신 종료 실패')
