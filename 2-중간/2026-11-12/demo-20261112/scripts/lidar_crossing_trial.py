"""A 좌회전 대기 → 센서로 B 직진 통과 확인 → A 좌회전 기초 연결 시험.

한 대의 상대와 사전 확인한 도로에 한정. 일반 교차로 안전 보장/차량 분류 아님.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import queue
import struct
import time
import traceback
import carla
from minimal_drive_stop import pose,destroy_and_confirm
from cross_turn_encounter_trial import settings_values
from left_turn_lidar_probe import lane_route,chase
from turn_route_follower import RouteFollower


def observed_groups(packets):
    """지도에서 확인한 상대 직진 차로 내 일반 라이다 점만 사용한다."""
    xs=[]
    for t,raw in packets:
        matrix=t.get_matrix()
        for x,y,z,i in struct.iter_unpack('<ffff',raw):
            v=(x,y,z,1)
            p=[sum(matrix[k][j]*v[j] for j in range(4)) for k in range(3)]
            if 176<p[0]<225 and -174.4<p[1]<-171.8 and .5<p[2]<1.9:xs.append(p[0])
    groups=[]
    for x in sorted(xs):
        if not groups or x-groups[-1][-1]>1.5:groups.append([])
        groups[-1].append(x)
    return [dict(x=sum(g)/len(g),min_x=g[0],max_x=g[-1],points=len(g)) for g in groups if len(g)>=4 and g[-1]-g[0]<6]


class PassageEvidence:
    def __init__(self):
        self.previous=None;self.start_x=None;self.clear=0;self.allowed=False

    def update(self,ts,groups):
        if self.allowed:return True
        if self.previous and ts-self.previous[0]>.6:
            self.previous=None;self.start_x=None;self.clear=0
        if self.previous:
            matches=[g for g in groups if abs(g['x']-self.previous[1])<1.5]
        else:matches=[g for g in groups if g['x']>200]
        if not matches:
            self.clear=0
            return False
        g=max(matches,key=lambda g:g['points'])
        if self.start_x is None:self.start_x=g['x']
        self.previous=(ts,g['x'])
        # 센서로 관측한 이동 증거만 사용한다.
        moving_west=self.start_x-g['x']>6
        blocked=any(h['max_x']>=194 and h['min_x']<=207 for h in groups)
        self.clear=self.clear+1 if moving_west and g['max_x']<192 and not blocked else 0
        self.allowed=self.clear>=3
        return self.allowed


def run(out):
    out.mkdir(parents=True,exist_ok=False)
    result=dict(status='실패',errors=[],cleanup={},collisions=[],events=[],
        scope='한 상대 차량의 직진을 센서로 확인한 뒤 좌회전하는 제한된 시험',
        limits='다중 차량·가림·오분류·상대 재진입 미검증. 정답은 평가용 로그만 사용')
    world=None;camera=None;owned=[];vehicles={};rows=[];observations=[]
    scans=queue.Queue(maxsize=256);hits=queue.Queue();drops=[]
    try:
        c=carla.Client('localhost',2000);c.set_timeout(10);world=c.get_world();m=world.get_map()
        if not m.name.endswith('/Town04_Opt'):raise RuntimeError('Town04_Opt 필요')
        actors=world.get_actors()
        if any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in actors):raise RuntimeError('기존 객체 존재')
        result.update(actor_ids_before=sorted(a.id for a in actors),settings_before=settings_values(world),
                      server=c.get_server_version(),client=c.get_client_version(),map=m.name)
        camera=world.get_spectator().get_transform()
        j=next(a.get_junction() for a,b in m.get_topology() if a.is_junction and a.junction_id==1452)
        pairs=j.get_waypoints(carla.LaneType.Driving);followers={};routes={}
        for name,road,lane,color in [('A',1479,-1,'20,120,255'),('B',1465,1,'255,130,20')]:
            entry,end=next((a,b) for a,b in pairs if a.road_id==road and a.lane_id==lane)
            route=lane_route(entry,end,road,lane);routes[name]=[pose(w.transform) for w in route]
            followers[name]=RouteFollower(routes[name])
            t=route[0].transform;t.location.z+=.3
            bp=world.get_blueprint_library().find('vehicle.tesla.model3');bp.set_attribute('color',color)
            bp.set_attribute('role_name','sensor_crossing_'+name)
            v=world.try_spawn_actor(bp,t)
            if v is None:raise RuntimeError('차량 생성 실패')
            vehicles[name]=v;owned.append((name,v));v.apply_control(carla.VehicleControl(brake=1))
            sensor=world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),carla.Transform(),attach_to=v)
            owned.append((name+'_collision',sensor));sensor.listen(lambda e,n=name:hits.put(dict(vehicle=n,frame=e.frame,other=e.other_actor.id)))
        result['routes']=routes
        settle=time.monotonic();low=None
        while time.monotonic()-settle<10:
            snap=world.wait_for_tick(2);ts=snap.timestamp.elapsed_seconds
            if all(v.get_velocity().length()<.05 for v in vehicles.values()):
                if low is None:low=ts
                if ts-low>=1:break
            else:low=None
        else:raise RuntimeError('초기 정지 실패')
        result['initial']={n:pose(v.get_transform()) for n,v in vehicles.items()}
        bp=world.get_blueprint_library().find('sensor.lidar.ray_cast')
        for k,v in dict(channels='32',range='45',points_per_second='96000',rotation_frequency='10',upper_fov='5',lower_fov='-20',sensor_tick='0').items():bp.set_attribute(k,v)
        lidar=world.spawn_actor(bp,carla.Transform(carla.Location(z=2.2)),attach_to=vehicles['A']);owned.append(('lidar',lidar))
        def callback(d):
            try:scans.put_nowait((d.timestamp,d.transform,bytes(d.raw_data)))
            except queue.Full:drops.append(d.frame)
        lidar.listen(callback);chase(world,vehicles['A'])
        print('5초 후 B 직진. A는 라이다로 B 통과를 확인할 때까지 대기합니다.',flush=True)
        started=time.monotonic();first=None;last_control=-1;last_observation=-1;window=[]
        evidence=PassageEvidence();released=False;low_since={};done=set();max_error=0
        while time.monotonic()-started<150:
            ts,t,raw=scans.get(timeout=1)
            if first is None:first=ts
            elapsed=ts-first
            window.append((ts,t,raw));window=[p for p in window if ts-p[0]<=.2]
            if world.get_snapshot().timestamp.elapsed_seconds-ts>.5:raise RuntimeError('센서 지연')
            if ts-last_control<.05:continue
            last_control=ts
            if not released and ts-last_observation>=.2:
                last_observation=ts;groups=observed_groups([(p[1],p[2]) for p in window])
                released=evidence.update(ts,groups)
                observations.append(dict(sim_s=elapsed,groups=groups,released=released))
                if released:
                    result['events'].append(dict(event='센서 통과 확인 A 출발',sim_s=elapsed))
                    print(f'{elapsed:.1f}초: 센서로 B 통과 확인, A 좌회전 시작',flush=True)
            if not hits.empty():raise RuntimeError('충돌 이벤트')
            if drops:raise RuntimeError('센서 큐 누락')
            for name,v in vehicles.items():
                tr=v.get_transform();speed=v.get_velocity().length()
                steer,info=followers[name].update(tr.location.x,tr.location.y,math.radians(tr.rotation.yaw),ts)
                max_error=max(max_error,info['rear_path_error_m'])
                if info['rear_path_error_m']>.5 or speed>2.5:raise RuntimeError(name+' 경로/속도 제한 초과')
                permitted=elapsed>=5 and (name=='B' or released)
                final=info['remaining_m']<1.2
                if name in done or not permitted or final:
                    control=carla.VehicleControl(brake=1)
                    followers[name].last_steer=0
                else:
                    desired=min(1.2,max(.35,.65*info['remaining_m']))
                    control=carla.VehicleControl(steer=steer,manual_gear_shift=True,gear=1)
                    if speed>desired+.12:control.brake=.25
                    else:control.throttle=max(.06,min(.22,.25*(desired-speed)))
                v.apply_control(control)
                if final and speed<=.1:
                    low_since.setdefault(name,ts)
                    if ts-low_since[name]>=1:done.add(name)
                else:low_since.pop(name,None)
                rows.append(dict(sim_s=elapsed,wall_s=time.monotonic()-started,vehicle=name,
                    x=tr.location.x,y=tr.location.y,speed_m_s=speed,throttle=control.throttle,
                    brake=control.brake,steer=control.steer,permitted=permitted,**info))
            chase(world,vehicles['A'])
            if len(done)==2:
                result.update(status='센서 대기·B 직진·A 좌회전 후 정지 완료',sim_s=elapsed,
                    wall_s=time.monotonic()-started,max_path_error_m=max_error,
                    queue_dropped_control_end=len(drops))
                lidar.stop()
                break
        else:raise RuntimeError('150초 제한 초과')
        print(result['status'],flush=True);time.sleep(3)
    except (Exception,KeyboardInterrupt):
        result['errors'].append(traceback.format_exc());print(result['errors'][-1],flush=True)
    finally:
        for v in vehicles.values():
            try:v.apply_control(carla.VehicleControl(brake=1))
            except Exception:pass
        for name,a in reversed(owned):
            item=result['cleanup'][name]={}
            try:
                if a.type_id.startswith('sensor.') and a.is_listening:a.stop()
                destroy_and_confirm(world,a,item,5)
            except Exception:result['errors'].append(traceback.format_exc())
        while not hits.empty():result['collisions'].append(hits.get_nowait())
        if world is not None and camera is not None:
            try:
                world.get_spectator().set_transform(camera)
                result.update(actor_ids_after=sorted(a.id for a in world.get_actors()),settings_after=settings_values(world))
                if result['actor_ids_before']!=result['actor_ids_after'] or result['settings_before']!=result['settings_after']:raise RuntimeError('복원 불일치')
            except Exception:result['errors'].append(traceback.format_exc())
        if result['errors'] or result['collisions']:result['status']='실패'
        result['queue_dropped']=len(drops)
        if drops:
            result['status']='실패'
            result['errors'].append('센서 큐 누락 발생')
        if rows:
            with (out/'vehicles.csv').open('x',newline='') as f:
                writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        (out/'observations.json').write_text(json.dumps(observations,ensure_ascii=False,indent=2))
        (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
        (out/'executed_lidar_crossing_trial.py').write_bytes(Path(__file__).read_bytes())
    print(result['status'],out,flush=True)
    return int(result['status']=='실패')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True)
    raise SystemExit(run(p.parse_args().output))
