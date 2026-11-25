"""모든 객체를 미리 배치한 상태에서 A와 M을 실제 제어로 출발 구간 주행.

M의 앞차 추종에는 시험 관리용 A 상태를 사용하며 A 판단에는 이 정보를 전달하지 않는다.
"""
import csv
import json
import math
import time
import carla
from minimal_drive_stop import pose
from t_junction_passage_test import steering_geometry
from yongam_motorcycle import motorcycle_geometry
from yongam_extended_routes import chain,approach_with_body_margin
from turn_route_follower import RouteFollower
from yongam_routes import rectangle,road_contains
from t_junction_fixture import polygon_distance
from yongam_lidar_follow import WestLidar,world_points
from yongam_complete_support import observed_route_risk


def motorcycle_intro_route(m,start_s=75.):
    return chain(m,[(5,-1),(214,-1),(1,1)],start_s,27.)


def drive(world,vehicles,events,scans,eval_scans,out,ramp,support_contacts,walker,config=None,north_traffic=None,telemetry=None):
    config=config or {}
    m=world.get_map();routes={'A':approach_with_body_margin(m,config.get('A_start_s',85.)),'M':motorcycle_intro_route(m,config.get('M_start_s',75.))}
    if telemetry is not None:telemetry.configure(route=routes['A'])
    config=config or {};followers={};done=set();low={};rows=[];sensor=WestLidar(roi=(-160.,160.,-180.,110.));first=world.get_snapshot().timestamp.elapsed_seconds;wall=time.monotonic();minimum_gap=1e9;moving_gap=1e9;pressure=False;pressure_at=None
    ids={n:v.id for n,v in vehicles.items()};report=dict(status='진행 중',actor_id=ids['A'],actor_ids_at_start=ids,absolute_start_sim_s=first,objects_spawned_before_driving=True)
    for _ in range(40):world.tick(10)
    for n in routes:
        v=vehicles[n];g=motorcycle_geometry(v) if n=='M' else steering_geometry(v.get_physics_control(),v.get_transform(),v.bounding_box)
        followers[n]=RouteFollower(routes[n],g['wheelbase_m'],g['rear_x_m'],g['max_angle_deg'],lookahead=3.5 if n=='M' else config.get('A_lookahead_m',1.5))
    last_log=-10
    timings=[]
    try:
        while time.monotonic()-wall<150:
            frame_wall_start=time.monotonic()
            world.tick(10);now=world.get_snapshot().timestamp.elapsed_seconds-first;tick_s=time.monotonic()-frame_wall_start
            if config.get('fixed_camera'):
                from yongam_follow_camera import fixed_follow
                fixed_follow(world.get_spectator(),vehicles['A'].get_transform())
            # A의앞경로25m와차체여유3m를포함한관측영역. 무관한외벽군집계산을줄인다.
            roi=sensor.roi
            if config.get('route_roi'):
                i=min(followers['A'].index,len(routes['A'])-1);pts=routes['A'][max(0,i-6):i+55]
                roi=(min(p['x'] for p in pts)-3.,max(p['x'] for p in pts)+3.,min(p['y'] for p in pts)-3.,max(p['y'] for p in pts)+3.)
            while not scans.empty():
                ts,tr,raw=scans.get_nowait();sensor.ingest_points(ts,world_points(tr,raw,roi))
            while not eval_scans.empty():eval_scans.get_nowait()
            while not events.empty():
                hit=events.get_nowait()
                if hit['vehicle']=='W' and hit['other']==ramp.id:support_contacts.append(dict(**hit,classification='알려진 경사로 보행 접촉',W_pose=pose(walker.get_transform())))
                else:
                    events.put(hit);raise RuntimeError('출발 구간 충돌 이벤트')
            polys={};progress={}
            for n in routes:
                v=vehicles[n];tr=v.get_transform();speed=v.get_velocity().length();b=v.bounding_box
                steer,info=followers[n].update(tr.location.x,tr.location.y,math.radians(tr.rotation.yaw),now);progress[n]=info
                if n=='A' and config.get('pressure_enabled',True) and not pressure and info['path_progress_m']>=config.get('pressure_trigger_progress_m',22.):pressure=True;pressure_at=now;print(f'{now:.1f}초: M 급가속 후 근접 추종 시작',flush=True)
                polys[n]=rectangle(pose(tr),(b.extent.x,b.extent.y),(b.location.x,b.location.y))
                samples=polys[n]+[((a[0]+b[0])/2,(a[1]+b[1])/2) for a,b in zip(polys[n],polys[n][1:]+polys[n][:1])]
                if info['rear_path_error_m']>.5 or not all(road_contains(m,*p) for p in samples):raise RuntimeError(n+' 출발 경로/차체 이탈')
                i=min(followers[n].index,len(routes[n])-1);ahead=routes[n][i:i+(14 if n=='M' else 18)]
                curve=any(abs((p['yaw']-routes[n][i]['yaw']+180)%360-180)>5 for p in ahead)
                cruise=config.get('M_burst_m_s',11.) if n=='M' and pressure else config.get('cruise_m_s',8.5)
                rolling=config.get('rolling_handoff',False)
                corner=config.get('M_curve_m_s',2.6) if n=='M' else config.get('A_curve_m_s',2.6)
                target=(corner if curve else cruise) if rolling else min(corner if curve else cruise,math.sqrt(max(0.,3.*(info['remaining_m']-.25))))
                threat=None;gap=None;catch_up=False
                if n=='M':
                    gap=polygon_distance(polys['A'],polys['M'])
                    desired_gap=config.get('M_standoff_m',(1.8+.1*vehicles['A'].get_velocity().length()) if pressure else 6.)
                    catch_up=pressure and gap>desired_gap+1. and not curve
                    target=min(target,max(0.,vehicles['A'].get_velocity().length()+1.2*(gap-desired_gap)))
                else:
                    threat=observed_route_risk(dict(x=tr.location.x,y=tr.location.y,speed=speed),routes[n],i,sensor.tracks)
                    if threat is not None:target=0.
                u=carla.VehicleControl(steer=steer,manual_gear_shift=n!='M',gear=1 if n!='M' else 0)
                if now<3 or (not rolling and info['remaining_m']<.35) or n in done or target<=0:u.brake=1.
                elif speed>target+.1:u.brake=min(.65,max(.06,.3*(speed-target)))
                else:u.throttle=max(.05,min(.85 if catch_up else .65 if n=='M' else .45,.45*(target-speed)))
                if speed>(12. if n=='M' else 10.):raise RuntimeError(n+' 출발 속도 초과')
                v.apply_control(u);rows.append(dict(vehicle=n,sim_s=now,wall_s=time.monotonic()-wall,**pose(tr),speed_m_s=speed,target_m_s=target,throttle=u.throttle,brake=u.brake,steer=u.steer,observed_threat_id=threat,pressure_active=pressure,bumper_gap_m=gap,burst_acceleration=catch_up,**info))
                if telemetry is not None and n=='A':
                    display=dict(rows[-1],frame=world.get_snapshot().frame,state='출발·교차로 접근',target_speed_m_s=target,
                        sensor_reason='진행 경로의 관측 공간 확인' if threat is None else '진행 경로의 관측 물체 때문에 감속',
                        lidar_age_s=None if sensor.latest is None else world.get_snapshot().timestamp.elapsed_seconds-sensor.latest)
                    telemetry.publish(display,lambda:[p for _,pts in sensor.window for p in pts],sensor.tracks,routes[n],i)
                if info['remaining_m']<.35 and speed<.1:
                    low.setdefault(n,now)
                    if now-low[n]>=1:done.add(n)
                else:low.pop(n,None)
            if north_traffic is not None:north_traffic.update(now,progress['A']['remaining_m'])
            gap=polygon_distance(polys['A'],polys['M']);minimum_gap=min(minimum_gap,gap)
            if vehicles['A'].get_velocity().length()>2 and vehicles['M'].get_velocity().length()>2:moving_gap=min(moving_gap,gap)
            if gap<.5:raise RuntimeError('출발 A-M 간격0.5m 미달')
            if not config.get('fixed_camera'):
                t=vehicles['A'].get_transform();a=math.radians(t.rotation.yaw);back,height,pitch=(12,6,-23) if config.get('fixed_camera') else (16,7,-25)
                world.get_spectator().set_transform(carla.Transform(carla.Location(x=t.location.x-back*math.cos(a),y=t.location.y-back*math.sin(a),z=t.location.z+height),carla.Rotation(yaw=t.rotation.yaw,pitch=pitch)))
            if now-last_log>=10:
                state='C/B 선행 접근' if north_traffic is not None and north_traffic.started_at is not None else 'B/C 대기'
                print(f'외곽 출발 {now:.1f}초: 처음부터 배치된 A/M 주행, {state}',flush=True);last_log=now
            if done=={'A','M'} or (config.get('rolling_handoff') and progress['A']['remaining_m']<.7):
                report['rolling_handoff']=config.get('rolling_handoff',False)
                report['handoff_speeds_m_s']={n:v.get_velocity().length() for n,v in vehicles.items() if n in ('A','M')}
                report.update(status='외곽 출발 완료',sim_s=now,wall_s=time.monotonic()-wall,final_pose=pose(vehicles['A'].get_transform()),M_final_pose=pose(vehicles['M'].get_transform()),lidar_frames=sensor.frames,min_A_M_body_gap_m=minimum_gap,min_moving_A_M_body_gap_m=None if moving_gap==1e9 else moving_gap,pressure_started_s=pressure_at,peak_speed_km_h={n:max(r['speed_m_s'] for r in rows if r['vehicle']==n)*3.6 for n in ('A','M')});return report
            processing=time.monotonic()-frame_wall_start
            timings.append(dict(sim_s=now,world_tick_s=tick_s,processing_s=processing,control_s=processing-tick_s))
            time.sleep(max(0.,config.get('fixed_delta_s',.05)-processing))
        raise RuntimeError('출발 구간 시간 제한')
    finally:
        if timings:
            values=sorted(r['processing_s'] for r in timings);dt=config.get('fixed_delta_s',.05)
            report['frame_timing']=dict(frames=len(values),mean_processing_s=sum(values)/len(values),p95_processing_s=values[int(.95*(len(values)-1))],over_budget_frames=sum(v>dt for v in values),target_hz=1/dt)
            (out/'intro-frame-timings.json').write_text(json.dumps(timings))
        (out/'intro-summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
        with (out/'intro-vehicles.csv').open('x',newline='') as f:
            if rows:
                w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
