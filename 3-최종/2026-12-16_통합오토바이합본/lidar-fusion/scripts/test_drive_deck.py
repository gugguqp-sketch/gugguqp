"""주차층 단독 시험. 센서 외 위치 정보는 초기 배치, 관찰 및 채점에만 사용."""
import sys, time, json
from pathlib import Path
from lidar_parking_bridge import deck_sensor
import carla
from yongam_height_clearance_trial import (garage_scene as scene, deck, cleanup_owned,
    steering_geometry, read_measurement)
import numpy as np

def run(client, world, layout, out):
    out.mkdir()
    original=world.get_settings()
    spectator=world.get_spectator()
    old=spectator.get_transform()
    owned=[]
    hits=[]
    try:
        settings=world.get_settings()
        settings.synchronous_mode=True
        settings.fixed_delta_seconds=.05
        world.apply_settings(settings)
        road=world.get_map()
        deck.build(world,owned,road,'early' if layout=='moving' else layout)
        bp=world.get_blueprint_library()
        pose=scene.road_transform(road,54,0,.35)
        ego=world.spawn_actor(bp.find('vehicle.tesla.model3'),pose)
        owned.append(('ego',ego))
        ego.apply_control(carla.VehicleControl(brake=1))
        col=world.spawn_actor(bp.find('sensor.other.collision'),carla.Transform(),attach_to=ego)
        owned.append(('collision',col))
        col.listen(lambda e:hits.append(e.other_actor.type_id))
        for _ in range(30):world.tick()
        box=ego.bounding_box
        geo=steering_geometry(ego.get_physics_control(),ego.get_transform(),box)

        q=deck_sensor(world,owned,ego,.05)
        from lidar_space import Space
        from yongam_deck_parking import DeckParking,edge_margins
        ref=DeckParking(road,geo,box,.05)
        alg=Space(geo,2*box.extent.x,2*box.extent.y,box.location.x,.05)
        history=[]
        last=''
        camera=scene.GarageCamera(road,spectator,.05)
        obstacle=None
        stopped=False
        for i in range(880):
            if (layout in ('obstacle','moving') and alg.phase=='reverse' and obstacle is None
                    and (layout=='obstacle' or ego.get_velocity().length()>.6)):
                scene.spawn_cube(world,owned,'test-obstacle',scene.road_transform(road,60.21,5.5,.62),1.12)
                obstacle=i
            if obstacle and i-obstacle>25 and alg.blocked and ego.get_velocity().length()<.04:
                stopped=True
                break
            packet=read_measurement(q,world.tick())
            p=ego.get_transform()
            ctrl=alg.step(packet.raw_data if packet else None,i*.05)
            steering,gas,brake,reverse=ctrl
            ego.apply_control(carla.VehicleControl(steer=steering,throttle=gas,brake=brake,reverse=reverse))
            s,t=ref.local(p.location)
            if alg.target is not None:
                ref.bay=s+alg.target-alg.nav.pose[0]
                ref.phase=alg.phase
            if reverse or alg.phase=='shift':ref.draw(world,camera,p)
            else:camera.update(p,s)
            row=[i,alg.phase,*np.round(alg.nav.pose,4),round(alg.v,3),round(s,4),round(t,4),round(p.rotation.yaw,3),alg.missing,alg.blocked,alg.target,alg.radius,len(alg.nav.landmarks),*ctrl]
            history.append(row)
            if i%60==0 or last!=alg.phase:print(row[:14])
            last=alg.phase
            if hits or (alg.phase in ('parked','no-space','lost') and ego.get_velocity().length()<.04):break
        nearest=round(56.1+(round((s-56.1)/2.74-.5)+.5)*2.74,2)
        edges=edge_margins([ref.local(v) for v in box.get_world_vertices(p)],nearest)
        report=dict(layout=layout,final_speed=ego.get_velocity().length(),phase=alg.phase,hits=hits,nearest=nearest,edges=edges,
                    gap=alg.gap,radius=alg.radius,events=alg.events,
                    verified=bool(not hits and alg.phase=='parked' and min(edges.values())>0 and abs(p.rotation.yaw)<5))
        report['expected_ok']=report['verified'] if layout!='full' else (
            not hits and alg.phase=='no-space' and not any(r[-1] for r in history) and report['final_speed']<.04)
        if layout in ('obstacle','moving'):
            report['insertion_tick']=obstacle
            report['expected_ok']=bool(stopped and not hits)
        if layout=='late':report['expected_ok']=report['verified'] and nearest==68.43
        if layout in ('early','original'):report['expected_ok']=report['verified'] and nearest==60.21
        if layout=='narrow':report['expected_ok']=report['verified'] and nearest==68.43
        print(report)
        (out/'report.json').write_text(json.dumps(report,indent=2))
        (out/'steps.json').write_text(json.dumps(history,default=float))
        return report['expected_ok']
    finally:
        cleanup_owned(client,world,owned,original,out/'cleanup.json')
        spectator.set_transform(old)
if __name__=='__main__':
    client=carla.Client('127.0.0.1',2000)
    client.set_timeout(15)
    world=client.get_world()
    if world.get_settings().synchronous_mode or any(a.type_id.startswith(('vehicle.','sensor.','walker.')) for a in world.get_actors()):
        raise RuntimeError('다른 주행 중')
    root=Path('results')/('scan-'+str(time.time_ns()))
    root.mkdir()
    print(root)
    world=scene.load_garage(client,world,root)
    results=[]
    for i,layout in enumerate(sys.argv[1:] or ['original']):
        results.append(run(client,world,layout,root/f'{i}-{layout}'))
    sys.exit(0 if all(results) else 1)
