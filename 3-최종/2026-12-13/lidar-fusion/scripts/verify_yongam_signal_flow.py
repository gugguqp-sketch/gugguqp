"""일반 신호등과 앞차를 둔 용암 T자 교차로의 LiDAR 판정 검증."""
from collections import Counter, deque
from datetime import datetime
import json
from pathlib import Path
from queue import SimpleQueue

import carla

from carla_trial_cleanup import cleanup_owned
from yongam_height_clearance_trial import read_measurement
from yongam_journey import TrafficFlow, returns
from yongam_parking_gate_scene import load_garage


def main():
    root = Path('results') / datetime.now().strftime('signal-flow-%Y%m%d-%H%M%S-%f')
    root.mkdir(parents=True)
    client = carla.Client('127.0.0.1', 2000)
    client.set_timeout(12)
    world = client.get_world()
    if world.get_settings().synchronous_mode or any(
        actor.type_id.startswith(('vehicle.', 'walker.', 'sensor.')) for actor in world.get_actors()
    ):
        raise RuntimeError('다른 시연을 종료한 후 실행하세요.')
    world = load_garage(client, world, root)
    original = world.get_settings()
    original_camera = world.get_spectator().get_transform()
    lamp = next(a for a in world.get_actors().filter('traffic.traffic_light')
                if a.get_opendrive_id() == '91001')
    original_signal = lamp.get_state(), lamp.is_frozen()
    road = world.get_map()
    stop = road.get_waypoint_xodr(4,-1,100.).transform.location
    owned, evidence = [], {}
    dt = .05
    try:
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = dt
        world.apply_settings(settings)
        bp = world.get_blueprint_library()
        vehicle_bp = bp.find('vehicle.audi.tt')
        scan_bp = bp.find('sensor.lidar.ray_cast')
        for key, value in dict(channels=64, range=45, points_per_second=220000,
                               rotation_frequency=10, upper_fov=5, lower_fov=-35,
                               dropoff_general_rate=0.).items():
            scan_bp.set_attribute(key,str(value))
        scans = SimpleQueue()
        sensor = world.spawn_actor(scan_bp, carla.Transform(
            carla.Location(x=stop.x+11, y=stop.y, z=stop.z+2.2),carla.Rotation(yaw=180)))
        owned.append(('LiDAR',sensor))
        sensor.listen(lambda d:scans.put((d.frame,d.timestamp,d.transform,bytes(d.raw_data))))
        lamp.freeze(True)
        for case in ('green-departure','red-departure','empty-green'):
            flow = TrafficFlow(stop)
            frames, cloud = [], deque(maxlen=2)
            def pose(distance):
                return carla.Transform(carla.Location(x=stop.x+2-distance,y=stop.y,z=stop.z+.08),
                                       carla.Rotation(yaw=180))
            lead = world.spawn_actor(vehicle_bp,pose(0.)) if case!='empty-green' else None
            if lead is not None:
                owned.append((case,lead))
                lead.set_simulate_physics(False)
            lamp.set_state(carla.TrafficLightState.Red)
            departure_s = 2.
            for step in range(100):
                elapsed = round(dt*step,3)
                moving = max(0., elapsed-departure_s)
                if step == 40 and case!='red-departure':
                    lamp.set_state(carla.TrafficLightState.Green)
                if lead is not None:
                    lead.set_transform(pose(min(17., 2*moving*moving)))
                frame = world.tick()
                packet = read_measurement(scans,frame,True)
                if packet is None:
                    raise RuntimeError(f'LiDAR 프레임 누락 {frame}')
                if step%3==0:
                    cloud.append(returns(packet,stop.z))
                    inference = flow.update(elapsed,[p for scan in cloud for p in scan])
                    reference = str(lamp.get_state()).lower()
                    frames.append(dict(time_s=elapsed,reference=reference,**inference))
            if lead is not None:
                lead.set_transform(carla.Transform(carla.Location(z=-50)))
            evidence[case]=frames
            print(case, dict(Counter(r['estimate'] for r in frames)), flush=True)
    finally:
        lamp.set_state(original_signal[0])
        lamp.freeze(original_signal[1])
        world.get_spectator().set_transform(original_camera)
        cleanup_owned(client,world,owned,original,root/'cleanup.json')
    (root/'flow.json').write_text(json.dumps(evidence,ensure_ascii=False,indent=2)+'\n')
    print(root,flush=True)


if __name__=='__main__':
    main()
