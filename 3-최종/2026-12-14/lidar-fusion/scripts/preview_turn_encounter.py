"""회전 중 마주침 후보의 정지 배치만 표시. 주행·협의·맵 변경 없음."""
import json
import time
import tempfile
import traceback
from pathlib import Path

import carla
from minimal_drive_stop import pose, destroy_and_confirm


def main():
    root = Path(__file__).resolve().parents[1]
    out = Path(tempfile.mkdtemp(prefix='turn-encounter-layout-', dir=root/'results'))
    result = {'scope': '회전 접근 후보 정지 배치; 주행 미검증', 'errors': [],
              'cleanup': {}, 'manufacturer_policy': '제조사 구분 없이 동일한 차량별 규칙',
              'collision_status': '미측정: 이번 배치에는 충돌 센서 없음'}
    owned = []
    world = None
    camera = None
    try:
        client = carla.Client('localhost', 2000)
        client.set_timeout(5)
        world = client.get_world()
        m = world.get_map()
        if not m.name.endswith('/Town03_Opt'):
            raise RuntimeError('Town03_Opt가 아님: 맵 변경 없이 중단')
        if world.get_settings().synchronous_mode:
            raise RuntimeError('동기 모드에서는 실행하지 않음')
        actors = world.get_actors()
        if any(a.type_id.startswith(('vehicle.', 'walker.', 'sensor.')) for a in actors):
            raise RuntimeError('기존 차량·보행자·센서가 있어 중단')
        result.update(map=m.name, server_version=client.get_server_version(),
                      client_version=client.get_client_version(),
                      actor_ids_before=sorted(a.id for a in actors), placements={})
        camera = world.get_spectator().get_transform()
        # 지도상의 차로 중심에 투영. A: 가지 도로→동쪽, B: 동쪽→가지 도로.
        specs = [('A', 170.63, 88.0, '30,120,255'),
                 ('B', 206.0, 58.8, '255,110,20'),
                 ('PARKED', 194.0, 62.3, '100,100,100')]
        for name, x, y, color in specs:
            w = m.get_waypoint(carla.Location(x=x, y=y), project_to_road=True,
                               lane_type=carla.LaneType.Driving)
            if w is None or w.transform.location.distance(carla.Location(x=x,y=y,z=w.transform.location.z)) > 1:
                raise RuntimeError(name+' 차로 중심 검증 실패')
            t = w.transform
            t.location.z += .35
            bp = world.get_blueprint_library().find('vehicle.tesla.model3')
            bp.set_attribute('role_name', 'turn_encounter_preview_'+name)
            bp.set_attribute('color', color)
            actor = world.try_spawn_actor(bp, t)
            if actor is None:
                raise RuntimeError(name+' 생성 실패; 재시도하지 않음')
            owned.append((name, actor))
            actor.apply_control(carla.VehicleControl(brake=1, hand_brake=True))
            result['placements'][name] = dict(id=actor.id, pose=pose(t),
                                               road_id=w.road_id, lane_id=w.lane_id,
                                               lane_width_m=w.lane_width)
            world.debug.draw_string(t.location+carla.Location(z=2), name,
                                    color=carla.Color(255,255,0), life_time=60)
        world.get_spectator().set_transform(carla.Transform(
            carla.Location(x=181,y=74,z=48), carla.Rotation(pitch=-88,yaw=-90)))
        arrows = [((170.6,86),(170.6,77)), ((173,71),(183,63)),
                  ((204,58.8),(187,58.8)), ((182,61),(169,75))]
        for a,b in arrows:
            world.debug.draw_arrow(carla.Location(x=a[0],y=a[1],z=.5),
                                   carla.Location(x=b[0],y=b[1],z=.5),
                                   thickness=.12, arrow_size=.5,
                                   color=carla.Color(255,200,0), life_time=60)
        print('A: 옆길에서 우회전 / B: 맞은편에서 좌회전 / PARKED: 차로 방해', flush=True)
        print('60초 정지 배치 표시. 화살표는 의도 표시이며 검증된 주행 경로가 아닙니다.', flush=True)
        print('결과 경로: '+str(out), flush=True)
        deadline = time.monotonic()+60
        result['max_observed_speed_m_s'] = 0
        while time.monotonic() < deadline:
            snap = world.wait_for_tick(5)
            for name, actor in owned:
                state = snap.find(actor.id)
                if state is None:
                    raise RuntimeError(name+' 상태 누락')
                speed = state.get_velocity().length()
                result['max_observed_speed_m_s'] = max(result['max_observed_speed_m_s'], speed)
            time.sleep(.1)
        result['status'] = '정지 배치 표시 완료; 회전·접근·양보 미검증'
    except Exception:
        result['errors'].append(traceback.format_exc())
        result['status'] = '실패'
    finally:
        for name, actor in reversed(owned):
            item = result['cleanup'][name] = {}
            try:
                destroy_and_confirm(world, actor, item, 5)
            except Exception:
                result['errors'].append(traceback.format_exc())
        if camera is not None:
            try:
                world.get_spectator().set_transform(camera)
                result['actor_ids_after'] = sorted(a.id for a in world.get_actors())
                if result['actor_ids_after'] != result['actor_ids_before']:
                    raise RuntimeError('기존 객체 목록과 다름')
            except Exception:
                result['errors'].append(traceback.format_exc())
        with (out/'summary.json').open('x') as f:
            json.dump(result, f, ensure_ascii=False, indent=2)
    print(json.dumps({'status':result.get('status'), 'errors':result['errors'],
                      'cleaned':len(result['cleanup'])}, ensure_ascii=False), flush=True)
    return 1 if result['errors'] else 0


if __name__ == '__main__':
    raise SystemExit(main())
