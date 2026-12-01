"""대형 차량 치수 읽기와 배치 후보 계산. 생성한 측정 차량만 정리한다."""
import argparse
import json
import math
from pathlib import Path
import time
import traceback

import carla
from minimal_drive_stop import destroy_and_confirm, pose, scalar_attributes
from two_vehicle_sequential_test import connect, write_json_new


def run(out):
    out.mkdir(exist_ok=False)
    report = dict(status='실패', errors=[], cleanup={}, scope='화물차 치수/정지 측정; 통과 시험 아님')
    world = truck = None
    before = settings = None
    try:
        client, world, pid = connect()
        before = sorted(a.id for a in world.get_actors())
        settings = scalar_attributes(world.get_settings())
        ref = world.get_map().get_waypoint_xodr(4, -1, 50).transform
        bp = world.get_blueprint_library().find('vehicle.carlamotors.european_hgv')
        bp.set_attribute('role_name', 'truck_dimensions_probe')
        spawn = carla.Transform(carla.Location(x=ref.location.x, y=ref.location.y, z=ref.location.z+.5), ref.rotation)
        truck = world.try_spawn_actor(bp, spawn)
        if truck is None:
            raise RuntimeError('화물차 생성 실패; 재시도 없음')
        truck.apply_control(carla.VehicleControl(throttle=0, brake=1, hand_brake=True))
        box = truck.bounding_box
        samples = []
        start = time.monotonic()
        first = low = None
        while time.monotonic()-start < 15:
            snap = world.wait_for_tick(3)
            a = snap.find(truck.id)
            if a is None:
                raise RuntimeError('화물차 상태 누락')
            now = snap.timestamp.elapsed_seconds
            first = now if first is None else first
            v = a.get_velocity()
            speed = math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z)
            samples.append(dict(frame=snap.frame, sim_s=now, speed_m_s=speed, pose=pose(a.get_transform())))
            if speed <= .05:
                low = now if low is None else low
            else:
                low = None
            if low is not None and now-low >= 2:
                break
        else:
            raise RuntimeError('화물차 정지 안정화 실제15초 제한')
        dimensions = dict(location=scalar_attributes(box.location), extent=scalar_attributes(box.extent), rotation=scalar_attributes(box.rotation))
        length, width = box.extent.x*2, box.extent.y*2
        # 왼쪽 외곽 n=-0.4. 주 통행 폭3.6m, 반대쪽 잔여 폭은 실제 크기로 검사한다.
        left_n = -.4
        right_n = left_n+width
        sedan_width = 2.163450002670288
        main_width, other_width = left_n+4, 4-right_n
        if length > 10 or width < 2.3 or width > 3.5:
            raise RuntimeError('준비된 경로/핵심 구간에 맞지 않는 화물차 크기')
        if not (sedan_width+.6 <= main_width < 2*sedan_width and other_width < sedan_width):
            raise RuntimeError('한 대 통행/두 대 나란히 통행 제한 조건 불충족')
        report.update(status='성공', pid=pid, map=world.get_map().name,
                      server=client.get_server_version(), client=client.get_client_version(),
                      model=truck.type_id, bounding_box=dimensions, length_m=length, width_m=width,
                      samples=samples, stopped_hold_sim_s=now-low,
                      plan=dict(truck_center_s_m=50, truck_left_n_m=left_n, truck_right_n_m=right_n,
                                truck_actor_s_m=50-box.location.x,
                                truck_actor_n_m=(left_n+right_n)/2-box.location.y,
                                main_open_width_m=main_width, other_side_width_m=other_width,
                                sedan_width_m=sedan_width,
                                note='화물차가 중앙선을 일부 침범한 통행 방해 상황. 일반적인 정상 주차 배치라고 주장하지 않음'),
                      limitations=['직선에 나란한 차체 외곽 기준; 모든 비스듬한 교행 불가능 증명 아님',
                                   '실제 통과/전체 장면 부하/충돌 아직 미검증'])
    except BaseException:
        report['errors'].append(traceback.format_exc())
        traceback.print_exc()
    finally:
        if truck is not None:
            try:
                destroy_and_confirm(world, truck, report['cleanup'], 5)
            except Exception:
                report['errors'].append(traceback.format_exc())
        if before is not None:
            try:
                report['actors_preserved'] = before == sorted(a.id for a in world.get_actors())
                report['settings_preserved'] = settings == scalar_attributes(world.get_settings())
                if not report['actors_preserved'] or not report['settings_preserved']:
                    raise RuntimeError('기존 객체/설정 변화')
            except Exception:
                report['errors'].append(traceback.format_exc())
        if report['errors']:
            report['status'] = '실패'
        write_json_new(out/'summary.json', report)
        print(json.dumps({k:v for k,v in report.items() if k!='samples'},ensure_ascii=False,indent=2))
    return 0 if report['status']=='성공' else 1


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    raise SystemExit(run(p.parse_args().output))
