"""팀원 PC의 파일·Python·CARLA 버전 확인. --server 때만 서버에 읽기 요청."""
import argparse
import importlib.metadata
import json
import platform
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]


def check(server=False):
    errors=[]
    print('Python:',platform.python_version(),'CPU 구조:',platform.machine())
    if sys.version_info[:2]!=(3,10):errors.append('검증 환경은 Python3.10입니다. 다른 버전에서는 CARLA API 호환부터 확인하세요.')
    if platform.system()!='Linux' or platform.machine() not in ('x86_64','AMD64'):errors.append('이 묶음의 실제 검증은 Ubuntu x86_64에서 했습니다.')
    for name in ('scripts/yongam_complete_trial.py','scripts/yongam_urban_scene.py','maps/yongam-v1/load_map.py','maps/yongam-v1/signs/text-spans.json','maps/yongam-sidewalk-v1/landscape-assets.json','maps/yongam-parking-v3/yongam_map.xodr','maps/yongam-parking-v3/korean-shops-v13.json','configs/yongam/complete-v14.json','configs/yongam/complete-none-v14.json'):
        if not (ROOT/name).is_file():errors.append('필수 파일 누락: '+name)
    for name in ('scripts/yongam_t_signal.py','scripts/verify_yongam_entry_arrival.py','maps/yongam-parking-v3/yongam_signal_map.xodr','maps/yongam-parking-v3/korean-shops-signal-v4.json','configs/yongam/complete-signal-v7.json'):
        if not (ROOT/name).is_file():errors.append('11월2일 신호 시연 필수 파일 누락: '+name)
    for name in ('scripts/yongam_background_traffic.py','scripts/verify_yongam_flow.py','scripts/verify_yongam_stopline.py','maps/yongam-parking-v3/korean-shops-signal-v9.json','maps/yongam-parking-v3/outer-shop-signs-v1.json','configs/yongam/complete-signal-v15.json'):
        if not (ROOT/name).is_file():errors.append('11월3일 연속 주행 필수 파일 누락: '+name)
    for name in ('scripts/yongam_direction_markings.py','maps/yongam-parking-v3/direction-markings-v2.json'):
        if not (ROOT/name).is_file():errors.append('방향 노면표시 필수 파일 누락: '+name)
    for name in ('configs/yongam/complete-signal-v19.json','maps/yongam-parking-v3/korean-shops-signal-v13.json','maps/yongam-parking-v3/yongam_t_leftonly_map.xodr','maps/yongam-parking-v3/direction-markings-v5.json','scripts/yongam_t_lane_scenario.py','scripts/yongam_t_crosswalks.py','scripts/yongam_telemetry.py','scripts/serve_yongam_monitor.py','ui/telemetry.html'):
        if not (ROOT/name).is_file():errors.append('11월4일 최신 시연 필수 파일 누락: '+name)
    try:
        for name in ('configs/yongam/complete-signal-v20.json','scripts/yongam_monitor_analysis.py','scripts/yongam_experiments.py','scripts/yongam_distance_baseline.py'):
            if not (ROOT/name).is_file():errors.append('중간발표 버전 필수 파일 누락: '+name)
        version=importlib.metadata.version('carla');print('CARLA Python API:',version)
        if version!='0.9.15':errors.append('서버와 API를0.9.15로 맞추세요.')
        import carla
        if server:
            c=carla.Client('localhost',2000);c.set_timeout(5);w=c.get_world();print('서버:',c.get_server_version(),'맵:',w.get_map().name)
            if c.get_server_version()!='0.9.15':errors.append('서버 버전이0.9.15가 아닙니다.')
            if w.get_settings().synchronous_mode:errors.append('다른 동기식 시험이 실행 중입니다.')
            active=[a.type_id for a in w.get_actors() if a.type_id.startswith(('vehicle.','walker.','sensor.'))]
            if active:errors.append('다른 시험 객체가 있습니다: '+', '.join(active[:5]))
    except Exception as e:errors.append(type(e).__name__+': '+str(e))
    for message in errors:print('확인 필요:',message)
    print('검사 결과:', '통과' if not errors else '중단/보완 필요')
    return int(bool(errors))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--server',action='store_true');raise SystemExit(check(p.parse_args().server))
