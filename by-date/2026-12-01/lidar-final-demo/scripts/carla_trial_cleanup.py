"""소유 객체를 동기식 모드에서 먼저 제거하고 원래 설정을 마지막에 복원한다."""
import json
from pathlib import Path
import time
import carla


def cleanup_owned(client,world,owned,original,log_path):
    report={};events=[]
    def record(stage,**values):
        events.append(dict(stage=stage,wall_s=time.monotonic(),**values))
        Path(log_path).write_text(json.dumps(events,ensure_ascii=False,indent=2))
    record('정리 시작')
    sensors=[(n,a) for n,a in owned if a.type_id.startswith('sensor.')]
    other=[(n,a) for n,a in owned if not a.type_id.startswith('sensor.')]
    for name,a in sensors:
        if a.is_listening:a.stop()
        record('센서 수신 중지',name=name,actor_id=a.id)
    sync=world.get_settings().synchronous_mode
    def advance():
        if sync:return world.tick(5)
        return world.wait_for_tick(5).frame
    record('수신 중지 후 프레임 완료',frame=advance())
    for label,group in [('센서',sensors),('차량과 보행자',other)]:
        if not group:continue
        record(label+' 제거 요청',actor_ids=[a.id for _,a in group])
        responses=client.apply_batch_sync([carla.command.DestroyActor(a.id) for _,a in group],sync)
        advance();snapshot=world.get_snapshot()
        for (name,a),response in zip(group,responses):
            absent=snapshot.find(a.id) is None
            report[name]=dict(cleanup_status='성공' if absent and not response.has_error() else '실패',
                cleanup_method='동기식 배치 제거 후 새 프레임 부재 확인',actor_id=a.id,confirmed_frame=snapshot.frame,
                absent=absent,rpc_error=response.error if response.has_error() else None)
        record(label+' 제거 확인',frame=snapshot.frame,items={n:report[n] for n,_ in group})
        if any(report[n]['cleanup_status']!='성공' for n,_ in group):raise RuntimeError(label+' 제거 확인 실패')
    advance();advance()
    live={a.id for a in world.get_actors()};remaining=[a.id for _,a in owned if a.id in live]
    record('모드 복원 전 모든 소유 객체 부재 확인',remaining=remaining)
    if remaining:raise RuntimeError('객체 잔류 상태에서 실행 모드 복원하지 않음')
    world.apply_settings(original);record('원래 월드 설정 복원')
    if original.synchronous_mode:world.tick(5)
    else:world.wait_for_tick(5)
    record('복원 후 서버 응답 확인',version=client.get_server_version(),frame=world.get_snapshot().frame)
    return report
