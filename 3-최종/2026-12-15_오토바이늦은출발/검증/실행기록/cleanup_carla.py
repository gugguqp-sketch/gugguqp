"""중단한 시연 판이 남긴 것 정리: 시연 프로세스가 없을 때만, 비동기로 되돌리고 시연 객체(역할 이름 autopilot/pedestrian/front)만 지운다."""
import subprocess, sys, time
import carla
if subprocess.run(['pgrep', '-f', '[y]ongam_busy_intersection[.]py'], capture_output=True).stdout.strip():
    sys.exit('시연 프로세스가 아직 있습니다. 정리하지 않습니다.')
c = carla.Client('localhost', 2000); c.set_timeout(10.)
w = c.get_world()
if w.get_settings().synchronous_mode:
    w.tick()
mine = [a for a in w.get_actors() if not a.type_id.startswith(('traffic.', 'spectator', 'static.'))
        and a.attributes.get('role_name') in ('autopilot', 'pedestrian', 'front')]
mine_ids = {a.id for a in mine}
others = [a for a in w.get_actors() if not a.type_id.startswith(('traffic.', 'spectator', 'static.')) and a.id not in mine_ids]
sensors = [a for a in mine if a.type_id.startswith('sensor.')]
r = c.apply_batch_sync([carla.command.DestroyActor(a.id) for a in sensors]) + \
    c.apply_batch_sync([carla.command.DestroyActor(a.id) for a in mine if not a.type_id.startswith('sensor.')])
st = w.get_settings(); st.synchronous_mode = False; st.fixed_delta_seconds = None; w.apply_settings(st)
time.sleep(1.); w.wait_for_tick(5.)
left = [a.id for a in w.get_actors() if not a.type_id.startswith(('traffic.', 'spectator', 'static.'))]
print('지움', sum(not x.error for x in r), '/', len(mine), '| 다른 객체(건드리지 않음)', [(a.id, a.type_id) for a in others],
      '| 남은 비정적', left, '| sync', w.get_settings().synchronous_mode)
