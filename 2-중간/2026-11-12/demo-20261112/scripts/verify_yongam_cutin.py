"""저장된 실측 CSV 검증. 새로운 시험이나 차량 제어는 하지 않는다."""
import argparse
import csv
import json
from pathlib import Path


def verify(out):
    summary=json.loads((out/'summary.json').read_text())
    rows=list(csv.DictReader((out/'vehicles.csv').open()))
    a=[r for r in rows if r['vehicle']=='A']
    begin=next((e['sim_s'] for e in summary['events'] if e['event']=='시나리오 B 차로 변경 출발'),None)
    end=next((e['sim_s'] for e in summary['events'] if e['event']=='평가용 B 차로 변경 완료'),None)
    interaction=[r for r in a if begin is not None and end is not None and begin<=float(r['sim_s'])<=end]
    peak=max(interaction,key=lambda r:float(r['speed_m_s']),default=None)
    after_peak=[] if peak is None else [r for r in interaction if float(r['sim_s'])>=float(peak['sim_s'])]
    low=min(after_peak,key=lambda r:float(r['speed_m_s']),default=None)
    recovery=[r for r in a if end is not None and end<float(r['sim_s'])<end+12 and r['state']=='주행']
    recovered=max(recovery,key=lambda r:float(r['speed_m_s']),default=None)
    brakes=[r for r in interaction if float(r['brake'])>0 and r['sensor_reason']=='관측 물체와 간격 조절']
    measured_drop=None if peak is None or low is None else float(peak['speed_m_s'])-float(low['speed_m_s'])
    measured_gain=None if recovered is None or low is None else float(recovered['speed_m_s'])-float(low['speed_m_s'])
    metrics=dict(
        trial=out.name,mode=summary['mode'],sensor_scope='서쪽 추종만 일반 라이다 기반. 교차로 최초 출발 허가는 개발용 정답 현재 위치.',
        status=summary['status'],collision_count=len(summary['collisions']),errors=summary['errors'],
        sim_s=summary.get('sim_s'),wall_s=summary.get('wall_s'),min_body_gap_m=summary.get('min_body_gap_m'),max_rear_error_m=summary.get('max_rear_error_m'),
        merge_start_s=begin,merge_complete_s=end,A_interaction_peak_m_s=None if peak is None else float(peak['speed_m_s']),
        A_later_min_m_s=None if low is None else float(low['speed_m_s']),A_drop_m_s=measured_drop,
        A_recovery_peak_m_s=None if recovered is None else float(recovered['speed_m_s']),A_recovery_gain_m_s=measured_gain,
        A_first_sensor_brake_s=None if not brakes else float(brakes[0]['sim_s']),
        A_max_interaction_brake=max((float(r['brake']) for r in interaction),default=None),
        lidar_frames=summary['lidar_frames'],lidar_dropped=summary['lidar_dropped'],
        cleanup_success=all(c.get('cleanup_status')=='성공' for c in summary['cleanup'].values()),
        actor_ids_restored=summary.get('actor_ids_before')==summary.get('actor_ids_after'),
        settings_restored=summary.get('settings_before')==summary.get('settings_after'),
        vehicles={n:dict(peak_m_s=max(float(r['speed_m_s']) for r in rows if r['vehicle']==n)) for n in 'ABC'})
    metrics['criteria']=dict(
        motion_completed=summary.get('motion_completed',False),
        merge_completed=end is not None,
        observed_braking_and_speed_drop=bool(brakes) and measured_drop is not None and measured_drop>.3,
        speed_recovered=measured_gain is not None and measured_gain>.5,
        no_collision_or_errors=not metrics['errors'] and metrics['collision_count']==0,
        cleaned_and_restored=all(metrics[k] for k in ('cleanup_success','actor_ids_restored','settings_restored')))
    metrics['all_criteria_passed']=all(metrics['criteria'].values())
    (out/'verified-metrics.json').write_text(json.dumps(metrics,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(metrics,ensure_ascii=False,indent=2))
    return 0 if metrics['all_criteria_passed'] else 1


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path)
    raise SystemExit(verify(p.parse_args().output))
