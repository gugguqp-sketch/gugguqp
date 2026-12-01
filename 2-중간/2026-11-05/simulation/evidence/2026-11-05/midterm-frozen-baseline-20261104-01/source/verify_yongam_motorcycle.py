"""M 대응과 이후 B 차로 변경 대응이 실제로 이어졌는지 저장 CSV에서 검증."""
import argparse
import csv
import json
from pathlib import Path


def verify(out):
    s=json.loads((out/'summary.json').read_text());rows=list(csv.DictReader((out/'vehicles.csv').open()))
    a=[r for r in rows if r['vehicle']=='A'];b=[r for r in rows if r['vehicle']=='B']
    stop=s.get('turn_guard',{}).get('stop_at');resume=s.get('turn_guard',{}).get('resume_at')
    stopped=[r for r in a if stop is not None and resume is not None and stop<=float(r['sim_s'])<resume]
    merge_end=next((e['sim_s'] for e in s['events'] if e['event']=='평가용 B 차로 변경 완료'),None)
    interaction=[r for r in a if resume is not None and merge_end is not None and float(r['sim_s'])>resume and float(r['sim_s'])<=merge_end and float(r['x'])<-8]
    brake=[r for r in interaction if r['sensor_reason']=='관측 물체와 간격 조절' and float(r['brake'])>0]
    peak=max(interaction,key=lambda r:float(r['speed_m_s']),default=None)
    after_peak=[] if peak is None else [r for r in interaction if float(r['sim_s'])>=float(peak['sim_s'])]
    low=min(after_peak,key=lambda r:float(r['speed_m_s']),default=None)
    recovery=[r for r in a if merge_end is not None and merge_end<float(r['sim_s'])<merge_end+10 and r['state']=='주행']
    vmax=None if peak is None else float(peak['speed_m_s']);vmin=None if low is None else float(low['speed_m_s'])
    metrics=dict(trial=out.name,status=s['status'],mode=s['mode'],limitations=s['limitations'],errors=s['errors'],collisions=s['collisions'],
        sim_s=s.get('sim_s'),wall_s=s.get('wall_s'),min_body_gap_m=s.get('min_body_gap_m'),max_rear_error_m=s.get('max_rear_error_m'),
        M_stop_command_s=stop,M_resume_s=resume,M_passage_observed=s.get('turn_guard',{}).get('passage_observed'),
        A_min_speed_while_M_guard_m_s=min((float(r['speed_m_s']) for r in stopped),default=None),
        B_merge_complete_s=merge_end,after_M_B_interaction_samples=len(interaction),A_sensor_brake_during_B_merge_samples=len(brake),
        A_peak_during_B_interaction_m_s=vmax,A_later_low_during_B_interaction_m_s=vmin,
        A_speed_drop_during_B_merge_m_s=None if vmax is None or vmin is None else vmax-vmin,
        A_recovery_after_B_merge_m_s=max((float(r['speed_m_s']) for r in recovery),default=None),
        B_min_speed_while_merging_m_s=min((float(r['speed_m_s']) for r in b if r['B_merge_active']=='True' and r['B_merge_complete']=='False'),default=None),
        peak_speed_km_h={n:max(float(r['speed_m_s']) for r in rows if r['vehicle']==n)*3.6 for n in 'ABCM'},
        cleanup_success=all(v.get('cleanup_status')=='성공' for v in s['cleanup'].values()),
        settings_restored=s.get('settings_before')==s.get('settings_after'),actor_ids_restored=s.get('actor_ids_before')==s.get('actor_ids_after'),lidar_dropped=s['lidar_dropped'])
    metrics['criteria']=dict(motion_completed=s.get('motion_completed',False),
        M_sensor_stop_and_resume=resume is not None and metrics['M_passage_observed'] and bool(stopped) and metrics['A_min_speed_while_M_guard_m_s']<.1,
        B_sensor_brake_after_M_during_merge=bool(brake) and vmax is not None and vmin is not None and vmax-vmin>.3,
        B_not_waiting_for_A=metrics['B_min_speed_while_merging_m_s'] is not None and metrics['B_min_speed_while_merging_m_s']>.1,
        clean_no_collision=not s['errors'] and not s['collisions'] and metrics['cleanup_success'] and metrics['settings_restored'] and metrics['actor_ids_restored'])
    metrics['all_criteria_passed']=all(metrics['criteria'].values())
    (out/'verified-metrics.json').write_text(json.dumps(metrics,ensure_ascii=False,indent=2)+'\n');print(json.dumps(metrics,ensure_ascii=False,indent=2))
    return 0 if metrics['all_criteria_passed'] else 1


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path);raise SystemExit(verify(p.parse_args().output))
