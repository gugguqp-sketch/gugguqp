"""A 정지보다 실제 라이다 북쪽 차량 관측이 먼저였는지 저장 기록으로 검사."""
import argparse
import contextlib
import csv
import io
import json
from pathlib import Path
from verify_yongam_t_signal import verify as verify_signal


def verify(out):
    with contextlib.redirect_stdout(io.StringIO()):verify_signal(out)
    base=json.loads((out/'verified-t-signal.json').read_text())
    rows=list(csv.DictReader((out/'vehicles.csv').open()))
    own=[r for r in rows if r['vehicle']=='A']
    seen=next((r for r in own if r['entry_seen']=='True'),None)
    stopped=next((r for r in own if float(r['speed_m_s'])<.1),None)
    arriving=next((r for r in own if float(r['y'])<25.),None)
    north=[r for r in rows if r['vehicle']=='C']
    other=None if arriving is None else min(north,key=lambda r:abs(float(r['sim_s'])-float(arriving['sim_s'])))
    metrics=dict(first_observed_s=None if seen is None else float(seen['sim_s']),
        first_stopped_s=None if stopped is None else float(stopped['sim_s']),
        own_speed_at_observation_m_s=None if seen is None else float(seen['speed_m_s']),
        north_speed_when_A_arrives_m_s=None if other is None else float(other['speed_m_s']),
        north_y_when_A_arrives_m=None if other is None else float(other['y']))
    criteria=dict(previous_full_scenario_passed=base['all_criteria_passed'],
        moving_north_vehicle_before_A_arrival=other is not None and float(other['speed_m_s'])>1. and float(other['y'])<0.,
        observed_before_stop=seen is not None and stopped is not None and float(seen['sim_s'])<float(stopped['sim_s']),
        A_still_moving_when_observed=seen is not None and float(seen['speed_m_s'])>.5,
        observation_precedes_entry_stop_position=seen is not None and stopped is not None and float(seen['y'])>float(stopped['y'])+.5,
        observation_is_fresh=seen is not None and float(seen['lidar_age_s'])<.3)
    result=dict(all_criteria_passed=all(criteria.values()),criteria=criteria,metrics=metrics,
        scope='실제 C 위치/속도는 평가에만 사용. A 판단은 일반 라이다 후보·자기 상태·지도.')
    (out/'verified-entry-arrival.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(result,ensure_ascii=False,indent=2));return int(not result['all_criteria_passed'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path)
    raise SystemExit(verify(p.parse_args().output))
