"""같은 저장 LiDAR 후보·자기 궤적에서 서쪽 진입 위험 판단만 비교한다.

제어 명령은 적용하지 않는다. 재생 비교의 시각 차이를 실제 제동/안전 개선율로
해석하지 않는다. 폐루프 전구간 기준방법이 교차로에서 중단된 경우도 보완한다.
"""
import argparse
import csv
import json
from pathlib import Path
from yongam_pedestrian_guard import RapidRetreatGuard
from yongam_distance_baseline import DistanceCrossingGuard


def compare(out):
    s=json.loads((out/'summary.json').read_text());observations=json.loads((out/'lidar-observations.json').read_text())
    guards={'current':RapidRetreatGuard(clear_hold_s=s['scenario_config'].get('walker_resume_clear_s',.6)),'distance':DistanceCrossingGuard()}
    events={name:[] for name in guards};last={name:False for name in guards};index=-1
    with (out/'vehicles.csv').open() as f:
        for row in csv.DictReader(f):
            if row['vehicle']!='A':continue
            now=float(row['sim_s']);ego=dict(x=float(row['x']),speed=float(row['speed_m_s']))
            while index+1<len(observations) and observations[index+1]['sim_s']<=now+1e-6:index+=1
            if ego['x']>=-8 or index<0:continue
            tracks=observations[index]['tracks']
            for name,g in guards.items():
                d=g.update(now,ego,tracks)
                if d['stop']!=last[name]:
                    events[name].append(dict(sim_s=now,stop_request=d['stop'],candidate_id=d.get('threat_id'),reason=d['reason']))
                    last[name]=d['stop']
    result=dict(source_run=out.name,mode='recorded_observation_decision_only',walker_enabled=s['scenario_config']['walker']['enabled'],events=events,
        original_controlled_trial=s['status'],limitation='두 판단에 동일한 현재방법 주행의 측정 후보·자기 상태를 입력. 새 제동/차량 궤적/충돌 결과를 만들지 않는 재생 비교.')
    (out/'sensor-replay-comparison.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path);a=p.parse_args();print(json.dumps(compare(a.output),ensure_ascii=False,indent=2))
