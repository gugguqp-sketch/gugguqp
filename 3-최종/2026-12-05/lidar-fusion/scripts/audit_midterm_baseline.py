"""개발 중 기준방법 수정 전후가 저장된 교차로 구간에서 같았는지 재생 감사."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
from yongam_distance_baseline import DistanceTurnGuard


def audit(out):
    source=out/'executed_yongam_distance_baseline.py';scope=json.loads((out/'summary.json').read_text())['scenario_config'].get('algorithm_scope','all')
    if scope=='pedestrian':return dict(applicable=False,reason='교차로 제어는 기준방법으로 바꾸지 않은 시험')
    namespace={'__name__':'recorded_local_baseline'}
    # 이 프로젝트가 직접 저장한 실행 코드만 대상. 외부 제공 코드를 불러오지 않는다.
    exec(compile(source.read_text(),str(source),'exec'),namespace)
    old=namespace['DistanceTurnGuard']();new=DistanceTurnGuard();exact=(out/'rear-observations.json').is_file()
    observations=json.loads((out/('rear-observations.json' if exact else 'lidar-observations.json')).read_text());index=-1;differences=[];count=0;actual_mismatch=0
    with (out/'vehicles.csv').open() as f:
        for row in csv.DictReader(f):
            if row['vehicle']!='A' or row['A_released']!='True' or float(row['x'])<=-8:continue
            now=float(row['sim_s'])
            while index+1<len(observations) and observations[index+1]['sim_s']<=now+1e-6:index+=1
            if index<0:continue
            ego={k:float(row[k]) for k in ('x','y')};ego['speed']=float(row['speed_m_s']);tracks=observations[index]['tracks' if exact else 'rear_tracks']
            a=old.update(now,ego,tracks,[],0,4.);b=new.update(now,ego,tracks,[],0,4.)
            if any(a.get(k)!=b.get(k) for k in ('stop','threat_id','passage_observed')):differences.append(now)
            if a['stop']!=(row['turn_guard_stop']=='True'):actual_mismatch+=1
            count+=1
    result=dict(applicable=True,frames=count,exact_rear_update_log=exact,different_decision_frames=len(differences),recorded_stop_mismatch_frames=actual_mismatch,
        same_on_recorded_interval=count>0 and not differences and actual_mismatch==0,recorded_source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        limitation='저장된 관측/자기 상태가 있는 구간만 재생. 다른 초기조건·미도달구간·새궤적에 대한 동일성 증명이 아님.')
    (out/'baseline-version-audit.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path);a=p.parse_args();print(json.dumps(audit(a.output),ensure_ascii=False,indent=2))
