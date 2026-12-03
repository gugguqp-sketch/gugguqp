"""고정 코드로 출현/비출현을 순차 비교한다. 여러 시험이 동시에 tick하지 않는다."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]


def run(out,repeats):
    out=out.resolve()
    if out.parent!=ROOT/'results' or repeats<1:raise ValueError('results 아래 새 폴더·양수 반복 수 필요')
    out.mkdir(exist_ok=False)
    names=['random_pedestrian_trial.py','route_obstacle_guard.py','yongam_lidar_follow.py','lidar_tracking.py']
    hashes={n:hashlib.sha256((ROOT/'scripts'/n).read_bytes()).hexdigest() for n in names}
    plan=[dict(seed=s,absent=a,repeat=r) for r in range(1,repeats+1) for s in [1,5,7] for a in [False,True]]
    (out/'plan.json').write_text(json.dumps(dict(source=hashes,cases=plan),indent=2))
    records=[]
    for case in plan:
        if any(hashlib.sha256((ROOT/'scripts'/n).read_bytes()).hexdigest()!=h for n,h in hashes.items()):raise RuntimeError('진행 중 코드 변경. 비교 중단')
        label=f"s{case['seed']}-{'empty' if case['absent'] else 'cross'}-r{case['repeat']}";target=out.parent/(out.name+'-'+label)
        command=[sys.executable,'-B',str(ROOT/'scripts/random_pedestrian_trial.py'),'--seed',str(case['seed']),'--output',str(target)]
        if case['absent']:command.append('--absent')
        print('시작',label,flush=True)
        with (out/(label+'.log')).open('w') as log:completed=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT,cwd=ROOT)
        if not (target/'summary.json').exists():raise RuntimeError(label+' 결과 누락. 다음 시험 시작 안 함')
        data=json.loads((target/'summary.json').read_text())
        clean=bool(data.get('cleanup')) and all(d['cleanup_status']=='성공' for d in data['cleanup'].values())
        trace=list(csv.DictReader((target/'vehicles.csv').open()))
        matched={e['sim_s'] for e in data.get('evaluation_only_candidate_matches',[]) if e['matched_ids']}
        intervals=[]
        for i,e in enumerate(data['events']):
            if e['event']=='센서 위험 제동' and e['sim_s'] in matched:
                end=next((x['sim_s'] for x in data['events'][i+1:] if x['event']=='센서 경로 해소'),float('inf'))
                intervals.append((e['sim_s'],end))
        braking=[float(r['speed_m_s']) for r in trace if float(r['brake'])>.9 and any(a<=float(r['sim_s'])<b for a,b in intervals)]
        records.append(dict(**case,run=target.name,exit_code=completed.returncode,passed=data['all_criteria_passed'],cleaned=clean,criteria=data['criteria'],sim_s=data.get('sim_s'),gap=data['minimum_gap_m'],
                            stop_requests=sum(e['event']=='센서 위험 제동' for e in data['events']),minimum_speed_while_braking=min(braking,default=None),environment_contacts=len(data.get('walker_environment_contacts',[]))))
        (out/'report.json').write_text(json.dumps(dict(source=hashes,planned=len(plan),attempted=len(records),records=records),ensure_ascii=False,indent=2)+'\n')
        print(label,'통과' if records[-1]['passed'] else '실패',flush=True)
        if not clean:raise RuntimeError('객체 정리 미확인: 다음 시험 중단')
    return int(not all(r['passed'] for r in records))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--repeats',type=int,default=1);a=p.parse_args();raise SystemExit(run(a.output,a.repeats))
