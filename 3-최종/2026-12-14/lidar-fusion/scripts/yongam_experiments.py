"""같은 초기 설정·출현 규칙의 소규모 대응 시험. 실패/미실행을 포함해 저장한다."""
import argparse
from copy import deepcopy
import csv
import hashlib
import json
from pathlib import Path
import statistics
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
CASES=('nominal','early-ped','fast-bike','no-ped','late-ped','slow-ped','quick-ped','slow-return','slow-oncoming','noise-2cm','noise-5cm','drop-10','drop-30','empty-entry','drop-30-origin','drop-30-wide','drop-30-both','drop-30-bootstrap','drop-30-bootstrap-memory','no-occlusion','no-early-response')


def configuration(base,case,method,repeat):
    if case not in CASES or method not in ('current','distance'):raise ValueError('알 수 없는 시험 조건')
    cfg=deepcopy(base);cfg['algorithm']=method
    cfg['experiment']=dict(case=case,method=method,repeat=repeat,seed=None,random_used=False)
    if case=='early-ped':cfg['walker']['trigger_A_x']=-51.5
    elif case=='fast-bike':cfg['vehicles']['M']['shift_m_s']=7.5
    elif case=='no-ped':cfg['walker']['enabled']=False
    elif case=='late-ped':cfg['walker']['trigger_A_x']=-54.5
    elif case=='slow-ped':cfg['walker']['speed_m_s']=1.5
    elif case=='quick-ped':cfg['walker']['speed_m_s']=2.5
    elif case=='slow-return':cfg['walker']['return_speed_m_s']=1.2
    elif case=='slow-oncoming':cfg['vehicles']['C']['cruise_m_s']=7.
    elif case=='noise-2cm':cfg['lidar_noise_stddev']=.02
    elif case=='noise-5cm':cfg['lidar_noise_stddev']=.05
    elif case=='drop-10':cfg['lidar_dropoff_rate']=.1
    elif case=='drop-30':cfg['lidar_dropoff_rate']=.3
    elif case in ('no-occlusion','no-early-response'):
        if method!='current':raise ValueError('기능 제거 비교는 current 방법만 지원')
        if case=='no-occlusion':cfg['occlusion_enabled']=False
        else:cfg['responsive_walker_guard']=False
    elif case in ('drop-30-origin','drop-30-wide','drop-30-both'):
        cfg['lidar_dropoff_rate']=.3
        if case!='drop-30-wide':cfg['entry_origin_memory']=True
        if case!='drop-30-origin':cfg['north_group_max_y_m']=6.
    elif case in ('drop-30-bootstrap','drop-30-bootstrap-memory'):
        cfg['lidar_dropoff_rate']=.3;cfg['north_track_bootstrap']=True
        if case=='drop-30-bootstrap-memory':cfg['entry_origin_memory']=True
    elif case=='empty-entry':
        if method!='current':raise ValueError('빈 교차로 단독 시험은 current 방법만 지원')
        cfg['walker']['enabled']=False;cfg['algorithm_scope']='empty-entry'
    if case.startswith(('noise-','drop-')):
        cfg['experiment']['random_used']=True;cfg['random_used']=True;cfg['sensor_seed']=731000+repeat
    # 표시와 기록 기능을 두 방법에서 동일하게 적용한다.
    cfg['telemetry']=dict(enabled=True)
    return cfg


def metrics(out):
    s=json.loads((out/'summary.json').read_text());cfg=s['scenario_config'];rows=[]
    p=out/'vehicles.csv'
    if p.is_file():
        with p.open() as f:rows=[r for r in csv.DictReader(f) if r['vehicle']=='A']
    def stopped_between(guard):
        start,end=guard.get('stop_at'),guard.get('resume_at')
        if start is None:return None
        stopped=next((float(r['sim_s']) for r in rows if float(r['sim_s'])>=start and (end is None or float(r['sim_s'])<=end) and float(r['speed_m_s'])<.1),None)
        return None if stopped is None else stopped-start
    complete=bool(s.get('motion_completed')) and not s['errors'] and not s['collisions']
    crossing=s.get('crossing_guard',{});turn=s.get('turn_guard',{})
    data=dict(**cfg['experiment'],completed=complete,collisions=len(s['collisions']),errors=len(s['errors']),
        scope=cfg.get('algorithm_scope','all'),
        sensor_seed_requested=cfg.get('sensor_seed'),sensor_seed_applied=s.get('lidar',{}).get('noise_seed'),
        status=s['status'],whole_sim_s=s.get('whole_sim_s'),min_body_gap_m=s.get('min_body_gap_m'),min_A_child_gap_m=s.get('min_A_child_gap_m'),
        max_rear_error_m=s.get('max_rear_error_m'),turn_stop_to_stationary_s=stopped_between(turn),ped_stop_to_stationary_s=stopped_between(crossing),
        turn_wait_s=None if turn.get('stop_at') is None or turn.get('resume_at') is None else turn['resume_at']-turn['stop_at'],
        ped_wait_s=None if crossing.get('stop_at') is None or crossing.get('resume_at') is None else crossing['resume_at']-crossing['stop_at'],
        reached_pedestrian_region=any(float(r['x'])<-50 for r in rows),
        no_ped_false_crossing_stop=None if cfg['walker']['enabled'] else True if crossing.get('stop_at') is not None else False if any(float(r['x'])<-50 for r in rows) else None,
        restored='actor_ids_before' in s and 'actor_ids_after' in s and s['actor_ids_before']==s['actor_ids_after'] and s.get('settings_before')==s.get('settings_after'),output=out.name)
    return data


def aggregate(records,planned):
    groups=[]
    for case in CASES:
        for method in ('current','distance'):
            runs=[r for r in records if r['case']==case and r['method']==method]
            if not runs:continue
            group=dict(case=case,method=method,attempted=len(runs),completed=sum(r['completed'] for r in runs),failed=sum(not r['completed'] for r in runs))
            for key in ('whole_sim_s','min_body_gap_m','min_A_child_gap_m','turn_wait_s','ped_wait_s'):
                values=[r[key] for r in runs if r.get(key) is not None]
                group[key]=dict(n=len(values),mean=statistics.mean(values),min=min(values),max=max(values)) if values else None
            groups.append(group)
    return dict(scope=records[0].get('scope','all') if records else 'all',planned=planned,attempted=len(records),unexecuted=planned-len(records),groups=groups,records=records,
        limitations='지정 설정의 소규모 예비 시험. 실패도 포함. 소수 반복의 평균을 일반 성공률/유의성으로 해석하지 않음. 초기 조건·출현 규칙은 같으며 반응에 따라 이후 실제 궤적은 달라질 수 있음.')


def run(out,base_path,repeats,cases,methods,execute,scope='all'):
    out=out.resolve();base_path=base_path.resolve()
    if repeats<1:raise ValueError('반복 수는 양수')
    if not out.resolve().is_relative_to((ROOT/'results').resolve()):raise ValueError('결과는 프로젝트 results 아래로 지정')
    out.mkdir(parents=True,exist_ok=False);base=json.loads(base_path.read_text());base['algorithm_scope']=scope;plan=[]
    for case in cases:
        for repeat in range(1,repeats+1):
            for method in (methods if repeat%2 else list(reversed(methods))):
                name=f'{case}-{method}-r{repeat}';cfg=configuration(base,case,method,repeat);path=out/(name+'.json');path.write_text(json.dumps(cfg,ensure_ascii=False,indent=2)+'\n')
                plan.append(dict(name=name,config=str(path.relative_to(ROOT)),status='미실행'))
    frozen_names=tuple(p.name for p in sorted((ROOT/'scripts').glob('*.py')))
    frozen={name:hashlib.sha256((ROOT/'scripts'/name).read_bytes()).hexdigest() for name in frozen_names}
    frozen_assets={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (base_path,ROOT/base['map_file'])}
    snapshot=out/'source';snapshot.mkdir()
    for name in frozen_names:(snapshot/name).write_bytes((ROOT/'scripts'/name).read_bytes())
    plan_document=dict(trials=plan,source_sha256=frozen,asset_sha256=frozen_assets,paired_conditions='같은 기본 설정·센서·출현 규칙. case별 변경 사항은 각 JSON에 보존. 방법 차이는 A 위험판단 또는 명시한 단일 기능 제거.')
    (out/'plan.json').write_text(json.dumps(plan_document,ensure_ascii=False,indent=2))
    if not execute:print('계획만 작성:',out,len(plan),flush=True);return
    records=[]
    for i,item in enumerate(plan,1):
        if any(hashlib.sha256((ROOT/'scripts'/name).read_bytes()).hexdigest()!=value for name,value in frozen.items()):
            item['status']='제어 코드 변경 감지·미실행';print('제어 코드 변경: 남은 시험 중단',flush=True);break
        if any(hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=value for name,value in frozen_assets.items()):
            item['status']='설정/지도 변경 감지·미실행';print('설정/지도 변경: 남은 시험 중단',flush=True);break
        target=ROOT/'results'/(out.name+'-'+item['name']);print(f'[{i}/{len(plan)}] {item["name"]}',flush=True)
        with (out/(item['name']+'.log')).open('x') as log:
            script='yongam_empty_entry_trial.py' if item['name'].startswith('empty-entry-') else 'yongam_complete_trial.py'
            completed=subprocess.run([sys.executable,'-B',str(ROOT/'scripts'/script),'--config',str(ROOT/item['config']),'--output',str(target)],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
        if not (target/'summary.json').is_file():
            item['status']='결과 미생성·다음 시험 중단';break
        record=metrics(target);record['exit_code']=completed.returncode;records.append(record)
        if record['completed'] and script=='yongam_complete_trial.py':
            with (out/(item['name']+'-verification.log')).open('x') as log:
                subprocess.run([sys.executable,'-B',str(ROOT/'scripts/verify_yongam_stopline.py'),str(target)],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
        verification=target/('verified-empty-entry.json' if script=='yongam_empty_entry_trial.py' else 'verified-stopline.json')
        record['existing_demo_specification_passed']=json.loads(verification.read_text())['all_criteria_passed'] if verification.is_file() else None
        item['status']='완주' if record['completed'] else '실패';print('결과:',item['status'],'충돌',record['collisions'],'오류',record['errors'],flush=True)
        (out/'comparison.json').write_text(json.dumps(aggregate(records,len(plan)),ensure_ascii=False,indent=2)+'\n')
        (out/'plan.json').write_text(json.dumps(plan_document,ensure_ascii=False,indent=2)+'\n')
        if not record['restored']:
            print('객체/설정 복원 미확인: 남은 시험은 실행하지 않음',flush=True);break
    (out/'comparison.json').write_text(json.dumps(aggregate(records,len(plan)),ensure_ascii=False,indent=2)+'\n')
    if records:
        with (out/'comparison.csv').open('x',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader();w.writerows(records)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--base',type=Path,default=ROOT/'configs/yongam/complete-signal-v20.json');p.add_argument('--repeats',type=int,default=2);p.add_argument('--cases',default='nominal,early-ped,fast-bike,no-ped');p.add_argument('--methods',default='current,distance');p.add_argument('--scope',choices=('all','pedestrian','intersection'),default='all');p.add_argument('--execute',action='store_true');a=p.parse_args();run(a.output,a.base,a.repeats,a.cases.split(','),a.methods.split(','),a.execute,a.scope)
