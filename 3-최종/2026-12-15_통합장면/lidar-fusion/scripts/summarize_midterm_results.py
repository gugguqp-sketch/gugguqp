"""원본 기록을 보존하고 최신 정의로 중간발표 예비 결과를 집계한다."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
from yongam_experiments import metrics,aggregate
from yongam_compare_sensor_replay import compare

ROOT=Path(__file__).resolve().parents[1]
LABELS={'nominal':'기본 출현','early-ped':'보행자 조기 출현','fast-bike':'오토바이 진입속도 상향','no-ped':'보행자 비출현',
        'late-ped':'보행자 지연 출현','slow-ped':'보행자1.5m/s','quick-ped':'보행자2.5m/s','slow-return':'보도 복귀1.2m/s',
        'slow-oncoming':'맞은편 차량7m/s','noise-2cm':'거리 노이즈 표준편차2cm','noise-5cm':'거리 노이즈 표준편차5cm',
        'drop-10':'일반 점 누락률10%','drop-30':'일반 점 누락률30%','empty-entry':'빈 교차로 단독 접근·좌회전'}
LABELS.update({'drop-30-origin':'누락30%·초기 관측 기억','drop-30-wide':'누락30%·묶음6m','drop-30-both':'누락30%·두 수정 함께'})
LABELS.update({'drop-30-bootstrap':'누락30%·초기 추적 연결 개선','drop-30-bootstrap-memory':'누락30%·추적 연결+초기 관측 기억'})
LABELS.update({'no-occlusion':'가림 사전 감속만 제거','no-early-response':'초기 관측 긴급 대응만 제거'})


def reason(summary):
    text='\n'.join(summary.get('errors',[]))
    if not text:return '없음'
    if '차체 간격0.5m 미달' in text:return '차체 안전간격0.5m 미달 중단'
    if '정지 유지 후 중단' in text:return '15초 장시간 대기 중단'
    if '오정지' in text:return '비출현 조건 정지 요청'
    if '측정 지연' in text:return '센서 지연 중단'
    if 'time-out' in text:return '서버 응답 지연'
    return next((x for x in reversed(text.splitlines()) if x.strip()),'알 수 없음')


def report(batches,output):
    lines=['# 중간발표 예비 시험 결과 — 2026-11-04','',
        '원본 시뮬레이션 결과를 보존하고 집계한 개발 중 예비 시험이다. 조건당 소수 반복이며 일반 도로 성공률·통계적 유의성을 뜻하지 않는다.',
        '완주는 오류·충돌 없이 해당 시험의 종료 지점에 도달한 경우다. 기존 시연 명세의 모든 항목 통과와 별도로 기록한다. 안전 중단은 충돌0이어도 실패다.','']
    totals=dict(attempted=0,completed=0,failed=0);all_records=[]
    for batch in batches:
        file=batch/'comparison.json'
        if not file.is_file():continue
        original=json.loads(file.read_text());records=[]
        for old in original['records']:
            out=ROOT/'results'/old['output'];s=json.loads((out/'summary.json').read_text());r=metrics(out)
            r['failure_reason']=reason(s)
            verify=out/('verified-empty-entry.json' if r['case']=='empty-entry' else 'verified-stopline.json')
            r['existing_demo_specification_passed']=json.loads(verify.read_text())['all_criteria_passed'] if verify.is_file() else None
            r['source_sha256']=s.get('source_sha256',{})
            records.append(r)
            if r['method']=='current' and r['completed'] and (out/'lidar-observations.json').is_file():
                compare(out)
        current=aggregate(records,original['planned']);(batch/'recomputed-comparison.json').write_text(json.dumps(current,ensure_ascii=False,indent=2)+'\n')
        n=len(records);ok=sum(r['completed'] for r in records);totals['attempted']+=n;totals['completed']+=ok;totals['failed']+=n-ok
        all_records.extend(dict(batch=batch.name,**r) for r in records)
        scope=records[0].get('scope','all') if records else 'all'
        title='보행자 판단만 변경한 독립 비교' if scope=='pedestrian' else '빈 교차로 단독 검증' if scope=='empty-entry' else '전체 주행 조건 시험'
        lines.extend([f'## {title} — {batch.name}','',f'계획 {original["planned"]}회 / 실행 {n}회 / 미실행 {original["planned"]-n}회.','',
            '| 조건 | 방법 | 완주/시도 | 실패 | 해당 명세 통과/검사 기록 | 완주 시간 평균 | 차량 최소 간격 |',
            '|---|---|---:|---:|---:|---:|---:|'])
        for group in current['groups']:
            runs=[r for r in records if r['case']==group['case'] and r['method']==group['method']]
            checks=[r['existing_demo_specification_passed'] for r in runs if r['existing_demo_specification_passed'] is not None]
            time=group['whole_sim_s'];gap=group['min_body_gap_m'];duration='—' if time is None else f'{time["mean"]:.2f}s (n={time["n"]})';minimum='—' if gap is None else f'{gap["min"]:.3f}m'
            lines.append(f'| {LABELS.get(group["case"],group["case"])} | {"현재" if group["method"]=="current" else "거리 기준"} | {group["completed"]}/{group["attempted"]} | {group["failed"]} | {sum(checks)}/{len(checks)} | {duration} | {minimum} |')
        lines.extend(['','기준방법의 명세 검사는 현재방법 전용 후퇴 관측 항목도 포함하므로, 이를 기준방법 공통 안전 성능으로 해석하지 않는다. 미도달 구간은 성공/오제동 없음으로 채우지 않는다.',''])
        false=[r for r in records if r['case']=='no-ped']
        if false:
            lines.extend(['보행자 비출현 조건의 횡단 위험 정지 요청:',''])
            for method in ('current','distance'):
                items=[r for r in false if r['method']==method];evaluated=[r for r in items if r['no_ped_false_crossing_stop'] is not None]
                lines.append(f'- {method}: 정지 요청 {sum(bool(r["no_ped_false_crossing_stop"]) for r in evaluated)}/{len(evaluated)}회, 평가 불가 {len(items)-len(evaluated)}회.')
            lines.append('')
        failures=[r for r in records if not r['completed']]
        if failures:
            lines.extend(['실패 기록:',''])
            for r in failures:lines.append(f'- `{r["output"]}`: {r["failure_reason"]}, 충돌 {r["collisions"]}건. 원본 summary.json/CSV 유지.')
            lines.append('')
    lines.extend(['## 합계와 해석','',f'실행 {totals["attempted"]}회, 해당 범위 완주 {totals["completed"]}회, 실패 {totals["failed"]}회. 범위가 다른 시험을 섞은 성공률을 계산하지 않는다.','',
        '- 각 조건은 기본 설정에서 한 요소를 변경했다. 같은 출현 규칙이라도 A의 판단에 따라 이후 실제 궤적과 출현 시각은 달라질 수 있다.',
        '- 전구간 거리 기준의 교차로 중단은 고정된 오토바이 추월 경로와 A의 이른 정지 위치에 민감한 결과다. 모든 거리 기반 방법보다 우월하다는 결론으로 일반화하지 않는다.',
        '- 보행자 독립 비교는 교차로 제어를 공통으로 유지한다. 비출현 정지 요청은 해당 횡단 위험 모듈의 동작 기록이며, 물체 종류 인식 정확도를 의미하지 않는다.',
        '- sensor-replay-comparison.json은 같은 저장 관측/자기 궤적에 대한 판단 재생이다. 새로운 실제 제동거리·충돌 결과가 아니다.',
        '- 노이즈·점 누락의 요청 seed와 실제 적용 seed는 구분한다. 설정이 같아도 반복이 통계적으로 독립이라고 입증된 것은 아니다.',
        '- 개발 중 코드 수정이 있었으므로 실행별 소스/설정을 함께 확인한다. 최종 수치 발표 전에 고정 버전의 확인 시험이 필요하다.',
        '- 빈 교차로 시험은 A 한 대의 지정 중앙 교차로 구간만 검증한다. 전체 맵의 모든 비신호 교차로에 대한 안전 보장이 아니다.',''])
    output.write_text('\n'.join(lines)+'\n')
    # 보고서용 단순 CSV: 복잡한 소스 해시는 원본 JSON에 보존한다.
    if all_records:
        fields=[k for k in all_records[0] if k!='source_sha256']
        with output.with_suffix('.csv').open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(all_records)
    output.with_suffix('.json').write_text(json.dumps(dict(totals=totals,records=all_records),ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(totals,ensure_ascii=False))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,default=ROOT/'docs/MIDTERM_RESULTS_20261104.md');p.add_argument('--batches',nargs='*',default=['midterm-pilot-20261104-03','midterm-ped-pilot-20261104-01','midterm-empty-pilot-20261104-01','midterm-diverse-pilot-20261104-01']);a=p.parse_args();report([ROOT/'results'/x for x in a.batches],a.output)
