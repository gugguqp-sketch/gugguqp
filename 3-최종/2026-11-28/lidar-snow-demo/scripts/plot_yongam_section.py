"""CARLA 구간 기록에서 CSV와 두 실측 산점도 SVG를 생성한다."""
import argparse
import csv
from html import escape
import json
from pathlib import Path
from statistics import median


def read_trial(path):
    summary = json.loads((path / 'summary.json').read_text())
    launch = next((e['sim_s'] for e in summary['events']
                   if e['event'] == '시험 관리 C 통과 후 M 추월 시작'), None)
    with (path / 'vehicles.csv').open() as f:
        rows = list(csv.DictReader(f))
    if launch is None:
        return dict(run=path.name, outcome='추월 미시행')
    # 추월 시작 이후 M의 북쪽 이탈 전까지가 비교 구간이다.
    motor = [r for r in rows if r['vehicle']=='M' and float(r['sim_s'])>=launch and float(r['y'])>=-15]
    if not motor:
        return dict(run=path.name, outcome='추월 측정 없음')
    # 중단 직전 CSV 표본에 별도로 저장된 중단 프레임 간격도 포함한다.
    samples = [float(r['gap_AM_m']) for r in motor]
    abort = summary.get('section_abort_gap',{})
    if abort.get('sim_s',-1)>=launch:samples.append(abort['gaps_m']['AM'])
    observations = json.loads((path / 'section-observations.json').read_text())
    visible = next((r for r in observations if r['visible']), None)
    point = next((r for r in observations if r['points']), None)
    gap = None
    left_censored = bool(observations and visible and visible['frame']==observations[0]['frame'])
    if visible and point and point['sim_s']>=visible['sim_s'] and not left_censored:
        earlier = [r for r in observations if visible['frame'] <= r['frame'] < point['frame']]
        if all(r['points'] is not None for r in earlier):
            gap = round(1000*(point['sim_s']-visible['sim_s']),1)
    if left_censored:
        observation_status='기록 시작부터 가시 범위'
    elif point is None:
        observation_status='반사점 미매칭' if all(r['points'] is not None for r in observations) else '센서 기록 누락 포함'
    elif visible is None or point['sim_s']<visible['sim_s']:
        observation_status='가시성 표본 불일치'
    else:
        observation_status='비교 가능' if gap is not None else '센서 기록 누락 포함'
    outcome = summary.get('section_outcome')
    errors = ''.join(summary['errors'])
    if summary['collisions']:
        outcome='충돌'
    elif '차체 간격0.5m 미달' in errors:
        outcome='간격 기준 중단'
    elif outcome=='completed':
        outcome='구간 완료'
    elif outcome=='timeout':
        outcome='시간 제한'
    else:
        outcome='기타 중단'
    return dict(run=path.name,outcome=outcome,
                command_kmh=summary['scenario_config']['evaluation_section'].get('commanded_overtake_kmh'),
                speed_kmh=round(max(float(r['speed_m_s'])*3.6 for r in motor),2),
                gap_m=round(min(samples),3), observation_gap_ms=gap, observation_status=observation_status,
                visibility_s=visible['sim_s'] if visible else None, point_s=point['sim_s'] if point else None,
                unmatched_frames=summary.get('section_measurement',{}).get('unmatched_frames'),
                capture_drops=summary.get('section_measurement',{}).get('capture_drops'),
                intervention_s=summary.get('flow_turn',{}).get('turn_intervention_at'))


def plot(rows, x_key, x_label, title, path):
    points = [r for r in rows if r.get(x_key) is not None and r.get('gap_m') is not None]
    x_min=min((r[x_key] for r in points),default=0.)
    x_max=max((r[x_key] for r in points),default=100.)
    pad=max((x_max-x_min)*.12,1.)
    x_min=max(0.,x_min-pad);x_max+=pad
    y_max=max(1.,max((r['gap_m'] for r in points),default=0.)*1.12)
    def x(value):return 110+710*(value-x_min)/(x_max-x_min)
    def y(value):return 440-335*value/y_max
    parts=['<svg xmlns="http://www.w3.org/2000/svg" width="960" height="570" viewBox="0 0 960 570">',
           '<rect width="960" height="570" fill="#ffffff"/>',
           '<g font-family="Noto Sans CJK KR, sans-serif" fill="#17263a">']
    def label(xp,yp,t,size=16,anchor='start'):
        parts.append(f'<text x="{xp}" y="{yp}" font-size="{size}" text-anchor="{anchor}">{escape(str(t))}</text>')
    label(48,45,title,27)
    label(48,74,f'실측 {len(points)}개 / 총 {len(rows)}회 · 같은 좌표의 점은 겹침 · 중앙값은 반복 2회 이상일 때만 연결',15)
    for i in range(6):
        yy=i*y_max/5
        xx=x_min+i*(x_max-x_min)/5
        parts.append(f'<path d="M110 {y(yy)} H820 M{x(xx)} 105 V440" stroke="#e2e8f0" fill="none"/>')
        label(97,y(yy)+5,f'{yy:.2f}',14,'end');label(x(xx),464,f'{xx:.1f}',14,'middle')
    parts.append('<path d="M110 105 V440 H820" stroke="#24354a" fill="none"/>')
    label(110,99,'기록상 A–M 최소 차체 간격 (m)',15)
    label(465,496,x_label,17,'middle')
    colors={'구간 완료':'#117f75','간격 기준 중단':'#cf5b2b','충돌':'#b51e3b'}
    groups={}
    for r in points:
        if x_key == 'speed_kmh':
            group=r.get('command_kmh')
        else:
            group=round(r[x_key]/(1000/30))*(1000/30)
        if group is not None:groups.setdefault(group,[]).append(r)
    medians=sorted((median(r[x_key] for r in values),median(r['gap_m'] for r in values))
                   for values in groups.values() if len(values)>=2)
    if len(medians)>=2:
        coords=' '.join(f'{x(a):.2f},{y(b):.2f}' for a,b in medians)
        parts.append(f'<polyline points="{coords}" fill="none" stroke="#4058a1" stroke-width="2"/>')
    for r in points:
        color=colors.get(r['outcome'],'#626d82')
        parts.append(f'<circle cx="{x(r[x_key]):.2f}" cy="{y(r["gap_m"]):.2f}" r="6" fill="{color}" fill-opacity=".76"><title>{escape(r["run"]+" · "+r["outcome"])}</title></circle>')
    if not points:label(465,271,'유효한 최초 가시 시점과 첫 반사점 쌍 없음',18,'middle')
    for i,(name,color) in enumerate([*colors.items(),('기타·미완료','#626d82')]):
        xp=145+i*170
        parts.append(f'<circle cx="{xp}" cy="535" r="5" fill="{color}"/>')
        label(xp+12,540,name,15)
    path.write_text(''.join(parts)+'</g></svg>',encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('runs',type=Path,nargs='+')
    args=parser.parse_args()
    records=[read_trial(run) for run in args.runs]
    args.output.mkdir(parents=True,exist_ok=True)
    fields=list(dict.fromkeys(key for row in records for key in row))
    with (args.output/'measurements.csv').open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.DictWriter(f,fieldnames=fields)
        writer.writeheader()
        writer.writerows(records)
    plot(records,'speed_kmh','추월 구간 실측 최고 속도 (km/h)','교차로 부분 검증 · 속도와 최소 간격',args.output/'01-speed-gap.svg')
    plot(records,'observation_gap_ms','가시성 표본에서 첫 반사점까지 (ms)','교차로 부분 검증 · 첫 관측 공백과 최소 간격',args.output/'02-observation-gap.svg')
    print(f'{len(records)}회 기록, 첫 관측 공백 산출 {sum(r.get("observation_gap_ms") is not None for r in records)}회')


if __name__=='__main__':
    main()
