"""고정 버전의 실제 개별 반복 결과를 PDF/SVG/CSV로 만든다. 실패를 제외하지 않는다."""
import csv
import json
from pathlib import Path
from reportlab.graphics.shapes import Drawing,String,Rect
from reportlab.graphics.charts.barcharts import VerticalBarChart
from reportlab.graphics import renderPDF,renderSVG
from reportlab.lib import colors
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.cidfonts import UnicodeCIDFont

ROOT=Path(__file__).resolve().parents[2];OUT=Path(__file__).resolve().parent
FONT='HYSMyeongJo-Medium';pdfmetrics.registerFont(UnicodeCIDFont(FONT))
CASES=['nominal','no-occlusion','no-early-response']
LABELS=['현재 방식','가림 감속 제거','초기 대응 제거']


def text(d,x,y,s,size=15):d.add(String(x,y,s,fontName=FONT,fontSize=size,fillColor=colors.HexColor('#203044')))


def run(batch):
    p=ROOT/'results'/batch/'comparison.json';data=json.loads(p.read_text());records=data['records']
    if data['unexecuted']:raise ValueError('미실행이 남은 배치는 최종 그래프로 만들지 않음')
    d=Drawing(1200,675);d.add(Rect(0,0,1200,675,fillColor=colors.white,strokeColor=None))
    text(d,40,630,'단일 기능 제거 비교 / 고정 버전, 조건당 2회',26)
    text(d,40,593,'가림 감속 또는 초기 관측 대응만 제거 / 보도 복귀 후 확인 시간은 동일',17)
    rows=[];usable=True
    for case,label in zip(CASES,LABELS):
        selected=sorted([r for r in records if r['case']==case],key=lambda r:r['repeat'])
        if len(selected)!=2:raise ValueError('조건당 2회 기록 필요')
        for r in selected:
            summary=json.loads((ROOT/'results'/r['output']/'summary.json').read_text())
            with (ROOT/'results'/r['output']/'vehicles.csv').open() as f:motion=[m for m in csv.DictReader(f) if m['vehicle']=='A']
            risk=summary.get('crossing_guard',{}).get('stop_at')
            onset=None if risk is None else min(motion,key=lambda m:abs(float(m['sim_s'])-risk))
            active=[float(m['eval_A_child_gap_m']) for m in motion if m['W_started']=='True' and m['W_finished']!='True' and m.get('eval_A_child_gap_m') not in (None,'','None')]
            rows.append(dict(condition=label,repeat=r['repeat'],completed=r['completed'],collisions=r['collisions'],min_A_child_gap_m=r['min_A_child_gap_m'],min_body_gap_m=r['min_body_gap_m'],whole_sim_s=r['whole_sim_s'],
                diagnostic_speed_at_crossing_request_km_h=None if onset is None else float(onset['speed_m_s'])*3.6,
                diagnostic_min_gap_during_walker_activity_m=min(active) if active else None,
                ped_stop_to_stationary_s=r['ped_stop_to_stationary_s'],errors=' / '.join(summary['errors']),record=r['output']))
            if r['min_A_child_gap_m'] is None:usable=False
    if usable:
        chart=VerticalBarChart();chart.x=85;chart.y=245;chart.width=1000;chart.height=290
        chart.data=[[next(r['min_A_child_gap_m'] for r in rows if r['condition']==label and r['repeat']==repeat) for label in LABELS] for repeat in (1,2)]
        chart.categoryAxis.categoryNames=LABELS;chart.categoryAxis.labels.fontName=FONT;chart.categoryAxis.labels.fontSize=16
        chart.valueAxis.valueMin=0;chart.valueAxis.valueMax=max(r['min_A_child_gap_m'] for r in rows)*1.2
        chart.valueAxis.labels.fontSize=13;chart.bars[0].fillColor=colors.HexColor('#168d91');chart.bars[1].fillColor=colors.HexColor('#829bb9')
        d.add(chart);text(d,45,555,'A와 보행자의 최소 실제 차체 간격 (m)',16)
        text(d,800,200,'초록: 1회 / 회색: 2회',14)
    else:text(d,80,420,'일부 조건이 보행자 구간에 도달하지 못해 간격 막대를 생략했습니다.',19)
    y=170
    for label in LABELS:
        selected=[r for r in rows if r['condition']==label]
        gaps=', '.join('평가 불가' if r['min_A_child_gap_m'] is None else f'{r["min_A_child_gap_m"]:.3f}m' for r in selected)
        text(d,45,y,f'{label}: 완주 {sum(r["completed"] for r in selected)}/2, 충돌 {sum(r["collisions"] for r in selected)}건, 보행자 최소 간격 {gaps}',15);y-=28
    text(d,45,49,'소수 반복의 지정 조건 확인입니다. 전체 성공률이나 통계적 우월성을 뜻하지 않습니다.',13)
    text(d,45,25,'완주와 안전 중단을 구분하고, 실패한 반복도 수치와 원본 기록에 포함합니다.',13)
    renderPDF.drawToFile(d,str(OUT/'ablation.pdf'));renderSVG.drawToFile(d,str(OUT/'ablation.svg'))
    with (OUT/'ablation.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    (OUT/'comparison-source.json').write_text(json.dumps(dict(batch=batch,records=records),ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(rows,ensure_ascii=False))


if __name__=='__main__':run('midterm-frozen-validation-20261104-02')
