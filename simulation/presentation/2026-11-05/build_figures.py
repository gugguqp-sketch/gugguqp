"""기존 ReportLab으로 저장 측정의 발표용 PDF/SVG와 수치 CSV를 만든다."""
import csv
import hashlib
import json
from pathlib import Path
from reportlab.graphics.shapes import Drawing,String,Line,Rect
from reportlab.graphics.charts.lineplots import LinePlot
from reportlab.graphics import renderPDF,renderSVG
from reportlab.lib import colors
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.cidfonts import UnicodeCIDFont

ROOT=Path(__file__).resolve().parents[2]
OUT=Path(__file__).resolve().parent
FONT='HYSMyeongJo-Medium'
pdfmetrics.registerFont(UnicodeCIDFont(FONT))


def label(d,x,y,text,size=16,color='#203044'):
    d.add(String(x,y,text,fontName=FONT,fontSize=size,fillColor=colors.HexColor(color)))


def chart(d,x,y,w,h,series,ymax):
    p=LinePlot();p.x=x;p.y=y;p.width=w;p.height=h;p.data=series
    p.xValueAxis.valueMin=min(a[0] for a in series[0]);p.xValueAxis.valueMax=max(a[0] for a in series[0])
    p.yValueAxis.valueMin=0;p.yValueAxis.valueMax=ymax
    p.xValueAxis.labels.fontSize=12;p.yValueAxis.labels.fontSize=12
    p.lines[0].strokeColor=colors.HexColor('#148d91');p.lines[0].strokeWidth=2
    if len(series)>1:p.lines[1].strokeColor=colors.HexColor('#637b9d');p.lines[1].strokeWidth=1.5;p.lines[1].strokeDashArray=[5,3]
    d.add(p)


def create(record,kind,start,end,title):
    root=ROOT/'results'/record
    history=json.loads((root/'monitor-history.json').read_text())['history']
    timeline=json.loads((root/'reaction-timeline.json').read_text())
    selected=[r for r in history if start<=r['sim_s']<=end]
    if len(selected)<2:raise ValueError('측정 부족')
    d=Drawing(1200,675);d.add(Rect(0,0,1200,675,fillColor=colors.white,strokeColor=None))
    label(d,45,635,title,27);label(d,45,605,'저장된 실제 측정 / 초록 실선: 실제 속도 / 회색 점선: 목표 속도',17)
    label(d,45,565,'속도 (km/h)',15)
    chart(d,80,345,1050,190,[[(r['sim_s'],r['ego']['speed_m_s']*3.6) for r in selected],[(r['sim_s'],r['ego']['target_speed_m_s']*3.6) for r in selected]],35)
    label(d,45,305,'제동 명령 (0~1)',15)
    chart(d,80,155,1050,120,[[(r['sim_s'],r['ego']['brake']) for r in selected]],1.05)
    label(d,920,124,'전체 시뮬레이션 시각 (초)',14)
    events=[r for r in timeline if r['kind']==kind] if kind else timeline
    y=95
    for event in events:
        def t(key):return '—' if event[key] is None else f'{event[key]:.2f}'
        label(d,45,y,f'{event["label"]}: 위험 {t("risk_at")} → 제동 {t("brake_at")} → 정지 {t("stopped_at")} → 해소 {t("clear_at")} → 재출발 {t("resumed_at")}',13)
        y-=20
    label(d,45,25,'위험과 제동 시각이 같아도 센서 전체 지연이나 물리 제동 반응이 0초라는 뜻은 아닙니다.',12)
    name=kind or 'whole';renderPDF.drawToFile(d,str(OUT/(name+'.pdf')));renderSVG.drawToFile(d,str(OUT/(name+'.svg')))
    with (OUT/(name+'.csv')).open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['sim_s','speed_km_h','target_speed_km_h','brake'])
        for r in selected:w.writerow([r['sim_s'],r['ego']['speed_m_s']*3.6,r['ego']['target_speed_m_s']*3.6,r['ego']['brake']])
    return dict(record=record,kind=kind,start_s=start,end_s=end,recorded_samples=len(selected),source_sha256=hashlib.sha256((root/'monitor-history.json').read_bytes()).hexdigest())


if __name__=='__main__':
    record='team-signal-20261104-234759-75364'
    output=[create(record,'turn',23,32,'교차로 오토바이 추월 위험 대응'),create(record,'crossing',46,59,'정차 차량 뒤 보행자 돌발 진입 대응'),create(record,None,0,130,'전체 주행의 속도와 제동 기록')]
    (OUT/'figures-provenance.json').write_text(json.dumps(output,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(output,ensure_ascii=False))
