"""오토바이 입력 시점별 간격를 SVG로 그린다. 표준 라이브러리만 필요하다."""
from pathlib import Path
import csv
import math
import sys


def chart(target, title, subtitle, x_label, y_label, groups, marks, max_x, min_x=0):
    data = [p for _, _, points in groups for p in points]
    y_max = max(1, math.ceil(max(y for x,y in data)*1.15))
    x_at = lambda x: 110 + 880*(x-min_x)/(max_x-min_x)
    y_at = lambda y: 435 - 285*y/y_max
    items = ['<svg xmlns="http://www.w3.org/2000/svg" width="1060" height="550" viewBox="0 0 1060 550">',
             '<rect width="1060" height="550" fill="#0b1521"/>',
             '<g font-family="Noto Sans CJK KR,Malgun Gothic,sans-serif" fill="#edf4fb">']
    def label(x,y,s,size=17,anchor='start',color='#edf4fb',weight=400):
        items.append(f'<text x="{x}" y="{y}" font-weight="{weight}" text-anchor="{anchor}" font-size="{size}" fill="{color}">{s}</text>')
    def line(x1,y1,x2,y2,color='#294052',style=''):
        items.append(f'<line x1="{x1}" x2="{x2}" y1="{y1}" y2="{y2}" stroke="{color}" {style}/>')
    label(38,48,title,30,weight=700)
    label(40,84,subtitle,18,color='#b6c7db')
    label(38,129,y_label,17,color='#bacad9')
    for n in range(6):
        y = y_max*n/5
        line(110,y_at(y),990,y_at(y))
        label(92,y_at(y)+6,f'{y:g}',anchor='end')
    for x in marks:
        label(x_at(x),464,f'{x:g}',anchor='middle')
    line(110,150,110,435,'#91a4bb')
    label(550,502,x_label,19,'middle')
    line(110,y_at(.5),990,y_at(.5),'#ffc671','stroke-dasharray="6 5" stroke-width="2"')
    label(38,533,'주황 점선은 0.50 m 근접 중단 기준입니다. 각 점은 한 회차이며 선은 측정점을 이은 것입니다.',15,color='#ffc671')
    for j,(name,color,pts) in enumerate(groups):
        label(480+260*j,128,name,17,color=color,weight=700)
        coords=' '.join(f'{x_at(x)},{y_at(y)}' for x,y in pts)
        items.append(f'<polyline points="{coords}" fill="none" stroke="{color}" stroke-width="3"/>')
        for x,y in pts:
            px,py=x_at(x),y_at(y)
            items.append(f'<circle cx="{px}" cy="{py}" r="6" fill="{color}" stroke="#0b1521" stroke-width="1.5"/>')
            offset = -13
            label(px,py+offset,f'{y:.2f}',16,'middle',color,700)
    items.append('</g></svg>')
    target.write_text('\n'.join(items))


def plot(directory):
    with (directory/'trials.csv').open(encoding='utf-8-sig') as f:
        rows = {r['case_id']:r for r in csv.DictReader(f)}
    def points(indices, x, y):
        return [(float(rows[f'T{i:02}'][x]),float(rows[f'T{i:02}'][y])) for i in indices]
    b = sorted(points(range(4,12),'space_s','bike_min_gap_m'))
    chart(directory/'motorcycle.svg','오토바이 출발 요청 시점별 최소 간격',
          'T04–T11  ·  오토바이 시드 7  ·  밴 앞 보행자 정지  ·  눈 필터 켬',
          '자율차 주행 시작부터 Space 입력까지 (초)','오토바이와의 최소 간격 (m)',
          [('교차로 부분 시험 8회','#5ee2cb',b)], [1,1.7,2.6,3.25,3.9,4.2,4.6,5], 5.25)
if __name__=='__main__':
    plot(Path(sys.argv[1]))
