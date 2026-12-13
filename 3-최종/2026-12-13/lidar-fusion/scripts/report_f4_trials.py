"""F4 반복 시험을 표와 발표용 비교 그래프로 정리한다."""
import argparse
import csv
import json
import math
from pathlib import Path

from reportlab.graphics.charts.lineplots import LinePlot
from reportlab.graphics.shapes import Drawing, Line, String
from reportlab.graphics import renderPDF
from reportlab.lib import colors
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont


BLUE = colors.HexColor('#1765A4')
TEAL = colors.HexColor('#007D72')
INK = colors.HexColor('#162A39')
MUTED = colors.HexColor('#49606D')
GRID = colors.HexColor('#D7E1E6')
FREQ_COLORS = {10: BLUE, 15: TEAL}


def latest_trials(batch):
    ordered = json.loads((batch/'plan.json').read_text())
    measurements = {}
    for path in sorted(batch.glob('*/result.json')):
        row = json.loads(path.read_text())
        if row['outcome'] == 'error' or row['exit_code'] != 0:
            continue
        summary = json.loads((batch.parent/row['folder']/'summary.json').read_text())
        line = summary.get('bike_line_s')
        row['bike_line_s'] = line
        for field in ('first_match_s', 'brake_s'):
            row[field.replace('_s', '_vs_line_s')] = (
                round(row[field]-line, 3) if row[field] is not None and line is not None else None)
        measurements[row['case_id']] = row
    return [measurements[c['case_id']] for c in ordered if c['case_id'] in measurements]


def save_pairs(rows, path):
    pairs = {}
    for row in rows:
        group = (row['target_kmh'], row['space_frame'])
        pairs.setdefault(group, {})[row['rotation_hz']] = row

    def advancement(a, b, field):
        if a[field] is not None and b[field] is not None:
            return round(a[field]-b[field], 3)

    headers = ['목표 속도(km/h)', '출발 요청(초)', '10Hz 첫 관측과 정지선 시각 차이(초)',
               '15Hz 첫 관측과 정지선 시각 차이(초)', '첫 관측 앞당김(초)',
               '제동 명령 앞당김(초)', '10Hz 최소 간격(m)', '15Hz 최소 간격(m)',
               '10Hz 결과', '15Hz 결과']
    with path.open('w', newline='', encoding='utf-8-sig') as out:
        writer = csv.writer(out)
        writer.writerow(headers)
        for rates in pairs.values():
            if not rates.keys() >= {10,15}:
                continue
            slow, fast = rates[10], rates[15]
            writer.writerow([slow['target_kmh'], slow['requested_s'], slow['first_match_vs_line_s'],
                             fast['first_match_vs_line_s'], advancement(slow,fast,'first_match_s'),
                             advancement(slow,fast,'brake_s'),
                             round(slow['min_gap_m'],3) if slow['min_gap_m'] is not None else None,
                             round(fast['min_gap_m'],3) if fast['min_gap_m'] is not None else None,
                             slow['outcome'], fast['outcome']])


def chart(drawing, rows, x, y, frame, metric, ylabel, span, step):
    panel = LinePlot()
    panel.x, panel.y, panel.width, panel.height = x, y, 285, 127
    panel.lines[0].strokeColor = BLUE
    panel.lines[1].strokeColor = TEAL
    for i in range(2):
        panel.lines[i].strokeWidth = 2
    panel.xValueAxis.valueMin, panel.xValueAxis.valueMax = 45, 85
    panel.xValueAxis.valueSteps = [50, 65, 80]
    panel.xValueAxis.labelTextFormat = '%d'
    panel.xValueAxis.labels.fontName = 'Nanum'
    panel.yValueAxis.valueMin, panel.yValueAxis.valueMax = span
    panel.yValueAxis.valueStep = step
    panel.yValueAxis.labels.fontName = 'Nanum'
    panel.yValueAxis.visibleGrid = True
    panel.yValueAxis.gridStrokeColor = GRID
    panel.yValueAxis.gridStrokeWidth = .6
    panel.data = []
    from reportlab.graphics.widgets.markers import makeMarker
    for idx, hz in enumerate((10, 15)):
        cells = sorted((r for r in rows if r['rotation_hz']==hz and r['space_frame']==frame),
                       key=lambda r: r['target_kmh'])
        samples = [(r['target_kmh'], r[metric]) for r in cells if r[metric] is not None]
        panel.lines[idx].strokeWidth = 2 if len(samples) >= 2 else 0
        panel.data.append(samples)
        panel.lines[idx].symbol = makeMarker('FilledCircle' if hz==10 else 'FilledDiamond')
        panel.lines[idx].symbol.size = 7
        panel.lines[idx].symbol.fillColor = FREQ_COLORS[hz]
        panel.lines[idx].symbol.strokeColor = FREQ_COLORS[hz]
    panel.joinedLines = all(len(samples) == 3 for samples in panel.data)
    drawing.add(panel)
    threshold = .5 if metric == 'min_gap_m' else 0
    threshold_y = y + 127*(threshold-span[0])/(span[1]-span[0])
    drawing.add(Line(x, threshold_y, x+285, threshold_y, strokeWidth=.9, strokeDashArray=[4,3],
                     strokeColor=colors.HexColor('#98603E')))
    drawing.add(String(x,y+139,ylabel,fontName='Nanum',fontSize=10,fillColor=INK))
    drawing.add(String(x+142,y-29,'오토바이 목표 속도 (km/h)',textAnchor='middle',fontName='Nanum',
                       fontSize=10,fillColor=MUTED))


def render(rows, path, font):
    pdfmetrics.registerFont(TTFont('Nanum', str(font)))
    pdfmetrics.registerFont(TTFont('NanumBold', str(font.with_name('NanumGothicBold.ttf'))))
    drawing = Drawing(790, 578)
    drawing.add(String(35,542,'오토바이 검출이 늦어지면 최소 간격은 어떻게 달라질까?',
                       fontName='NanumBold',fontSize=23,fillColor=INK))
    drawing.add(String(36,516,'CARLA 용암 교차로 · 목표 속도 3가지 × 출발 시점 2가지 × LiDAR 2가지',
                       fontName='Nanum',fontSize=12,fillColor=MUTED))
    for x, hz, mark in [(575,10,'●'),(675,15,'◆')]:
        drawing.add(String(x,512,f'{mark} {hz} Hz',fontName='NanumBold',fontSize=14,fillColor=FREQ_COLORS[hz]))
    gap_max = max(1.5, math.ceil(max(r['min_gap_m'] or 0 for r in rows)/.5)*.5)
    offsets = [r['first_match_vs_line_s'] for r in rows if r['first_match_vs_line_s'] is not None]
    span = (min(-.5, (int(min(offsets, default=0)/.5)-1)*.5),
            max(.5, (int(max(offsets, default=0)/.5)+1)*.5))
    for x, frame in ((75,97),(444,123)):
        drawing.add(String(x,478,f'Space 입력 {frame/30:.2f}초',
                           fontName='NanumBold',fontSize=14,fillColor=INK))
        chart(drawing, rows, x, 320, frame, 'min_gap_m','두 차체의 최소 간격 (m)',(0,gap_max),.5)
        chart(drawing, rows, x, 111, frame, 'first_match_vs_line_s',
              '정지선 통과 시점 대비 첫 관측 후보 (초)',span,.5)
    notes = [
        f'점 하나는 CARLA 주행 한 회를 뜻합니다. 그래프에는 완료 또는 간격 기준 중단 등 기록이 있는 {len(rows)}회를 사용했습니다.',
        '위 점선은 근접 중단 기준 0.50 m입니다. 아래 점선은 오토바이의 정지선 통과 시각이며 양수는 통과한 뒤 포착입니다.',
        '좌표 기반 후보 매칭으로 포착 시각을 평가했습니다. 일정한 수평 각도 간격을 맞추기 위해 15 Hz의 초당 점 수를 늘렸습니다.',
    ]
    for i, note in enumerate(notes):
        drawing.add(String(36,66-i*16,note,fontName='Nanum',fontSize=9.5,fillColor=MUTED))
    renderPDF.drawToFile(drawing, str(path), '트럭 뒤 오토바이 F4 검증')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    parser.add_argument('--font', type=Path, default=Path('/usr/share/fonts/truetype/nanum/NanumGothic.ttf'))
    args = parser.parse_args()
    rows = latest_trials(args.batch)
    if not rows:
        parser.error('CARLA에서 정상적으로 기록한 회차가 필요합니다.')
    with (args.batch/'analysis.csv').open('w', newline='', encoding='utf-8-sig') as out:
        writer = csv.DictWriter(out, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    save_pairs(rows, args.batch/'pair_comparison.csv')
    render(rows, args.batch/'F4_오토바이_비교.pdf', args.font)


if __name__ == '__main__':
    main()
