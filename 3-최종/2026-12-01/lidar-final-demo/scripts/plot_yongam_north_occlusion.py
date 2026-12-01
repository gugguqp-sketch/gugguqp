"""북쪽 가림 시험의 실측 최소 간격을 SVG로 비교한다."""
import argparse
import json
from pathlib import Path
from statistics import median


def plot(summary, output):
    rows = [r for r in json.loads(summary.read_text()) if r['npc_speed_kmh']]
    if not rows:
        raise ValueError('오토바이 시험 결과가 없음')
    modes = {'reactive': ('#b54835', '기존 위험 판단'), 'occlusion': ('#007e78', '가림 감속 추가')}
    left, top, width, height = 105, 105, 710, 345
    bottom = top + height
    max_gap = max(1.5, max(r['minimum_gap_m'] for r in rows) * 1.12)

    def x(speed):
        return left + width * (speed - 50) / 70

    def y(gap):
        return bottom - height * gap / max_gap

    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="920" height="585" viewBox="0 0 920 585">',
           '<rect width="920" height="585" fill="white"/>',
           '<g font-family="Noto Sans CJK KR,sans-serif" fill="#192c44">']

    def label(xpos, ypos, value, size=16, anchor='start'):
        svg.append(f'<text x="{xpos:.2f}" y="{ypos:.2f}" font-size="{size}" text-anchor="{anchor}">{value}</text>')

    label(48, 42, '북쪽 트럭 뒤 오토바이 · 최소 간격 비교', 26)
    label(48, 70, f'개별 주행 {len(rows)}건 · 선은 속도별 중앙값 · 같은 좌표의 점은 겹침')
    label(left, 97, 'A–오토바이 최소 차체 간격 (m)')
    for i in range(7):
        value = i * max_gap / 6
        pos = y(value)
        svg.append(f'<path d="M{left} {pos:.2f} h{width}" stroke="#e0e7ef"/>')
        label(left - 12, pos + 5, f'{value:.2f}', 14, 'end')
    svg.append(f'<path d="M{left} {top} V{bottom} h{width}" stroke="#192c44" fill="none"/>')
    svg.append(f'<path d="M{left} {y(.5):.2f} h{width}" stroke="#845654" stroke-dasharray="5 4"/>')
    label(left + width, y(.5) - 8, '0.5 m 미만이면 시험 중단', 14, 'end')
    for speed in sorted({r['npc_speed_kmh'] for r in rows}):
        label(x(speed), bottom + 24, speed, 15, 'middle')
    label(left + width / 2, bottom + 57, '오토바이 통과 구간 실측 속도 (km/h)', 17, 'middle')
    for index, (mode, (color, name)) in enumerate(modes.items()):
        selected = [r for r in rows if r['mode'] == mode]
        groups = {}
        for row in selected:
            groups.setdefault(row['npc_speed_kmh'], []).append(row)
        centers = [(median(r['measured_passage_npc_kmh'] for r in group),
                    median(r['minimum_gap_m'] for r in group))
                   for _, group in sorted(groups.items())]
        coords = ' '.join(f'{x(speed):.2f},{y(gap):.2f}' for speed, gap in centers)
        svg.append(f'<polyline points="{coords}" fill="none" stroke="{color}" stroke-width="2.5"/>')
        for row in selected:
            xpos = x(row['measured_passage_npc_kmh'])
            ypos = y(row['minimum_gap_m'])
            svg.append(f'<circle cx="{xpos:.2f}" cy="{ypos:.2f}" r="5" fill="{color}">')
            svg.append(f'<title>{name}, {row["planned_arrival_s"]:.3f}초, '
                       f'{row["minimum_gap_m"]:.3f} m</title></circle>')
        legend_x = 255 + index * 250
        svg.append(f'<circle cx="{legend_x}" cy="535" r="5" fill="{color}"/>')
        label(legend_x + 13, 541, name)
    label(48, 570, '간격 기준 중단과 시간 제한도 포함. 이 그림의 간격은 주행 완료를 의미하지 않음.', 14)
    output.write_text('\n'.join(svg) + '\n</g></svg>\n', encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('summary', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    plot(args.summary, args.output)
