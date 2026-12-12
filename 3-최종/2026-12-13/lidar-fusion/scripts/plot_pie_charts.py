"""입력 시점 반복 시험(검증/입력시험/raw/T*/summary.json)을 원형 그래프 SVG로 그린다. 표준 라이브러리만 필요하다.

사용법: python3 scripts/plot_pie_charts.py [원자료 폴더] [출력 폴더]
기본값: ../../2026-12-12/검증/입력시험/raw → ../검증/전일원형그래프
결과가 completed/near 인 회차만 센다(trials.csv와 같은 13회, 서버 오류로 끝난 회차 제외).
"""
from pathlib import Path
import json
import math
import sys

HERE = Path(__file__).resolve().parents[1]
RAW = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parents[1] / '2026-12-12/검증/입력시험/raw'
OUT = Path(sys.argv[2]) if len(sys.argv) > 2 else HERE.parent / '검증/전일원형그래프'

COLORS = ['#257de0', '#f47230', '#00b894']   # 범주 1·2·3번 색(순서 고정)
TEXT, MUTED, SURFACE = '#1f1f1f', '#5c5c5c', '#ffffff'
FONT = "'Noto Sans CJK KR','Noto Sans KR','Apple SD Gothic Neo','Malgun Gothic',sans-serif"


def esc(text):
    return str(text).replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


def pie(target, title, subtitle, slices, unit, note):
    """slices: [(이름, 값)]. 12시 방향부터 시계 방향, 조각 사이 2px 흰 틈, 각 조각에 비율과 개수를 직접 적는다."""
    width, height, cx, cy, r = 760, 520, 230, 265, 165
    total = sum(v for _, v in slices)
    parts = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" width="{width}" height="{height}" '
             f'font-family="{FONT}" role="img" aria-labelledby="t d">',
             f'<title id="t">{esc(title)}</title><desc id="d">{esc(subtitle)}: ' +
             ', '.join(f'{esc(n)} {v:,}{unit}' for n, v in slices) + '</desc>',
             f'<rect width="{width}" height="{height}" fill="{SURFACE}"/>',
             f'<text x="32" y="44" font-size="22" font-weight="700" fill="{TEXT}">{esc(title)}</text>',
             f'<text x="32" y="72" font-size="14" fill="{MUTED}">{esc(subtitle)}</text>']
    start = -math.pi / 2
    for i, (name, value) in enumerate(slices):
        share = value / total
        end = start + 2 * math.pi * share
        color = COLORS[i]
        if share >= 0.9999:
            parts.append(f'<circle cx="{cx}" cy="{cy}" r="{r}" fill="{color}"/>')
        elif share > 0:
            x1, y1 = cx + r * math.cos(start), cy + r * math.sin(start)
            x2, y2 = cx + r * math.cos(end), cy + r * math.sin(end)
            large = 1 if end - start > math.pi else 0
            parts.append(f'<path d="M{cx},{cy} L{x1:.2f},{y1:.2f} A{r},{r} 0 {large} 1 {x2:.2f},{y2:.2f} Z" '
                         f'fill="{color}" stroke="{SURFACE}" stroke-width="2" stroke-linejoin="round">'
                         f'<title>{esc(name)}: {value:,}{unit} ({share:.1%})</title></path>')
        # 조각 안(큰 조각) 또는 바깥(작은 조각)에 비율 표시
        mid = (start + end) / 2
        inside = share >= 0.12
        lr = r * (0.62 if inside else 1.18)
        lx, ly = cx + lr * math.cos(mid), cy + lr * math.sin(mid)
        fill = SURFACE if inside else TEXT
        anchor = 'middle' if inside else ('start' if math.cos(mid) >= 0 else 'end')
        parts.append(f'<text x="{lx:.1f}" y="{ly + 6:.1f}" font-size="18" font-weight="700" fill="{fill}" '
                     f'text-anchor="{anchor}">{share:.0%}</text>')
        start = end
    # 범례: 색 + 이름 + 개수 (색만으로 구분하지 않게)
    ly = 200
    for i, (name, value) in enumerate(slices):
        parts.append(f'<rect x="460" y="{ly - 13}" width="16" height="16" rx="3" fill="{COLORS[i]}"/>'
                     f'<text x="486" y="{ly}" font-size="16" fill="{TEXT}">{esc(name)}</text>'
                     f'<text x="486" y="{ly + 22}" font-size="14" fill="{MUTED}">{value:,}{unit} · {value / total:.1%}</text>')
        ly += 62
    parts.append(f'<text x="460" y="{ly + 6}" font-size="14" fill="{MUTED}">합계 {total:,}{unit}</text>')
    for k, line in enumerate(note):
        parts.append(f'<text x="32" y="{462 + 18 * k}" font-size="12" fill="{MUTED}">{esc(line)}</text>')
    parts.append('</svg>')
    target.write_text('\n'.join(parts) + '\n', encoding='utf-8')


def main():
    runs = []
    for path in sorted(RAW.glob('T*/summary.json')):
        data = json.loads(path.read_text(encoding='utf-8'))
        if data.get('outcome') in ('completed', 'near'):
            runs.append((path.parent.name, data))
    if not runs:
        sys.exit(f'{RAW}에서 completed/near 회차를 찾지 못했습니다.')
    OUT.mkdir(parents=True, exist_ok=True)
    n = len(runs)
    done = sum(d['outcome'] == 'completed' for _, d in runs)
    near = n - done
    frames = sum(d['paint_lanes']['frames'] for _, d in runs)
    detected = sum(d['paint_lanes']['detected_frames'] for _, d in runs)
    snow = sum(d['snow']['snow_points'] for _, d in runs)
    removed = sum(d['snow']['removed_snow_points'] for _, d in runs)
    scene_removed = sum(d['snow']['removed_scene_points'] for _, d in runs)
    late = sum(d['snow'].get('discarded_without_sweep_support', 0) for _, d in runs)
    collisions = sum(len(d.get('collisions') or []) for _, d in runs)
    ids = f'{runs[0][0]}~{runs[-1][0]}'

    pie(OUT / 'outcome.svg', '주행 결과', f'자동 재현 입력 {n}회 ({ids}) · 충돌 이벤트 {collisions}건',
        [('완료', done), ('근접 중단 (간격 0.5m 미만)', near)], '회',
        ['근접 중단은 모두 오토바이 출발 요청이 늦은 회차(4.6초, 5.0초)다. 충돌 이벤트가 없다고 안전하다는 뜻은 아니다.'])
    pie(OUT / 'paint_lanes.svg', 'LiDAR 도색 반사 차선 검출', f'{n}회 교차로 구간 LiDAR 프레임 합계',
        [('차선 검출', detected), ('검출 못함', frames - detected)], '프레임',
        ['도색 반사율은 시뮬레이터에서 LiDAR 노면 점에 추가했다(CARLA 기본 LiDAR에는 없음).',
         '검출기는 도색 위치를 모르고 x, y, z, 반사강도만 쓴다. 조향에는 쓰지 않고 모니터에 표시만 한다.'])
    pie(OUT / 'snow_filter.svg', '합성 눈 점 · 1단계(반사강도) 필터', f'{n}회 hybrid 눈 필터 · 합성 눈 점 합계',
        [('1단계에서 제거', removed), ('1단계 통과', snow - removed)], '점',
        [f'같은 단계에서 눈이 아닌 장면 점 {scene_removed:,}개도 함께 제거됐다(그래프에 미포함).',
         f'통과한 점은 2단계(스윕 지지)에서 {late:,}개가 더 제거되지만 눈/장면 구분 기록이 없어 나누지 않았다.'])
    stats = dict(runs=[r for r, _ in runs], completed=done, near=near, collisions=collisions,
                 paint_frames=frames, paint_detected=detected, snow_points=snow, snow_removed=removed,
                 scene_removed=scene_removed, sweep_support_removed=late)
    (OUT / 'pie_data.json').write_text(json.dumps(stats, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(stats, ensure_ascii=False))


if __name__ == '__main__':
    main()
