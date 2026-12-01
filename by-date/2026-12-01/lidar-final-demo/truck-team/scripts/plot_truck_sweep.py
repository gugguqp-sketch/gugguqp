"""run_truck_sweep.py 결과(runs.csv) → 한 장짜리 HTML 보고서(report.html). 표준 라이브러리만 사용.

  python3 scripts/plot_truck_sweep.py results/sweep-truck-<시각>

보고서 내용
  1) 조건(알고리즘·LiDAR 거리·가정 속도)별 요약표: 충돌 수/비율, 진입 안 함, 대기 시간, 처음 감지 거리
  2) 성공 영역 지도: 오토바이 속도 구간 × 트럭과의 간격 구간, 칸마다 충돌 수/주행 수 (조건별로 나란히)
  3) 대기 시간 분포(점), 4) 오토바이 속도별 처음 감지 거리(점, LiDAR 거리별 색)
채점 기준: 충돌 = 차체 상자 겹침. 오토바이 우회전(우리 경로와 안 겹침) 주행은 '헛 대기' 확인용으로 따로 센다.
"""
import csv
import html
import statistics
import sys
from pathlib import Path

INK, INK2, GRID, SURF = '#0b0b0b', '#52514e', '#e4e3df', '#fcfcfb'
SERIES = ['#2a78d6', '#eb6834', '#1baf7a', '#eda100', '#e87ba4', '#008300']   # 고정 순서
HEAT = '#e34948'      # 충돌 비율 한 색(연함→진함)


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def truthy(v):
    return str(v).lower() in ('true', '1', 'yes')


def gap_of(r):
    """성공 영역 지도 가로축. A 칼치기: 옆 간격(cutin_gap_m). C 트럭 양보: 우리 차가 중앙선을 넘는 순간 기준 오토바이가 북쪽 정지선을 지난 시각(yield_line_offset_s, −1.0~0 s).
    예전 트럭 앞 추월: 제 차로 복귀 후 도착 시간(lead_eff_s, 더 예전 결과는 headway_s)."""
    if r.get('moto_type') == 'cutin':
        return num(r.get('cutin_gap_m'))
    if r.get('moto_type') == 'truck_yield':
        for k in ('yield_line_offset_s', 'yield_emerge_after_s', 'yield_emerge_offset_s'):
            v = num(r.get(k))
            if v is not None:
                return v
        return None
    v = num(r.get('lead_eff_s'))
    return v if v is not None else num(r.get('headway_s'))


MOTO_LABEL = dict(occlusion='트럭 앞 추월(예전)', truck_overtake='트럭 앞 추월(예전)', cutin='A 칼치기', truck_yield='C 트럭 양보 옆')


def variant(r):
    a = r['algorithm']
    tag = '%s · %s · LiDAR %g m' % (MOTO_LABEL.get(r.get('moto_type'), '트럭 뒤 오토바이'), a, num(r['lidar_range_m']) or 0)
    if a.startswith('occlusion'):
        tag += ' · 가정 %g km/h' % (num(r.get('assumed_kmh')) or 0)
    return tag


def mix(hex_color, t):
    """흰색(t=0) → hex_color(t=1)"""
    c = [int(hex_color[i:i + 2], 16) for i in (1, 3, 5)]
    return '#%02x%02x%02x' % tuple(round(255 + (x - 255) * t) for x in c)


def table(groups):
    head = ['조건', '주행', '충돌', '충돌 비율', '양보 위반(상대 급감속)', '진입 안 함', '오토바이 생략·불성립', '시나리오 오류', '오류',
            '대기 평균(초)', '대기 최대(초)', '처음 감지 중앙값(m)', '반응 지연 중앙값(초)', '우회전 주행 중 대기']
    rows = []
    for name, rs in groups.items():
        ok = [r for r in rs if not int(r.get('errors') or 0) and r['status'] != '오류']
        skipped = [r for r in ok if truthy(r.get('moto_skipped'))]
        scen = [r for r in ok if truthy(r.get('scenario_error')) and not truthy(r.get('moto_skipped'))]
        cross = [r for r in ok if not truthy(r.get('right_turn')) and not truthy(r.get('moto_skipped'))
                 and not truthy(r.get('scenario_error'))]
        react = [num(r.get('A_react_delay_s')) for r in cross if num(r.get('A_react_delay_s')) is not None]
        col = sum(truthy(r.get('collision')) for r in cross)
        yv = sum(truthy(r.get('yield_violation')) and not truthy(r.get('collision')) for r in cross)
        noentry = sum(r['status'].startswith('진입 안 함') for r in cross)
        waits = [num(r.get('wait_s')) for r in cross if num(r.get('wait_s')) is not None]
        det = [num(r.get('first_detect_dist_m')) for r in cross if num(r.get('first_detect_dist_m')) is not None]
        rt = [r for r in ok if truthy(r.get('right_turn'))]
        rt_wait = [num(r.get('wait_s')) for r in rt if num(r.get('wait_s')) is not None]
        rows.append([name, len(cross), col, '%.0f%%' % (100 * col / len(cross)) if cross else '-', yv, noentry,
                     len(skipped), len(scen), len(rs) - len(ok), '%.1f' % statistics.mean(waits) if waits else '-',
                     '%.1f' % max(waits) if waits else '-', '%.1f' % statistics.median(det) if det else '-',
                     '%.2f' % statistics.median(react) if react else '-',
                     ('%d회, 평균 %.1f초' % (len(rt), statistics.mean(rt_wait))) if rt_wait else ('%d회' % len(rt))])
    h = '<table><thead><tr>' + ''.join('<th>%s</th>' % html.escape(x) for x in head) + '</tr></thead><tbody>'
    for r in rows:
        h += '<tr>' + ''.join('<td>%s</td>' % html.escape(str(x)) for x in r) + '</tr>'
    return h + '</tbody></table>'


def heatmap(name, rs, sp_bins, hw_bins, xlabel='오토바이가 트럭 앞 제 차로로 돌아온 뒤 교차 구간 도착까지(초)'):
    cw, ch, left, top = 84, 34, 92, 26
    w, h = left + cw * len(hw_bins) + 10, top + ch * len(sp_bins) + 40
    s = ['<svg viewBox="0 0 %d %d" width="%d" height="%d" role="img" aria-label="%s">' % (w, h, w, h, html.escape(name)),
         '<text x="0" y="14" font-weight="600" fill="%s">%s</text>' % (INK, html.escape(name))]
    for i, (a, b) in enumerate(sp_bins):
        y = top + i * ch
        s.append('<text x="%d" y="%d" text-anchor="end" fill="%s">%g–%g km/h</text>' % (left - 6, y + ch / 2 + 4, INK2, a, b))
        for j, (c, d) in enumerate(hw_bins):
            x = left + j * cw
            cell = [r for r in rs if a <= num(r['moto_kmh']) < b + (1e-9 if b == sp_bins[-1][1] else 0)
                    and c <= gap_of(r) < d + (1e-9 if d == hw_bins[-1][1] else 0)]
            n = len(cell); k = sum(truthy(r.get('collision')) for r in cell)
            ne = sum(r['status'].startswith('진입 안 함') for r in cell)
            fill = '#f3f2ef' if n == 0 else mix(HEAT, .12 + .88 * k / n) if k else '#ffffff'
            label = '-' if n == 0 else '%d/%d' % (k, n)
            tip = '오토바이 %g–%g km/h, 복귀 후 도착 %.1f–%.1f초: 주행 %d, 충돌 %d, 진입 안 함 %d' % (a, b, c, d, n, k, ne)
            s.append('<g><title>%s</title><rect x="%d" y="%d" width="%d" height="%d" rx="4" fill="%s" stroke="%s" stroke-width="2"/>'
                     '<text x="%d" y="%d" text-anchor="middle" fill="%s">%s</text></g>' %
                     (html.escape(tip), x, y, cw, ch, fill, SURF, x + cw / 2, y + ch / 2 + 4,
                      '#ffffff' if n and k / n > .55 else INK, label))
    for j, (c, d) in enumerate(hw_bins):
        s.append('<text x="%d" y="%d" text-anchor="middle" fill="%s">%.1f–%.1f</text>' %
                 (left + j * cw + cw / 2, top + ch * len(sp_bins) + 16, INK2, c, d))
    s.append('<text x="%d" y="%d" text-anchor="middle" fill="%s">%s</text>' %
             (left + cw * len(hw_bins) / 2, top + ch * len(sp_bins) + 34, INK2, html.escape(xlabel)))
    return '\n'.join(s) + '</svg>'


def dots(title, series, xlabel, ylabel=None, xmax=None, ymax=None, pairs=False, xmin=0):
    """series: [(이름, 색, [(x, y, 설명)])]. pairs=False면 y는 줄 번호(띠 그림)."""
    W, H, L, B, T = 720, 60 + 34 * len(series) if not pairs else 320, 300 if not pairs else 52, 40, 30 if not pairs else 52
    allx = [p[0] for _, _, ps in series for p in ps] or [0, 1]
    x0, x1 = xmin, xmax or max(allx) * 1.08 or 1
    X = lambda v: L + (W - L - 16) * (v - x0) / (x1 - x0)
    s = ['<svg viewBox="0 0 %d %d" width="%d" height="%d" role="img" aria-label="%s">' % (W, H, W, H, html.escape(title)),
         '<text x="0" y="16" font-weight="600" fill="%s">%s</text>' % (INK, html.escape(title))]
    for k in range(6):
        v = x0 + (x1 - x0) * k / 5; x = X(v)
        s.append('<line x1="%.1f" y1="%d" x2="%.1f" y2="%d" stroke="%s"/><text x="%.1f" y="%d" text-anchor="middle" fill="%s">%.0f</text>' %
                 (x, T, x, H - B, GRID, x, H - B + 16, INK2, v))
    s.append('<text x="%d" y="%d" text-anchor="middle" fill="%s">%s</text>' % ((L + W) / 2, H - 6, INK2, html.escape(xlabel)))
    if pairs:
        ally = [p[1] for _, _, ps in series for p in ps] or [1]
        y1 = ymax or max(ally) * 1.1 or 1
        Y = lambda v: (H - B) - (H - B - T) * v / y1
        for k in range(5):
            v = y1 * k / 4
            s.append('<line x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="%s"/><text x="%d" y="%.1f" text-anchor="end" fill="%s">%.0f</text>' %
                     (L, Y(v), W - 16, Y(v), GRID, L - 6, Y(v) + 4, INK2, v))
        if ylabel:
            s.append('<text x="12" y="%d" fill="%s" transform="rotate(-90 12 %d)" text-anchor="middle">%s</text>' %
                     ((H - B + T) / 2, INK2, (H - B + T) / 2, html.escape(ylabel)))
        lx = L
        for name, color, ps in series:
            s.append('<circle cx="%d" cy="%d" r="5" fill="%s"/><text x="%d" y="%d" fill="%s">%s</text>' %
                     (lx, T - 18, color, lx + 9, T - 14, INK, html.escape(name)))
            lx += 30 + 8 * len(name)
            for x, y, tip in ps:
                s.append('<g><title>%s</title><circle cx="%.1f" cy="%.1f" r="4.5" fill="%s" stroke="%s" stroke-width="2"/></g>' %
                         (html.escape(tip), X(x), Y(y), color, SURF))
    else:
        for i, (name, color, ps) in enumerate(series):
            y = T + 20 + 34 * i
            s.append('<text x="%d" y="%d" text-anchor="end" fill="%s">%s</text>' % (L - 8, y + 4, INK, html.escape(name)))
            for x, _, tip in ps:
                s.append('<g><title>%s</title><circle cx="%.1f" cy="%d" r="4.5" fill="%s" fill-opacity=".75" stroke="%s" stroke-width="1.5"/></g>' %
                         (html.escape(tip), X(x), y, color, SURF))
    return '\n'.join(s) + '</svg>'


def main(sweep_dir):
    sweep_dir = Path(sweep_dir)
    rows = list(csv.DictReader((sweep_dir / 'runs.csv').open()))
    rows = [r for r in rows if num(r.get('moto_kmh')) is not None]
    groups = {}
    for r in rows:
        groups.setdefault(variant(r), []).append(r)
    groups = dict(sorted(groups.items()))
    cross = {k: [r for r in v if not truthy(r.get('right_turn')) and r['status'] != '오류' and not truthy(r.get('moto_skipped'))
                 and not truthy(r.get('scenario_error'))] for k, v in groups.items()}
    sp_bins = [(60, 70), (70, 80), (80, 90), (90, 100)]
    hw_bins = [(0.3, 0.6), (0.6, 0.9), (0.9, 1.2), (1.2, 1.6), (1.6, 2.0)]   # 복귀 후 교차 구간 도착까지(초)
    parts = ['<h2>1. 조건별 요약</h2>', table(groups),
             '<p class="note">충돌 비율의 분모는 오토바이가 직진해 우리 경로를 지나는 주행만 셉니다. '
             '양보 위반 = 충돌은 없었지만 우리 차 때문에 상대 차가 2.5 m/s² 넘게 급감속한 주행. '
             '오토바이 생략·불성립(예: 우리 차가 양보를 받지 않음, 마주 오는 차와 겹쳐 생략)과 시나리오 오류(시험 차량끼리 겹침)는 분모에서 뺍니다. '
             '마지막 칸은 오토바이가 우회전해 위험이 없었는데도 기다린 경우(헛 대기)입니다.</p>',
             '<h2>2. 성공 영역 지도 (칸 = 충돌 수 / 주행 수)</h2><div class="row">']
    cut_bins = [(0.5, 0.6), (0.6, 0.7), (0.7, 0.8), (0.8, 0.9), (0.9, 1.0)]
    yld_bins = [(-1.0, -0.8), (-0.8, -0.6), (-0.6, -0.4), (-0.4, -0.2), (-0.2, 0.0)]
    for k, v in cross.items():
        mt = groups[k][0].get('moto_type') if groups[k] else ''
        if mt == 'cutin':
            parts.append(heatmap(k, v, sp_bins, cut_bins, 'A 칼치기: 우리 차 왼쪽 면과의 옆 간격(m)'))
        elif mt == 'truck_yield':
            parts.append(heatmap(k, v, sp_bins, yld_bins, 'C: 우리 차 중앙선 진입 기준 오토바이 정지선 통과(초, −면 먼저)'))
        else:
            parts.append(heatmap(k, v, sp_bins, hw_bins))
    parts.append('</div><p class="note">흰 칸 = 충돌 없음, 붉을수록 충돌 비율 높음, 회색 = 해당 조건 주행 없음. 칸에 마우스를 올리면 진입 안 함 횟수도 보입니다.</p>')
    wait_series = []
    for i, (k, v) in enumerate(cross.items()):
        pts = [(num(r['wait_s']), 0, '시드 %s · %s · 오토바이 %.0f km/h · 대기 %.1f초' %
                (r['seed'], r['status'], num(r['moto_kmh']), num(r['wait_s'])))
               for r in v if num(r.get('wait_s')) is not None]
        wait_series.append((k, SERIES[i % len(SERIES)], pts))
    parts += ['<h2>3. 정지선 대기 시간</h2>', dots('조건별 대기 시간(점 하나 = 주행 하나)', wait_series, '대기 시간(초)')]
    by_range = {}
    for r in rows:
        if r['algorithm'] != 'current' or num(r.get('first_detect_dist_m')) is None:
            continue
        by_range.setdefault('LiDAR %g m' % num(r['lidar_range_m']), []).append(
            (num(r['moto_kmh']), num(r['first_detect_dist_m']),
             '시드 %s · 오토바이 %.0f km/h · 처음 감지 %.1f m (교차 구간까지 %s m)' %
             (r['seed'], num(r['moto_kmh']), num(r['first_detect_dist_m']), r.get('first_detect_to_conflict_m'))))
    det_series = [(k, SERIES[i % len(SERIES)], v) for i, (k, v) in enumerate(sorted(by_range.items()))]
    parts += ['<h2>4. 오토바이를 처음 잡은 거리</h2>',
              dots('오토바이 속도별 처음 감지 거리 (current 알고리즘 주행)', det_series, '오토바이 속도(km/h)',
                   '처음 감지 거리(m)', pairs=True, xmin=50, xmax=110, ymax=110)]
    doc = ('<!DOCTYPE html><html lang="ko"><meta charset="utf-8"><title>교차로 혼합 교통 반복 시험</title>'
           '<style>body{font-family:sans-serif;background:%s;color:%s;max-width:1100px;margin:24px auto;padding:0 16px;font-size:14px}'
           'svg{font-size:12px;margin:6px 18px 6px 0}table{border-collapse:collapse}th,td{border-bottom:1px solid %s;padding:5px 9px;text-align:right}'
           'th:first-child,td:first-child{text-align:left}.row{display:flex;flex-wrap:wrap}.note{color:%s}</style>'
           '<h1>교차로 혼합 교통(트럭·오토바이·배경 차) · 자동 반복 결과</h1><p class="note">%s · 주행 %d회 · 충돌 = 차체 상자 겹침(채점 전용 정답 좌표)</p>%s</html>'
           % (SURF, INK, GRID, INK2, html.escape(str(sweep_dir)), len(rows), '\n'.join(parts)))
    out = sweep_dir / 'report.html'
    out.write_text(doc, encoding='utf-8')
    print(out)


if __name__ == '__main__':
    main(sys.argv[1])
