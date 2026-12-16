"""엇갈림 시연(MARKET_TRAFFIC_CROSSING=1) 결과 요약. python summarize_crossing_demo.py results/crossing-demo-301 ...

회차마다: 엇갈린 두 차가 우리 직진선을 지난 시각(초록불 기준), 두 차가 감시 구역에 함께 있었는지,
라이다가 각 차를 우리 경로 통과 전에 알아챘는지, 출발 허용 시각, 우리 차 앞범퍼와의 거리.
"""
import json
import sys
from pathlib import Path

from analyze_market_traffic import analyze_run


def main():
    for folder in map(Path, sys.argv[1:]):
        if not (folder / 'summary.json').exists():
            print(f'{folder.name}: 결과 없음')
            continue
        row, passages = analyze_run(folder, folder.name)
        park = json.loads((folder / 'parking' / 'auto' / 'summary.json').read_text())
        mt = park.get('market_traffic') or {}
        pair = (mt.get('crossing_pair') or {}).get('ids', [])
        cars = {c['id']: c for c in mt.get('cars', [])}
        t_green = row.get('t_green')
        print(f"\n■ {folder.name} · 결과 {row['outcome']} · 초록불 {t_green}초 · 카메라 3회 확인 {row.get('confirmed_after_green_s')}초 뒤 · "
              f"출발 허용 {row.get('release_after_green_s')}초 뒤 · 허용 뒤 재정지 {row.get('restops_after_release')}회 "
              f"({row.get('restop_reasons') or '-'})")
        for info in mt.get('runners') or []:
            if not info.get('placed'):
                print(f"  - {info.get('id')}: 배치 안 됨 {info.get('tried')}")
        for cid in pair:
            c = cars.get(cid, {})
            p = next((x for x in passages if x['id'] == cid), None)
            side = '오른쪽' if c.get('final_move', '').startswith('SB') else '왼쪽'
            line = c.get('events', {}).get('ego_line_s')
            if p is None:
                print(f"  - {side} {c.get('model_used', '').split('.')[-1]}: 감시 구역 기록 없음 (우리선 통과 {line})")
                continue
            judge = ('제때 감지' if p['timely'] else '늦게 감지' if p['detected'] else '감지 못함')
            print(f"  - {side} {c.get('model_used', '').split('.')[-1]} {c.get('v_des', 0)*3.6:.0f} km/h: 우리 경로 통과 "
                  f"초록불 {p['line_after_green_s']:+.2f}초 · 함께 있던 차 {p['max_concurrent']}대 · {judge}"
                  + (f"(통과 {p['detect_before_ego_line_s']:+.2f}초 전)" if p['detected'] and p['detect_before_ego_line_s'] is not None else '')
                  + f" · 그때 우리 차 앞범퍼까지 {p['ego_front_gap_at_line_m']} m · 통과 전 출발 허용 {'예' if p['permitted_before_pass'] else '아니오'}")
        print(f"  우리 차와 교차 차량 최소 간격 {row.get('min_ego_gap_m')} m · 앞차와 교차 차량 최소 간격 {row.get('lead_min_gap_moving_m')} m"
              f" · 주차 {row.get('park_phase')} (좌우 {row.get('park_center_cm')} cm)")


if __name__ == '__main__':
    main()
