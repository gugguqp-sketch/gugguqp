import json, sys, csv, statistics as st
from pathlib import Path
ROOT = Path('<경로>/gugguqp/3-최종/2026-12-15_오토바이늦은출발/lidar-fusion/results')
for name in sys.argv[1:]:
    d = ROOT / name
    s = json.loads((d / 'summary.json').read_text())
    rows = [r for r in csv.DictReader(open(d / 'frame_times.csv')) if r['interval_ms']]
    iv = [float(r['interval_ms']) for r in rows]
    med = lambda c: st.median(float(r[c]) for r in rows)
    ys = s.get('yield_stats') or {}
    ev = [(e['sim_s'], e['mode'], e.get('speed_m_s')) for e in s.get('yield_events', [])][:8]
    print(name[-21:], 'Space', s.get('enter_s'), s['outcome'], 'gap', round(s.get('motorcycle_min_gap_after_enter_m') or -1, 2),
          'near', s.get('near_miss'), 'obs', (s.get('motorcycle_observed') or {}).get('sim_s'),
          '| stop_s', round(s.get('stopped_seconds', 0), 2), 'yield', {k: ys.get(k) for k in ('first_crawl_s', 'first_stop_s', 'first_go_s', 'min_yield_speed_m_s')},
          '| tick med', round(st.median(iv), 1), 'over55', sum(x > 55 for x in iv), 'over75', sum(x > 75 for x in iv),
          'filter', round(med('filter'), 1), 'track', round(med('tracking'), 1), 'lanes', round(med('lanes'), 1), 'wait', round(med('wait'), 1))
    print('   events', ev)
