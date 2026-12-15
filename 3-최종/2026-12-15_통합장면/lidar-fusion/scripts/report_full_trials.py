"""전체 주행만 모아 입력 시각, 도로·주차 충돌, 신호와 차단봉 확인 순서를 함께 기록한다."""
import argparse
import json
from pathlib import Path
from export_timing_trials import summarize, save_csv, delta


def report(batches, target):
    rows = []
    for batch in batches:
        for line in (batch/'runs.jsonl').read_text().splitlines():
            case = json.loads(line)
            if case['scope'] != 'full':
                continue
            folder = batch.parent/case['folder']
            if case['outcome'] == 'error':
                rows.append(dict(case_id=case['case_id'], outcome='error', run_id=folder.name, batch=batch.name))
                continue
            row = summarize(case, folder)
            d = json.loads((folder/'summary.json').read_text())
            p = d.get('parking') or {}
            signal = (p.get('market_signal') or {}).get('events') or {}
            row.update(batch=batch.name,
                       blind_approach_s=d.get('side_approach_s'),
                       first_side_entry_brake_s=d.get('side_entry_brake_s'),
                       walker_seen_to_brake_s=delta(row['walker_brake_s'],row['walker_first_seen_s']),
                       background_cross_delay_s=p.get('background_cross_delay_s'),
                       green_to_permission_s=delta(signal.get('release'),signal.get('confirmed_green')))
            g = p.get('gate_events') or {}
            park = p.get('parking') or {}
            err = park.get('error') or {}
            edges = err.get('edge_m') or {}
            events = park.get('events') or {}
            times = [g.get(k+'_s') for k in ('vehicle_stopped','lift','lidar_clear','crossed','deck_reached')]
            raised = g.get('fully_raised_s')
            ordered = (all(t is not None for t in times) and all(a < b for a,b in zip(times,times[1:]))
                       and raised is not None and times[1] < raised <= times[2])
            row.update(entry_status=p.get('status'),raised_to_permission_s=delta(times[2],raised))
            row.update(parking_collisions=len(p['collisions']) if 'collisions' in p else None,
                       gate_order=ordered, clear_to_cross_s=delta(times[3],times[2]),
                       reverse_to_park_s=delta(events.get('parked_s'),events.get('reverse_s')),
                       depth_error_m=err.get('depth_m'),closest_edge=min(edges,key=edges.get) if edges else None,
                       **{k+'_m':edges.get(k) for k in ('low_s','high_s','aisle','back')})
            row['all_verified'] = bool(row['outcome']=='completed' and row['collisions']==0
                and row['parking_collisions']==0 and row['signal_verified'] and row['gate_verified']
                and ordered and p.get('used_lidar_data') and row['park_verified'] and p.get('verified'))
            rows.append(row)
    if not rows or len({r['run_id'] for r in rows}) != len(rows):
        raise ValueError('주행 기록이 없거나 중복되었습니다.')
    keys = dict.fromkeys(k for row in rows for k in row)
    save_csv(target,[{**keys,**r} for r in rows])
    for r in rows:
        print(*(r.get(k) for k in ('case_id','outcome','all_verified','bike_min_gap_m',
              'walker_min_gap_m','park_margin_m','closest_edge','sim_s')))


if __name__=='__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('target',type=Path)
    ap.add_argument('batches',nargs='+',type=Path)
    args = ap.parse_args()
    report(args.batches,args.target)
