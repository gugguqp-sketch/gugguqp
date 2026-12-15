"""주행 기록에서 회차별 비교표와 입력·제동 시계열을 만든다. 표준 라이브러리만 사용."""
import argparse
import csv
import json
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[1]


def csv_rows(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def save_csv(path, rows):
    if rows:
        with path.open('w', newline='', encoding='utf-8-sig') as f:
            table = csv.DictWriter(f, fieldnames=list(rows[0]))
            table.writeheader()
            table.writerows(rows)


def delta(end, start):
    if end is not None and start is not None:
        return round(end - start, 4)


def summarize(case, folder):
    d = json.loads((folder/'summary.json').read_text())
    w = d['west_walker']
    p = d.get('parking') or {}
    parking = p.get('parking') or {}
    snow = d['snow']
    inputs = csv_rows(folder/'manual_input.csv')
    requests = [float(r['sim_s']) for r in inputs if r['space_requested']=='True']
    walker = next((r for r in inputs if float(r['input_speed_m_s'])>0), None)
    assert len(requests) <= 1
    assert d['outcome'] == case['outcome']
    assert d['simulation_hz'] == 20 and d['motorcycle_pass_seed'] == case['bike_seed']
    assert snow['seed'] == case['snow_seed'] and snow['mode'] == 'hybrid'
    assert not requests or abs(requests[0]*20-case['space_frame']) < .001
    assert bool(walker) == (w['first_input_s'] is not None)
    if walker:
        assert case['walker_x_trigger'] is not None
        assert abs(float(walker['input_speed_m_s'])-(9.6 if case['run'] else 4.6)) < .001
    if not case['space_frame']:
        assert not requests and d['motorcycle_launch_s'] is None
    exposed = [float(r['walker_gap_m']) for r in inputs
               if w['entered_road_s'] is not None and float(r['sim_s']) >= w['entered_road_s']
               and (w['returned_s'] is None or float(r['sim_s']) <= w['returned_s'])]
    sample = dict(case_id=case['case_id'], scope=case['scope'], input_source='scripted_native',
                  outcome=d['outcome'], collisions=len(d['collisions']),
                  sim_s=d.get('total_duration_s', d['duration_s']), road_frames=len(inputs),
                  snow_seed=case['snow_seed'], bike_seed=case['bike_seed'],
                  space_s=requests[0] if requests else None,
                  bike_launch_s=d['motorcycle_launch_s'], bike_peak_kmh=d['motorcycle_peak_kmh'] if requests else None,
                  bike_seen_s=d['motorcycle_observed_after_enter_s'],
                  bike_risk_s=d['motorcycle_risk_after_enter_s'], bike_brake_s=d['motorcycle_brake_s'],
                  bike_seen_to_brake_s=delta(d['motorcycle_brake_s'],d['motorcycle_observed_after_enter_s']),
                  bike_min_gap_m=d['motorcycle_min_gap_after_enter_m'],
                  walker_trigger_x_m=case['walker_x_trigger'],
                  walker_mode=('run' if case['run'] else 'walk') if case['walker_x_trigger'] is not None else 'idle',
                  walker_input_s=w['first_input_s'], walker_enter_s=w['entered_road_s'],
                  walker_first_seen_s=w['first_seen_s'], walker_risk_s=w['risk_s'], walker_brake_s=w['brake_s'],
                  walker_input_to_brake_s=delta(w['brake_s'],w['first_input_s']),
                  walker_return_s=w['returned_s'], ego_resume_s=w['resume_s'],
                  return_to_resume_s=w['restart_after_return_s'], walker_max_out_m=w['max_into_road_m'],
                  walker_min_gap_m=d['minimum_walker_gap_m'], walker_out_min_gap_m=min(exposed, default=None),
                  ego_at_walk_kmh=float(walker['ego_speed_m_s'])*3.6 if walker else None,
                  lane_median_error_m=(d['paint_lanes'].get('center_error') or {}).get('median_m'),
                  snow_points=snow['snow_points'], snow_removed=snow['removed_snow_points'],
                  scene_removed=snow['removed_scene_points'], signal_verified=p.get('market_signal',{}).get('verified'),
                  gate_verified=p.get('gate_opening_verified'), park_verified=parking.get('verified'),
                  park_center_m=parking.get('error',{}).get('center_m'), park_yaw_deg=parking.get('error',{}).get('yaw_deg'),
                  park_margin_m=parking.get('error',{}).get('line_margin_m'), run_id=folder.name)
    return {k: round(v,5) if isinstance(v,float) else v for k,v in sample.items()}


def export(batch, dest):
    plan = json.loads((batch/'plan.json').read_text())
    runs = [json.loads(line) for line in (batch/'runs.jsonl').read_text().splitlines()]
    if [{k:r[k] for k in c} for c,r in zip(plan,runs)] != plan[:len(runs)] or len(runs)>len(plan):
        raise ValueError('실행 목록과 계획 불일치')
    dest.mkdir(parents=True,exist_ok=False)
    for name in ('plan.json','runs.jsonl'):
        shutil.copyfile(batch/name,dest/name)
    rows = []
    for case in runs:
        folder = batch.parent / case['folder']
        if folder.parent != batch.parent or case['case_id'] not in [c['case_id'] for c in plan]:
            raise ValueError('회차 경로 확인')
        if case['outcome'] != 'error':
            rows.append(summarize(case, folder))
        raw = dest/'raw'/case['case_id']
        raw.mkdir(parents=True)
        for name in ('summary.json','manual_input.csv','truck_motion.csv','reaction-timeline.json',
                     'parking/auto/frames.csv','parking/auto/summary.json'):
            if (folder/name).is_file():
                (raw/name).parent.mkdir(parents=True,exist_ok=True)
                shutil.copyfile(folder/name,raw/name)
        (raw/'source.txt').write_text('scripted_native · 자동 재현 입력 · '+folder.name+'\n')
    save_csv(dest/'trials.csv',rows)
    save_csv(dest/'status.csv', [dict(case_id=c['case_id'],scope=c['scope'],
             outcome=next((r['outcome'] for r in runs if r['case_id']==c['case_id']),'not_run')) for c in plan])
    print(len(rows),'회차',sum(r['road_frames'] for r in rows),'도로 구간 프레임')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch',type=Path)
    parser.add_argument('dest',type=Path)
    args = parser.parse_args()
    export(args.batch,args.dest)
