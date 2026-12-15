"""여러 날짜의 입력 시험을 합치고 중단된 시도도 별도로 보존한다."""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory

from export_timing_trials import export, save_csv, csv_rows


def merge(batches, target):
    if target.exists():
        raise FileExistsError(target)
    plans, attempts, measured = {}, [], {}
    with TemporaryDirectory(dir=target.parent) as tmp:
        root = Path(tmp)/'report'
        root.mkdir()
        for batch in batches:
            dest = root/batch.name
            export(batch, dest)
            for c in json.loads((dest/'plan.json').read_text()):
                key = c['case_id']
                if plans.setdefault(key, c) != c:
                    raise ValueError(f'{key} 입력 조건이 서로 다릅니다.')
            for line in (dest/'runs.jsonl').read_text().splitlines():
                r = json.loads(line)
                attempts.append(dict(batch=batch.name, **r))
            for row in csv_rows(dest/'trials.csv'):
                key = row['case_id']
                if key in measured:
                    raise ValueError(f'{key} 실측 중복. 별도 회차 번호를 사용하세요.')
                raw = dest/'raw'/key
                inp = csv_rows(raw/'manual_input.csv')
                if len(inp) != int(row['road_frames']):
                    raise ValueError(key)
                # 입력 속도와 실제 이동 속도는 다르므로 첫 진입부터 최대 변위까지 따로 계산한다.
                active = [r for r in inp if float(r['input_y'])>0 and float(r['input_speed_m_s'])>0]
                outbound_s = len(active)/20 if active else None
                peak = max((float(r['walker_y']) for r in inp),default=0)
                first_peak = next(r for r in inp if float(r['walker_y'])==peak)
                peak_s = round(float(first_peak['sim_s'])-float(row['walker_input_s'])+.05,3) if active else None
                avg = round(float(row['walker_max_out_m'])/peak_s,3) if peak_s and peak_s>0 else None
                measured[key] = dict(batch=batch.name, **row, up_command_s=outbound_s,
                                     avg_out_m_s=avg, raw_dir=str(raw.relative_to(root)))
        save_csv(root/'attempts.csv',attempts)
        save_csv(root/'trials.csv',[measured[k] for k in sorted(measured)])
        save_csv(root/'status.csv',[dict(case_id=k,attempts=sum(r['case_id']==k for r in attempts),
            outcome=measured[k]['outcome'] if k in measured else
            'error' if any(r['case_id']==k for r in attempts) else 'not_run') for k in sorted(plans)])
        root.rename(target)
    print(Counter(r['outcome'] for r in measured.values()))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target',type=Path)
    parser.add_argument('batches',nargs='+',type=Path)
    args=parser.parse_args()
    merge(args.batches,args.target)
