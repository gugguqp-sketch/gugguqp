from pathlib import Path
import json
ROOT=Path(__file__).resolve().parents[2]
records=[]
for prefix in ['pedestrian-surprise-20261110-','ped-rear-fast-20261110-']:
 for p in sorted((ROOT/'results').glob(prefix+'*')):
  if not p.is_dir() or not (p/'summary.json').exists():continue
  s=json.loads((p/'summary.json').read_text());failed={}
  for f in p.glob('verified-*.json'):
   v=json.loads(f.read_text());bad={k:x for k,x in v.get('criteria',{}).items() if x is False}
   if bad:failed[f.name]=bad
  records.append(dict(run=p.name,status=s['status'],errors=s['errors'],collisions=s['collisions'],config=s['scenario_config'],W_visibility=s.get('W_visibility'),parking_completed=s.get('parking',{}).get('completed'),failed_checks=failed))
(Path(__file__).parent/'run-ledger.json').write_text(json.dumps(records,ensure_ascii=False,indent=2));print('trials',len(records))
