"""팀 공유용 압축 기록을 기존 시연 결과와 겹치지 않게 준비한다."""
import gzip
import json
from pathlib import Path
import shutil
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def restore(evidence, results):
    results.mkdir(parents=True,exist_ok=True)
    for source in sorted((evidence/'구간재생').glob('demo-cross-truck-parking-*')):
        name = source.name
        dst = results/name
        if not dst.exists():
            with tempfile.TemporaryDirectory(dir=results) as tmp:
                work = Path(tmp)/name
                work.mkdir()
                for file in ('monitor-history.json','telemetry.jsonl'):
                    with gzip.open(source/(file+'.gz'),'rb') as src, (work/file).open('wb') as out:
                        shutil.copyfileobj(src,out)
                history = json.loads((work/'monitor-history.json').read_text())
                if history['latest']['run_id'] != name:
                    raise ValueError('회차 이름 불일치')
                with (work/'telemetry.jsonl').open() as f:
                    if json.loads(next(f))['run_id'] != name:
                        raise ValueError('시계열 이름 불일치')
                work.rename(dst)
        print('http://127.0.0.1:8778/demo?run='+name)


if __name__ == '__main__':
    restore(ROOT.parent/'검증', ROOT/'results')
