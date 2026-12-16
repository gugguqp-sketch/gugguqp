"""발표 확인용 소스·설정·지도 묶음을 새 폴더에 보존하고 해시를 검사한다."""
import argparse
import hashlib
import importlib.metadata
import json
from pathlib import Path
import platform
import zipfile

ROOT=Path(__file__).resolve().parents[1]


def freeze(out):
    out=out.resolve()
    if not out.is_relative_to(ROOT/'deliverables'):raise ValueError('deliverables 아래 새 폴더만 허용')
    out.mkdir(parents=True,exist_ok=False)
    paths=[p for folder in ('scripts','configs','maps','ui','docs') for p in (ROOT/folder).rglob('*')
           if p.is_file() and '__pycache__' not in p.parts and p.suffix!='.pyc']
    paths += [ROOT/n for n in ('run_demo.sh','requirements.txt','README.md','AGENTS.md')]
    manifest=dict(purpose='중간발표 확인 후보. 성공 여부는 별도 실제 시험 결과로 확인.',
        python=platform.python_version(),platform=platform.platform(),carla_api=importlib.metadata.version('carla'),
        config='configs/yongam/complete-signal-v20.json',files={})
    with zipfile.ZipFile(out/'source.zip','x',compression=zipfile.ZIP_DEFLATED) as z:
        for p in sorted(paths):
            name=str(p.relative_to(ROOT));data=p.read_bytes();z.writestr(name,data)
            manifest['files'][name]=hashlib.sha256(data).hexdigest()
    (out/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(files=len(paths),bytes=(out/'source.zip').stat().st_size,out=str(out)),ensure_ascii=False))


def verify(out):
    m=json.loads((out/'manifest.json').read_text());changed=[];broken=[]
    with zipfile.ZipFile(out/'source.zip') as z:
        for name,value in m['files'].items():
            if hashlib.sha256(z.read(name)).hexdigest()!=value:broken.append(name)
            if not (ROOT/name).is_file() or hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=value:changed.append(name)
    print(json.dumps(dict(archive_intact=not broken,workspace_matches=not changed,archive_mismatch=broken,changed=changed),ensure_ascii=False,indent=2))
    return int(bool(broken or changed))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path);p.add_argument('--verify',action='store_true');a=p.parse_args()
    if a.verify:raise SystemExit(verify(a.output))
    freeze(a.output)
