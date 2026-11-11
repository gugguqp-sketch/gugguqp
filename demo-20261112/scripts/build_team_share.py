"""허용한 프로젝트 파일만 복사하고 해시/ZIP을 생성. 본체·가상환경·키 제외."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import zipfile

ROOT=Path(__file__).resolve().parents[1]
FOLDERS=('scripts','configs','maps','docs','evidence','ui')
FILES=('.gitattributes','.gitignore','AGENTS.md','README.md','CHANGELOG.md','requirements.txt','run_demo.sh','START_HERE_2026-11-01.md','START_HERE_2026-11-02.md')


def build(out,date='2026-11-02',email=False):
    if not out.resolve().is_relative_to(ROOT):raise ValueError('출력은 프로젝트 안으로 지정하세요.')
    out.mkdir(parents=True,exist_ok=False);stage=out/'autonomous-driving-sim';stage.mkdir()
    candidates=[ROOT/p for p in FILES]
    if email:candidates.extend([ROOT/('START_HERE_'+date+'.md'),ROOT/'run_email_demo.sh',ROOT/'EMAIL_BODY_2026-11-04.txt'])
    for name in FOLDERS:
        folder=ROOT/name
        if email and name=='evidence':folder=folder/date
        candidates.extend(p for p in folder.rglob('*') if p.is_file() and '__pycache__' not in p.parts and p.suffix not in ('.pyc','.pyo'))
    entries=[]
    patterns=[rb'-----BEGIN (?:OPENSSH|RSA|EC|DSA) PRIVATE KEY-----',rb'gh[pousr]_[A-Za-z0-9]{30,}',rb'github_pat_[A-Za-z0-9_]{30,}',rb'AKIA[0-9A-Z]{16}']
    for p in sorted(set(candidates)):
        if p.is_symlink():raise ValueError('심볼릭 링크 제외: '+str(p))
        rel=p.relative_to(ROOT);data=p.read_bytes()
        if any(re.search(pattern,data) for pattern in patterns):raise ValueError('인증정보 의심 파일은 확인 전 공유하지 않음: '+str(rel))
        if len(data)>25*1024*1024:raise ValueError('브라우저 업로드 크기 초과: '+str(rel))
        dest=stage/rel;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dest)
        entries.append(dict(path=rel.as_posix(),bytes=len(data),sha256=hashlib.sha256(data).hexdigest()))
    manifest=dict(date=date,tested_python='3.10.12',tested_carla='0.9.15',files=entries,
        excluded=['carla-0.9.15','downloads','.venv-carla','results','deliverables','.git','SSH 인증정보'],
        evidence=('11월3일 v18 실제15 완주/충돌0, 우회전 전 잠깐 제동으로 무정차 기준 실패. v19 모니터 통합 실제 주행 미검증. 팀원 PC 미검증.' if email else '11월2일 최신 신호/관측순서/주차 전체 기록과 배경 검사, 이전 공유 사본 보존. 최신 설정의 비출현 비교 및 팀원 PC 실제 실행은 미검증.'))
    (stage/'PACKAGE_MANIFEST.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
    archive=out/('carla-team-'+date+'.zip')
    with zipfile.ZipFile(archive,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as z:
        for p in sorted(stage.rglob('*')):
            if p.is_file():z.write(p,p.relative_to(out).as_posix())
    with zipfile.ZipFile(archive) as z:
        if z.testzip() is not None:raise RuntimeError('ZIP CRC 검사 실패')
    shutil.copy2(ROOT/('START_HERE_'+date+'.md'),out/('START_HERE_'+date+'.md'))
    report=dict(files=len(entries)+1,uncompressed_bytes=sum(e['bytes'] for e in entries),zip_bytes=archive.stat().st_size,
        zip_sha256=hashlib.sha256(archive.read_bytes()).hexdigest(),browser_upload_under_25MiB=archive.stat().st_size<25*1024*1024,stage=str(stage),zip_crc_passed=True)
    (out/'PACKAGE_VERIFICATION.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n');print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--date',default='2026-11-02');p.add_argument('--email',action='store_true');args=p.parse_args();build(args.output,args.date,args.email)
