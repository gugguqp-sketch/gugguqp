"""공유 묶음의 파일 SHA256 확인. CARLA/Python 패키지 설치 없이 실행 가능."""
import hashlib
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]


def verify(root=ROOT):
    manifest=json.loads((root/'PACKAGE_MANIFEST.json').read_text());errors=[]
    for entry in manifest['files']:
        p=root/entry['path']
        if p.is_symlink() or not p.resolve().is_relative_to(root.resolve()):errors.append('안전하지 않은 경로: '+entry['path']);continue
        if not p.is_file():errors.append('누락: '+entry['path']);continue
        data=p.read_bytes()
        if len(data)!=entry['bytes'] or hashlib.sha256(data).hexdigest()!=entry['sha256']:errors.append('내용 차이: '+entry['path'])
    result=dict(files=len(manifest['files']),errors=errors,all_checks_passed=not errors)
    print(json.dumps(result,ensure_ascii=False,indent=2));return int(bool(errors))


if __name__=='__main__':raise SystemExit(verify())
