"""검증 기록 복사: keep_runs.py 접두어 결과폴더... → 검증/회차별/접두어_SpaceX초 (개인 경로는 <경로>/로 바꿈)"""
import json, re, shutil, sys
from pathlib import Path
ROOT = Path('<경로>/gugguqp/3-최종/2026-12-15_오토바이늦은출발')
prefix = sys.argv[1]
for name in sys.argv[2:]:
    src = ROOT / 'lidar-fusion/results' / name
    s = json.loads((src / 'summary.json').read_text())
    space = s.get('enter_s')
    label = f"Space{space:.2f}초".replace('.00초', '초') if space is not None else 'Space없음'
    if src.name.startswith('demo-cross-truck-parking'):
        label = '주차_' + label
    dst = ROOT / '검증/회차별' / f'{prefix}_{label}'
    dst.mkdir(parents=True, exist_ok=True)
    for f in ('summary.json', 'reaction-timeline.json', 'frame_times.csv', 'truck_motion.csv', 'manual_input.csv'):
        if (src / f).exists():
            text = (src / f).read_text()
            text = re.sub(r'<경로>/\s"]+/', '<경로>/', text)
            (dst / f).write_text(text)
    print(dst.name, sorted(p.name for p in dst.iterdir()))
