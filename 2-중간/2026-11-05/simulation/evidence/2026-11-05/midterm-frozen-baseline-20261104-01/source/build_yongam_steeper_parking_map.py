"""parking-v2의 평면 형상·주차면을 보존하고 높이차만3m로 늘린다."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from build_yongam_downhill_map import generate


def build():
    root=Path(__file__).resolve().parents[1];source=root/'maps/yongam-parking-v2/yongam_map.xodr';dest=root/'maps/yongam-parking-v3'
    if dest.exists():raise RuntimeError('기존 맵 덮어쓰기 금지')
    new,report=generate(ET.parse(source).getroot(),3.)
    data=b'<?xml version="1.0" encoding="UTF-8"?>\n'+ET.tostring(new,encoding='utf-8')+b'\n';dest.mkdir()
    (dest/'yongam_map.xodr').write_bytes(data);report.update(source=str(source.relative_to(root)),sha256=hashlib.sha256(data).hexdigest())
    (dest/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':build()
