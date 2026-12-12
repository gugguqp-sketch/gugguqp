"""원본은 보존하고 보도 폭·연결만 넓힌 후보 OpenDRIVE 생성."""
import hashlib
import importlib.util
import json
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]


def normalized(e):
    return None if e is None else (e.tag,tuple(sorted(e.attrib.items())),tuple(normalized(c) for c in e))


def driving_signature(root):
    data=[]
    for road in root.findall('road'):
        lanes=[normalized(l) for l in road.findall('.//lane') if l.get('type') in ('driving','none')]
        data.append((road.get('id'),road.get('length'),normalized(road.find('planView')),normalized(road.find('link')),
                     normalized(road.find('elevationProfile')),tuple(lanes),normalized(road.find('objects'))))
    return data,[normalized(j) for j in root.findall('junction')]


def run():
    source=ROOT/'maps/yongam-v1';dest=ROOT/'maps/yongam-sidewalk-v1';dest.mkdir(exist_ok=False)
    spec=importlib.util.spec_from_file_location('yongam_generator',source/'make_yongam_map.py');g=importlib.util.module_from_spec(spec);spec.loader.exec_module(g)
    for rid in (1,3):g.LEGS[rid]['walk']=4.7
    for rid in (2,4):g.LEGS[rid]['walk']=4.4
    conns=g.build_connections();new=g.build_xodr(conns);old=ET.fromstring((source/'yongam_map.xodr').read_bytes())
    if driving_signature(old)!=driving_signature(new):raise RuntimeError('차량 주행 형상/차로 연결/횡단보도 변경 검출')
    text='<?xml version="1.0" encoding="UTF-8"?>\n'+ET.tostring(new,encoding='unicode')+'\n'
    (dest/'yongam_map.xodr').write_text(text);(dest/'map_info.json').write_text(json.dumps(g.map_info(conns),ensure_ascii=False,indent=2))
    report=dict(original_sha256=hashlib.sha256((source/'yongam_map.xodr').read_bytes()).hexdigest(),
                new_sha256=hashlib.sha256(text.encode()).hexdigest(),driving_geometry_and_junction_links_unchanged=True,
                changes='도로1·3 보도2.5→4.7m, 도로2·4 보도3→4.4m 및 이어지는 보도 폭 곡선 재생성. 차량 경로·건물 좌표 유지.')
    (dest/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));print(json.dumps(report,ensure_ascii=False))


if __name__=='__main__':run()
