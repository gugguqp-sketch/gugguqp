"""중앙 교차로 남북 깊이만 축소. 외곽/T자/주차/동서 도로는 보존한다."""
import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]


def build():
    source=ROOT/'maps/yongam-parking-v3/yongam_t_leftonly_map.xodr'
    old=ET.fromstring(source.read_bytes());new=copy.deepcopy(old)
    spec=importlib.util.spec_from_file_location('compact_generator',ROOT/'maps/yongam-v1/make_yongam_map.py')
    g=importlib.util.module_from_spec(spec);spec.loader.exec_module(g)
    g.Y0=10.6;g.LEGS=g.build_legs()
    for rid in (1,2,3,4):
        lane=old.find(f"road[@id='{rid}']/lanes/laneSection/left/lane[@type='sidewalk']/width")
        g.LEGS[rid]['walk']=float(lane.get('a'))
    generated=g.build_xodr(g.build_connections())
    changed=[]
    for road in generated.findall('road'):
        rid=int(road.get('id'))
        if rid not in (1,3) and road.get('junction')!='900':continue
        prior=new.find(f"road[@id='{rid}']")
        if rid in (1,3):
            # 차로 폭/도색/횡단보도 메타데이터는 유지, 시작점과 길이만 이동.
            prior.set('length',road.get('length'));prior.remove(prior.find('planView'))
            prior.insert(2,copy.deepcopy(road.find('planView')))
        else:
            index=list(new).index(prior);new.remove(prior);new.insert(index,copy.deepcopy(road))
        changed.append(rid)
    header=new.find('header');header.set('name','yongam_compact_center_v1')
    header.append(ET.Element('userData',dict(code='central_depth_m',value='21.2')))
    ET.indent(new,space='  ');dest=ROOT/'maps/yongam-parking-v3/yongam_compact_center_v1.xodr'
    raw=ET.tostring(new,encoding='unicode')+'\n'
    if dest.exists() and dest.read_text()!=raw:raise ValueError('기존 후보 맵은 덮어쓰지 않음')
    dest.write_text(raw)
    report=dict(source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),sha256=hashlib.sha256(raw.encode()).hexdigest(),
        old_central_bounds_m=[-10.3,10.3,-13.6,13.6],new_central_bounds_m=[-10.3,10.3,-10.6,10.6],
        approach_depth_reduction_percent=100*(1-21.2/27.2),changed_roads=changed,
        unchanged='차로폭/동서도로2·4/외곽/T자 신호/주차/기존 건물 좌표',physical_validation='실제 주행 검증 전')
    (dest.with_suffix('.json')).write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(report,ensure_ascii=False))


if __name__=='__main__':build()
