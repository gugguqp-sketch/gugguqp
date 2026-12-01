"""보도 확장 맵을 보존하고 북서 직선 내리막과 연결 높이를 별도 생성한다."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]


def profile(road,entries):
    e=road.find('elevationProfile');e.clear()
    for s,a,b,c,d in entries:
        ET.SubElement(e,'elevation',{k:format(v,'.12g') for k,v in zip(('s','a','b','c','d'),(s,a,b,c,d))})


def height(road,s):
    entries=road.findall('./elevationProfile/elevation')
    e=max((e for e in entries if float(e.get('s'))<=s+1e-9),key=lambda e:float(e.get('s')))
    ds=s-float(e.get('s'));a,b,c,d=(float(e.get(k)) for k in 'abcd')
    return a+b*ds+c*ds*ds+d*ds**3,b+2*c*ds+3*d*ds*ds


def generate(source,drop=1.):
    if not 0<drop<=3.:raise ValueError('검증용 높이차는0~3m 범위')
    root=copy.deepcopy(source);roads={int(r.get('id')):r for r in root.findall('road')}
    r=roads[8];last=r.findall('./planView/geometry')[-1]
    if last[0].tag!='line':raise RuntimeError('서쪽 직선 형상 변경 확인 필요')
    lo=float(last.get('s'))+5;hi=float(r.get('length'))-5;L=hi-lo
    profile(r,[(0.,-drop,0.,0.,0.),(lo,-drop,0.,3*drop/L**2,-2*drop/L**3),(hi,0.,0.,0.,0.)])
    # 사용자가 승인한 시연 밖 연결 경사. 각 교차로는 수평으로 접속한다.
    for rid in (3,7):
        r=roads[rid];length=float(r.get('length'))
        profile(r,[(0.,0.,0.,-3*drop/length**2,2*drop/length**3)])
    for r in roads.values():
        if int(r.get('junction'))==940:profile(r,[(0.,-drop,0.,0.,0.)])
    continuity=[]
    for r in roads.values():
        if int(r.get('junction'))<0:continue
        for endpoint,tag in [(0.,'predecessor'),(float(r.get('length')),'successor')]:
            link=r.find('./link/'+tag);target=roads[int(link.get('elementId'))]
            target_s=0. if link.get('contactPoint')=='start' else float(target.get('length'))
            a,da=height(r,endpoint);b,db=height(target,target_s)
            if abs(a-b)>1e-7 or abs(da)>1e-7 or abs(db)>1e-7:raise RuntimeError('연결로 높이/기울기 불연속')
            continuity.append(dict(connector=int(r.get('id')),endpoint=tag,height_m=a))
    # 높이 외 차도/보도/횡단보도/평면 형상과 연결을 보존한다.
    for a,b in zip(source.findall('road'),root.findall('road')):
        for tag in ('planView','lanes','link','objects'):
            aa,bb=a.find(tag),b.find(tag)
            if (None if aa is None else ET.tostring(aa))!=(None if bb is None else ET.tostring(bb)):raise RuntimeError('높이 외 변경 검출')
    return root,dict(drop_m=drop,downhill_road=8,travel_lane=1,downhill_s_low=lo,downhill_s_high=hi,
        downhill_length_m=L,peak_grade_percent=100*1.5*drop/L,diagonal_height_m=-drop,
        other_sloped_roads=[3,7],junction_940_height_m=-drop,checked_connector_endpoints=len(continuity),
        horizontal_geometry_and_lanes_preserved=True,physical_drive_verified=False)


def run(dest,drop=1.):
    source=ROOT/'maps/yongam-sidewalk-v1/yongam_map.xodr';raw=source.read_bytes();new,report=generate(ET.fromstring(raw),drop)
    dest.mkdir(parents=True,exist_ok=False)
    data=b'<?xml version="1.0" encoding="UTF-8"?>\n'+ET.tostring(new,encoding='utf-8')+b'\n'
    (dest/'yongam_map.xodr').write_bytes(data)
    report.update(source_sha256=hashlib.sha256(raw).hexdigest(),sha256=hashlib.sha256(data).hexdigest())
    (dest/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,default=ROOT/'maps/yongam-downhill-v1');p.add_argument('--drop',type=float,default=1.)
    a=p.parse_args();run(a.output,a.drop)
