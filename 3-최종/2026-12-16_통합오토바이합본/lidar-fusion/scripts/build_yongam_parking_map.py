"""대각선 평지의 전진 갓길 주차 면. 기존 보도를 바깥으로 옮겨 보행 폭을 유지."""
import hashlib
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]


def build(source=None,dest=None,wide=False):
    source=source or ROOT/'maps/yongam-downhill-v1/yongam_map.xodr';root=ET.parse(source).getroot()
    road=root.find("road[@id='8']");left=road.find('./lanes/laneSection/left')
    walk=left.find("lane[@id='2']");walk.set('id','3')
    park=ET.Element('lane',id='2',type='parking',level='false');ET.SubElement(park,'link')
    entries=[(0,0,0,0,0),(45,0,0,.09,-.006),(55,3,0,0,0),(85,3,0,-.09,.006),(95,0,0,0,0)]
    for s,a,b,c,d in entries:ET.SubElement(park,'width',{k:str(v) for k,v in zip(('sOffset','a','b','c','d'),(s,a,b,c,d))})
    ET.SubElement(park,'roadMark',sOffset='0',type='none',weight='standard',color='standard',width='0.12',laneChange='none')
    left.insert(list(left).index(walk),park)
    for r in root.findall('road'):
        for end,lane_end in [('predecessor','predecessor'),('successor','successor')]:
            link=r.find('./link/'+end)
            if link is not None and link.get('elementType')=='road' and link.get('elementId')=='8':
                for lane in r.findall('.//lane'):
                    ll=lane.find('./link/'+lane_end)
                    if ll is not None and ll.get('id')=='2':ll.set('id','3')
    if wide:
        for rid in (5,8):
            for ln in root.find("road[@id='%s']"%rid).findall('.//lane'):
                if ln.get('type')=='sidewalk':ln.find('width').set('a','4.0')
        for r in root.findall('road'):
            if int(r.get('junction'))<0:continue
            for ln in r.findall('.//lane'):
                if ln.get('type')!='sidewalk':continue
                widths=[]
                for tag in ('predecessor','successor'):
                    target=r.find('./link/'+tag);lid=ln.find('./link/'+tag)
                    leg=root.find("road[@id='%s']"%target.get('elementId'))
                    targetlane=leg.find(".//lane[@id='%s']"%lid.get('id'))
                    widths.append(float(targetlane.find('width').get('a')))
                length=float(r.get('length'));delta=widths[1]-widths[0];w=ln.find('width')
                w.set('a',str(widths[0]));w.set('b','0');w.set('c',str(3*delta/length**2));w.set('d',str(-2*delta/length**3))
    dest=dest or ROOT/'maps/yongam-parking-v1';dest.mkdir(exist_ok=False)
    raw=b'<?xml version="1.0" encoding="UTF-8"?>\n'+ET.tostring(root,encoding='utf-8')+b'\n';(dest/'yongam_map.xodr').write_bytes(raw)
    report=dict(source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),sha256=hashlib.sha256(raw).hexdigest(),
        road=8,lane=2,type='parking',full_width_m=3.,full_width_s=[55,85],taper_s=[45,55,85,95],sidewalk_width_preserved=True,
        style='전진 갓길 진입·정차. 후진 평행주차 아님',physical_surface_verified=False)
    (dest/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n');print(json.dumps(report,ensure_ascii=False))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',type=Path);p.add_argument('--output',type=Path);p.add_argument('--wide',action='store_true');a=p.parse_args();build(a.source,a.output,a.wide)
