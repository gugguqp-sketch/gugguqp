"""기존 지형/연결 유지: T자 차로별 신호와 횡단보도 메타데이터만 추가한다."""
from pathlib import Path
import copy
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
CROSSWALKS=[dict(road=4,s=102.7,width=3.,span=13.2),dict(road=8,s=159.8,width=3.,span=6.6),dict(road=5,s=4.5,width=3.,span=6.6)]


def build(right_signal=False):
    root=ET.fromstring((ROOT/'maps/yongam-parking-v3/yongam_signal_map.xodr').read_text())
    road4=root.find("road[@id='4']");left=road4.find("./signals/signal[@id='91001']")
    left.set('name','T910_LEFT_ONLY');left.find('validity').set('fromLane','-1')
    if right_signal:
        right=copy.deepcopy(left);right.set('id','91004');right.set('name','T910_RIGHT_ONLY');right.set('s','99.0');right.set('t','-10.8')
        right.find('validity').set('fromLane','-2');right.find('validity').set('toLane','-2');road4.find('signals').append(right)
    for i,spec in enumerate(CROSSWALKS,1):
        r=root.find(f"road[@id='{spec['road']}']");objects=r.find('objects')
        if objects is None:objects=ET.SubElement(r,'objects')
        ET.SubElement(objects,'object',dict(type='crosswalk',name='T910_crosswalk',id=str(91010+i),s=str(spec['s']),t='0',zOffset='0',validLength='0',orientation='none',length=str(spec['span']),width=str(spec['width']),height='0',hdg='1.57079632679',pitch='0',roll='0'))
    ET.indent(root,space='  ')
    dest=ROOT/('maps/yongam-parking-v3/yongam_t_lanes_map.xodr' if right_signal else 'maps/yongam-parking-v3/yongam_t_leftonly_map.xodr');dest.write_text(ET.tostring(root,encoding='unicode')+'\n');print(dest)

if __name__=='__main__':build()
