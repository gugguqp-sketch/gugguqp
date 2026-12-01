"""원본 도로 형상은 보존하고 서쪽 T910에 CARLA 기본 신호등을 추가한다."""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]


def build():
    source=ROOT/'maps/yongam-parking-v3/yongam_map.xodr'
    root=ET.fromstring(source.read_text())
    # s는 도로 기준선 거리, t는 기준선의 왼쪽 방향 거리다.
    specs=[('91001',4,100.,-8.,'+',0.,-2,-1),
           ('91002',5,6.,5.,'-',math.pi,1,2),
           ('91003',8,158.4,-5.,'+',0.,-1,-1)]
    junction=root.find("junction[@id='910']")
    for index,(sid,rid,s,t,orientation,offset,lo,hi) in enumerate(specs):
        road=root.find(f"road[@id='{rid}']")
        signals=road.find('signals')
        if signals is None:signals=ET.SubElement(road,'signals')
        signal=ET.SubElement(signals,'signal',dict(id=sid,name='T910_'+sid,s=str(s),t=str(t),
            dynamic='yes',orientation=orientation,zOffset='0.15',country='DE',type='1000001',
            subtype='-1',value='-1',height='0.8',width='0.3',hOffset=str(offset)))
        ET.SubElement(signal,'validity',dict(fromLane=str(lo),toLane=str(hi)))
        cid=str(9100+index)
        controller=ET.SubElement(root,'controller',dict(id=cid,name='T910_controller_'+sid,sequence=str(index)))
        ET.SubElement(controller,'control',dict(signalId=sid,type='0'))
        ET.SubElement(junction,'controller',dict(id=cid,type='0',sequence=str(index)))
    ET.indent(root,space='  ')
    dest=source.with_name('yongam_signal_map.xodr')
    dest.write_text(ET.tostring(root,encoding='unicode')+'\n')
    cfg=json.loads((ROOT/'maps/yongam-parking-v3/korean-shops-v14.json').read_text())
    cfg['map_file']=str(dest.relative_to(ROOT));cfg['description']='T910 실제 신호등·서쪽 직선 상가 추가'
    (ROOT/'maps/yongam-parking-v3/korean-shops-signal-v1.json').write_text(json.dumps(cfg,ensure_ascii=False,indent=2)+'\n')
    cfg=json.loads((ROOT/'configs/yongam/complete-v16.json').read_text())
    cfg.update(map_file=str(dest.relative_to(ROOT)),description='기존 위험 대응 후 T910 적색 대기·녹색 우회전·내리막·전진 평행주차',
        t_signal=dict(enabled=True,stop_s=100.,clearance_m=1.,stopped_hold_s=2.,cross_yellow_s=2.,all_red_s=1.))
    (ROOT/'configs/yongam/complete-signal-v1.json').write_text(json.dumps(cfg,ensure_ascii=False,indent=2)+'\n')
    print('T910 신호 맵·배경·시연 설정 생성:',dest)


if __name__=='__main__':build()
