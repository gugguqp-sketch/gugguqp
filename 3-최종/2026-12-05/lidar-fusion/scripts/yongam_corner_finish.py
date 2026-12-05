"""비어 보이던 외곽 보도 코너의 실제 바닥 검사와 얇은 연석/포장 연결 표시.

이미 존재하는 보도를 장식하며 차도/충돌 형상이나 차량을 변경하지 않는다.
"""
import argparse
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET
import carla
from yongam_scene_height import surface


def run(out):
    out.mkdir(parents=True,exist_ok=False);c=carla.Client('localhost',2000);c.set_timeout(10);w=c.get_world();m=w.get_map()
    if w.get_settings().synchronous_mode or any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in w.get_actors()):raise RuntimeError('실행 중 시험 존재')
    report=dict(scope='외곽 코너 실제 보도 바닥 확인·얇은 연석/줄눈 시각 연결',rays=[],lines=0)
    for x,y in [(-5.,62.),(-6.,64.),(-8.,65.),(5.,62.),(6.,64.),(8.,65.)]:
        wp=m.get_waypoint(carla.Location(x=x,y=y,z=0),False,carla.LaneType.Sidewalk)
        hits=w.cast_ray(carla.Location(x=x,y=y,z=3),carla.Location(x=x,y=y,z=-3))
        values=[dict(z=p.location.z,label=str(p.label)) for p in hits]
        okay=wp is not None and any(abs(p.location.z-(surface(m,x,y)+.1524))<.04 for p in hits)
        report['rays'].append(dict(x=x,y=y,sidewalk_in_map=wp is not None,hits=values,raised_surface_confirmed=okay))
    if not all(r['raised_surface_confirmed'] for r in report['rays']):
        (out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));raise RuntimeError('코너 실제 보도 바닥 미확인. 시각 도색으로 해결 처리하지 않음')
    def line(a,b,z,width,color):
        aa=carla.Location(x=a[0],y=a[1],z=surface(m,*a)+z);bb=carla.Location(x=b[0],y=b[1],z=surface(m,*b)+z)
        w.debug.draw_line(aa,bb,width,carla.Color(*color),0,True);report['lines']+=1
    root=ET.fromstring(m.to_opendrive())
    for road in root.findall('road'):
        if int(road.get('junction')) not in (910,920,930,940):continue
        for lane in road.findall('.//lane'):
            if lane.get('type')!='sidewalk':continue
            rid,lid=int(road.get('id')),int(lane.get('id'));length=float(road.get('length'));previous=None
            for i in range(math.ceil(length/.3)+1):
                wp=m.get_waypoint_xodr(rid,lid,min(length-1e-5,i*.3+1e-5))
                if wp is None:continue
                a=math.radians(wp.transform.rotation.yaw);p=wp.transform.location
                # 연결로 sidewalk는 음수 차로: 오른쪽에 보도가 있으며 왼쪽 가장자리가 연석.
                edge=(p.x+math.sin(a)*wp.lane_width/2,p.y-math.cos(a)*wp.lane_width/2)
                if previous:
                    line(previous,edge,.075,.035,(0,0,0));line(previous,edge,.158,.018,(0,0,0))
                previous=edge
    # 사용자 사진의 남쪽 T 양쪽 코너. 지도에서 보도인 부분만 줄눈을 이어 채운다.
    def walk(x,y):return m.get_waypoint(carla.Location(x=x,y=y,z=0),False,carla.LaneType.Sidewalk) is not None and m.get_waypoint(carla.Location(x=x,y=y,z=0),False,carla.LaneType.Driving) is None
    for side in (-1,1):
        for axis in ('x','y'):
            for k in range(13):
                fixed=3.+k*.75 if axis=='x' else 58.+k*.75;start=None;last=None
                for i in range(67):
                    u=58.+i*.15 if axis=='x' else 3.+i*.15
                    p=(side*fixed,u) if axis=='x' else (side*u,fixed)
                    if walk(*p):
                        if start is None:start=p
                        last=p
                    elif start is not None:
                        if start!=last:line(start,last,.168,.003,(0,0,0))
                        start=None
                if start is not None and start!=last:line(start,last,.168,.003,(0,0,0))
    first=time.monotonic();frames=[]
    for _ in range(30):frames.append(w.wait_for_tick(5).frame)
    report['idle_server_fps_sample']=len(frames)/(time.monotonic()-first)
    report['status']='실제 코너 보도 확인·시각 연결 완료';report['limitations']='짧은 대기 화면 FPS 표본. 주행 중 성능/개선율을 측정한 것이 아님.'
    (out/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n');print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);run(p.parse_args().output)
