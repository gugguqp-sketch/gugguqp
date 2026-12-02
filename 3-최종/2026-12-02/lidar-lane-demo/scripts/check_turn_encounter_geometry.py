"""설치된 OpenDRIVE의 회전 경로와 차체 간격 검사. 서버 접속·주행 없음."""
import json
import math
import tempfile
from pathlib import Path
import xml.etree.ElementTree as ET

import carla
from t_junction_fixture import polygon_distance

ROOT = Path(__file__).resolve().parents[1]


def rectangle(x, y, yaw, ex=2.395889759, ey=1.081725):
    a = math.radians(yaw)
    # 기존 실측 Tesla bounding-box 중심의 차량 원점 오프셋 반영.
    return [(x+(u+.02921875)*math.cos(a)-(v-.000003289)*math.sin(a),
             y+(u+.02921875)*math.sin(a)+(v-.000003289)*math.cos(a))
            for u,v in [(-ex,-ey),(ex,-ey),(ex,ey),(-ex,ey)]]


def pose(w):
    t=w.transform
    return {'x':t.location.x,'y':t.location.y,'yaw':t.rotation.yaw,
            'road_id':w.road_id,'lane_id':w.lane_id}


def footprint(p):
    return rectangle(p['x'],p['y'],p['yaw'])


def main():
    path=ROOT/'carla-0.9.15/CarlaUE4/Content/Carla/Maps/OpenDrive/Town03.xodr'
    text=path.read_text()
    m=carla.Map('Town03',text)
    lengths={int(r.attrib['id']):float(r.attrib['length']) for r in ET.fromstring(text).findall('road')}
    out=Path(tempfile.mkdtemp(prefix='turn-geometry-',dir=ROOT/'results'))
    preview=json.loads((ROOT/'results/turn-encounter-layout-kpgti1k9/summary.json').read_text())
    parked=preview['placements']['PARKED']['pose']
    waiting={k:preview['placements'][k]['pose'] for k in ['A','B']}
    results={}
    for who,road in [('A',1059),('B',1066)]:
        length=lengths[road]
        internal=[]
        for i in range(math.ceil(length/.25)+1):
            s=min(length-.01,.01+i*.25)
            w=m.get_waypoint_xodr(road,-1,s)
            if w is None: raise RuntimeError('회전 경로 지점 누락')
            internal.append(w)
        # 이 두 연결 도로는 lane -1, 증가하는 s 방향으로 주행.
        def branch(w,method,distance):
            values=getattr(w,method)(distance)
            if len(values)!=1: raise RuntimeError('분기 경로 모호: 임의 선택하지 않음')
            return values[0]
        prefix=[branch(internal[0],'previous',i*.25) for i in range(40,0,-1)]
        suffix=[branch(internal[-1],'next',i*.25) for i in range(1,81)]
        points=[pose(w) for w in prefix+internal+suffix]
        other='B' if who=='A' else 'A'
        gaps=[polygon_distance(footprint(p),footprint(parked)) for p in points]
        wait_gaps=[polygon_distance(footprint(p),footprint(waiting[other])) for p in points]
        bad=[dict(index=i,pose=p,gap_m=g) for i,(p,g) in enumerate(zip(points,gaps)) if g<.3]
        results[who]={'connection_road':road,'points':points,
                      'min_parked_gap_m':min(gaps),'min_other_waiting_gap_m':min(wait_gaps),
                      'parked_clearance_failures':bad,'sample_count':len(points),
                      'geometry_clearance_pass':not bad and min(wait_gaps)>=.3}
    summary={'scope':'지도 기본 차로 회전 경로 표본 검사; 주행 검증 아님',
             'manufacturer_policy':'동일한 규칙을 각 차량에 적용',
             'sample_step_m':.25,'required_gap_m':.3,'bbox_source':'이전 Tesla 실측',
             'waiting_positions':'이전 정지 배치의 시작 위치; 최종 정지 위치 미확정',
             'parked':parked,'routes':results,
             'limitations':['도로 가장자리 차체 여유 미검증','표본 사이 연속 충돌 미검증',
                             '실제 조향·제동·센서 미실행','회피 경로·마주친 후 대기 위치는 미설계']}
    with (out/'geometry.json').open('x') as f:json.dump(summary,f,ensure_ascii=False,indent=2)
    # 실제 지도 좌표 기반 SVG: 서버 화면이나 주행 결과로 표현하지 않는다.
    def xy(p):return ((p['x']-150)*10+30,(p['y']-50)*10+30)
    shapes=['<svg xmlns="http://www.w3.org/2000/svg" width="820" height="600" viewBox="0 0 820 600">',
            '<rect width="820" height="600" fill="white"/>',
            '<text x="20" y="22" font-size="16">회전 경로 기하 검사 — 주행 결과 아님</text>']
    for who,color in [('A','#1672d4'),('B','#db7000')]:
        pts=' '.join('%0.2f,%0.2f'%xy(p) for p in results[who]['points'])
        shapes.append(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="3"/>')
    for name,p in [('A 대기',waiting['A']),('B 대기',waiting['B']),('정차 차량',parked)]:
        pts=' '.join('%0.2f,%0.2f'%xy({'x':x,'y':y}) for x,y in footprint(p))
        x,y=xy(p)
        shapes.append(f'<polygon points="{pts}" fill="#aaa" stroke="black"/><text x="{x+12}" y="{y-12}" font-size="14">{name}</text>')
    shapes.append('</svg>')
    (out/'geometry.svg').write_text('\n'.join(shapes))
    print('결과:',out)
    for who,r in results.items():
        print(who, json.dumps({k:v for k,v in r.items() if k not in ['points','parked_clearance_failures']},ensure_ascii=False))
    return 0


if __name__=='__main__':
    raise SystemExit(main())
