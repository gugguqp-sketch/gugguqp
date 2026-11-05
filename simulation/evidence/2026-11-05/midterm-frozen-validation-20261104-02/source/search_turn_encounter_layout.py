"""지도 기반 회전 경로·정차 위치의 제한된 기하 탐색. 서버에 연결하지 않는다."""
import hashlib
import json
import math
import tempfile
from pathlib import Path

import carla
from check_turn_encounter_geometry import footprint, pose, rectangle
from t_junction_fixture import polygon_distance

ROOT = Path(__file__).resolve().parents[1]


def smooth(t):
    t = max(0., min(1., t))
    return 10*t**3-15*t**4+6*t**5


def shifted(base, begin, end, amplitude, return_x, return_length):
    result = []
    for p in base:
        shift = -amplitude*smooth((p['arc']-begin)/(end-begin))
        if p['arc'] >= 40:
            shift *= 1-smooth((p['x']-return_x)/return_length)
        yaw = math.radians(p['yaw'])
        result.append(dict(x=p['x']-shift*math.sin(yaw),
                           y=p['y']+shift*math.cos(yaw)))
    for i,p in enumerate(result):
        a,b = result[max(0,i-1)],result[min(len(result)-1,i+1)]
        p['yaw'] = math.degrees(math.atan2(b['y']-a['y'],b['x']-a['x']))
    return result


def contained(m, p, margin=.3, dense=False):
    corners = rectangle(p['x'],p['y'],p['yaw'],2.395889759+margin,1.081725+margin)
    points = list(corners)
    if dense:
        a,b,c,d = corners
        points = [(a[0]+u*(b[0]-a[0])+v*(d[0]-a[0]),
                   a[1]+u*(b[1]-a[1])+v*(d[1]-a[1]))
                  for u in [i/10 for i in range(11)] for v in [i/6 for i in range(7)]]
    return all(m.get_waypoint(carla.Location(x=x,y=y,z=0),project_to_road=False,
                             lane_type=carla.LaneType.Driving) is not None for x,y in points)


def main():
    out = Path(tempfile.mkdtemp(prefix='turn-layout-search-',dir=ROOT/'results'))
    source = ROOT/'carla-0.9.15/CarlaUE4/Content/Carla/Maps/OpenDrive/Town03.xodr'
    m = carla.Map('Town03',source.read_text())
    old = json.loads((ROOT/'results/turn-geometry-sz8fo8ne/geometry.json').read_text())
    base = old['routes']['A']['points'][:161]
    end = m.get_waypoint_xodr(1059,-1,29.977293851992117)
    # 다음 교차로를 임의로 선택하지 않고 현 직선 도로 안에서 끝낸다.
    for i in range(1,93):
        ways = end.next(i*.25)
        if len(ways)!=1 or ways[0].is_junction:
            raise RuntimeError('직선 연장 중 분기/교차로 발생')
        base.append(pose(ways[0]))
    for i,p in enumerate(base): p['arc'] = i*.25
    bpath = old['routes']['B']['points']
    candidates = []
    selected = None
    # 저속 시험 준비용 제한된 탐색. 조향 추종이나 전역 최적화가 아니다.
    for parked_x in [188.,190.,192.,194.]:
        w = m.get_waypoint(carla.Location(x=parked_x,y=62.3))
        parked = pose(w)
        if w.road_id!=47 or w.lane_id!=1: continue
        parkpoly = footprint(parked)
        for begin,end_arc in [(12,34),(16,36),(20,38),(24,40),(20,42),(24,44),
                              (16,40),(12,40),(8,36),(0,28),(4,30),(8,32),(10,34),(0,34)]:
            for amplitude in [3.3,3.5]:
                for length in [14.,16.,18.]:
                    return_x = parked_x+3.5
                    if return_x+length>208.5: continue
                    points = shifted(base,begin,end_arc,amplitude,return_x,length)
                    gap = min(polygon_distance(footprint(p),parkpoly) for p in points)
                    if gap<.3: continue
                    bad = sum(not contained(m,p) for p in points)
                    item = dict(parked=parked,begin=begin,end_arc=end_arc,amplitude=amplitude,
                                return_x=return_x,return_length=length,min_parked_gap_m=gap,
                                road_query_failures=bad)
                    candidates.append(item)
                    if bad==0 and all(contained(m,p,dense=True) for p in points):
                        selected = dict(parameters=item,A_path=points,B_path=bpath)
                        break
                if selected: break
            if selected: break
        if selected: break
    candidates.sort(key=lambda v:(v['road_query_failures'],-v['min_parked_gap_m']))
    report = dict(status='기하 후보 확보' if selected else '후보 미달',
                  map_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                  checked_candidates=candidates,selected=selected,
                  scope='정적 지도 표본 검사; 실제 주행·관측·협의 미검증',
                  road_test='차체에0.3m 확장한 사각형의 주행 차로 포함 조회; 최종 후보77점 격자',
                  limitations=['표본 사이 연속 공간 보장 아님','지도 차로 포함이 실제 연석 여유 실측은 아님'])
    if selected:
        waits = {}
        for who,coordinates in [('A',[(170.67,y) for y in [82.,84.,86.,88.]]),
                                 ('B',[(x,58.8) for x in [200.,203.,206.,208.]])]:
            for x,y in coordinates:
                waiting = pose(m.get_waypoint(carla.Location(x=x,y=y)))
                otherpath = selected['B_path' if who=='A' else 'A_path']
                gap = min(polygon_distance(footprint(p),footprint(waiting)) for p in otherpath)
                waits[f'{who}_{x}_{y}'] = dict(pose=waiting,min_other_path_gap_m=gap,
                                              other_may_pass_geometry=gap>=.3)
        report['waiting_candidates'] = waits
    with (out/'search.json').open('x') as f: json.dump(report,f,ensure_ascii=False,indent=2)
    (out/'executed_search.py').write_bytes(Path(__file__).read_bytes())
    print('결과:',out)
    print(report['status'], '장애물 간격 통과 후보',len(candidates))
    print(json.dumps(candidates[:3],ensure_ascii=False))
    if selected: print(json.dumps(report['waiting_candidates'],ensure_ascii=False))


if __name__=='__main__':
    main()
