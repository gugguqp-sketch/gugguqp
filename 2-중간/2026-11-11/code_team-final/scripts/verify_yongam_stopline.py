"""횡단보도 전 정지선 앞 대기와 기존 전체 흐름을 실제 차체로 검사."""
import argparse
import contextlib
import csv
import io
import json
from pathlib import Path
from verify_yongam_flow import verify as verify_flow
from yongam_routes import rectangle


def verify(out):
    with contextlib.redirect_stdout(io.StringIO()):verify_flow(out)
    base=json.loads((out/'verified-flow.json').read_text());s=json.loads((out/'summary.json').read_text())
    rows=[r for r in csv.DictReader((out/'vehicles.csv').open()) if r['vehicle']=='A']
    allow=s['entry_guard']['allow_at'];line=s.get('entry_stop_line_y')
    waiting=[r for r in rows if allow is not None and float(r['sim_s'])<=allow]
    stopped=[r for r in waiting if float(r['speed_m_s'])<.1]
    def front(row):return min(p[1] for p in rectangle({k:float(row[k]) for k in ('x','y','yaw')},(2.4,1.082)))
    gaps=[] if line is None else [front(r)-line for r in waiting]
    stop_gap=None if not stopped or line is None else front(stopped[0])-line
    north=list(csv.DictReader((out/'north-prestart.csv').open()))
    # 각 맵의 실제 접근로 횡단보도 가장자리를 사용한다.
    import xml.etree.ElementTree as ET
    from pathlib import Path
    root=Path(__file__).resolve().parents[1]
    xml=ET.fromstring((root/s['scenario_config']['map_file']).read_text())
    road=xml.find("road[@id='1']");geometry=road.find('planView/geometry')
    cw=road.find("objects/object[@type='crosswalk']")
    crosswalk_near_edge_y=-float(geometry.get('y'))+float(cw.get('s'))+float(cw.get('width'))/2
    moved={n:max((float(r['speed_m_s']) for r in north if r['vehicle']==n),default=0.) for n in ('C','B')}
    criteria=dict(previous_full_scenario_passed=base['all_criteria_passed'],
        bumper_never_crosses_stop_line_while_waiting=bool(gaps) and min(gaps)>=.05,
        actual_stop_just_before_line=stop_gap is not None and .05<=stop_gap<=.8,
        whole_body_before_crosswalk=bool(stopped) and all(front(r)>crosswalk_near_edge_y for r in stopped),
        north_vehicles_approach_before_main_segment=bool(north) and all(v>1. for v in moved.values()))
    result=dict(all_criteria_passed=all(criteria.values()),criteria=criteria,
        stop_line_y=line,crosswalk_near_edge_y=crosswalk_near_edge_y,first_stopped_front_gap_m=stop_gap,min_waiting_front_gap_m=min(gaps) if gaps else None,
        north_prestart_peak_m_s=moved,first_seen_at=s['entry_guard'].get('first_seen_at'),stop_at=s['entry_guard'].get('stop_at'))
    (out/'verified-stopline.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');print(json.dumps(result,ensure_ascii=False,indent=2))
    return int(not result['all_criteria_passed'])


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path);raise SystemExit(verify(p.parse_args().output))
