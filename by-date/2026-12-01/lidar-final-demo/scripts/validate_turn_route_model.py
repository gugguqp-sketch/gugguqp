"""선정 경로를 저속 자전거 운동 모델로 검사. 실제 CARLA 물리시험 아님."""
import argparse
import json
import math
from pathlib import Path

import carla
from turn_route_follower import RouteFollower
from search_turn_encounter_layout import contained
from check_turn_encounter_geometry import footprint
from t_junction_fixture import polygon_distance


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('result_directory',type=Path)
    args=parser.parse_args()
    out=args.result_directory
    plan=json.loads((out/'search.json').read_text())
    if plan['selected'] is None: raise RuntimeError('선정된 경로 없음')
    root=Path(__file__).resolve().parents[1]
    m=carla.Map('Town03',(root/'carla-0.9.15/CarlaUE4/Content/Carla/Maps/OpenDrive/Town03.xodr').read_text())
    parked=footprint(plan['selected']['parameters']['parked'])
    report={'scope':'속도0.6m/s·dt0.02초 운동 모델; 실제 물리/제동 시험 아님','routes':{}}
    for who in ['A','B']:
        points=plan['selected'][who+'_path']
        follower=RouteFollower(points)
        yaw=math.radians(points[0]['yaw'])
        rx=points[0]['x']+follower.rear_x*math.cos(yaw)
        ry=points[0]['y']+follower.rear_x*math.sin(yaw)
        stats=dict(max_rear_path_error_m=0.,min_parked_gap_m=1e9,
                   expanded_body_lane_query_failures=0,checked_poses=0,max_abs_steer=0.)
        trajectory=[]
        for step in range(8000):
            x=rx-follower.rear_x*math.cos(yaw)
            y=ry-follower.rear_x*math.sin(yaw)
            steer,info=follower.update(x,y,yaw,step*.02)
            stats['max_rear_path_error_m']=max(stats['max_rear_path_error_m'],info['rear_path_error_m'])
            stats['max_abs_steer']=max(stats['max_abs_steer'],abs(steer))
            p=dict(x=x,y=y,yaw=math.degrees(yaw))
            stats['min_parked_gap_m']=min(stats['min_parked_gap_m'],polygon_distance(footprint(p),parked))
            # 약6cm 이동마다 확장 차체 내부까지 검사한다.
            if step%5==0:
                stats['checked_poses']+=1
                if not contained(m,p,dense=True): stats['expanded_body_lane_query_failures']+=1
                trajectory.append(dict(p,simulation_s=step*.02))
            if info['remaining_m']<=.1:
                stats['endpoint_reached']=True
                break
            rx+=.012*math.cos(yaw)
            ry+=.012*math.sin(yaw)
            yaw+=.012/follower.wheelbase*math.tan(steer*follower.max_angle)
        else: stats['endpoint_reached']=False
        stats['geometry_model_pass']=stats['endpoint_reached'] and stats['expanded_body_lane_query_failures']==0 and stats['min_parked_gap_m']>=.3 and stats['max_rear_path_error_m']<=.25
        report['routes'][who]=stats
        with (out/(who+'-model-trajectory.json')).open('x') as f:json.dump(trajectory,f,ensure_ascii=False,indent=2)
    with (out/'model-validation.json').open('x') as f:json.dump(report,f,ensure_ascii=False,indent=2)
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
