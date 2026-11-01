"""차로 가운데서 추종한 뒤 반대 차로로 추월하는 시험 M 경로."""
import math
from yongam_motorcycle import smooth


def approach(route):
    for p in route:
        if p['y']>=-13.6:p['x']=1.65
    return route


def overtake(start_y,start_x,length=4.5,rear_x=-.695,start_yaw=-90.,return_start_y=-17.,return_end_y=-32.):
    """뒤 차축의 매끄러운 경로에서 차체 중심을 구한다. 제어기의 추종 기준과 일치."""
    if length<=0 or rear_x>=0:raise ValueError('오토바이 경로/뒤 차축 입력 오류')
    heading=math.radians(start_yaw);ry=start_y+rear_x*math.sin(heading);rx=start_x+rear_x*math.cos(heading);result=[]
    for i in range(int((ry+45.)/.25)+1):
        y=ry-i*.25
        if y>=return_start_y:
            t=max(0.,min(1.,(ry-y)/length));x=rx+(-1.65-rx)*smooth(t)
            dx=(-1.65-rx)*30*t*t*(1-t)*(1-t)/length
        else:
            span=return_start_y-return_end_y
            if span<=0:raise ValueError('정상 차로 복귀 구간 오류')
            t=max(0.,min(1.,(return_start_y-y)/span));x=-1.65+3.3*smooth(t);dx=3.3*30*t*t*(1-t)*(1-t)/span
        yaw=math.atan2(-1.,dx)
        result.append(dict(x=x-rear_x*math.cos(yaw),y=y-rear_x*math.sin(yaw),z=0.,yaw=math.degrees(yaw),pitch=0.,roll=0.,road_id=0,lane_id=0,s=i*.25,lane_width=3.3))
    return result
