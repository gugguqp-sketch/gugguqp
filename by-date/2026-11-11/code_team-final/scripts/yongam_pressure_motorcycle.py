"""차로 가운데서 추종한 뒤 반대 차로로 추월하는 시험 M 경로."""
import math
from yongam_motorcycle import smooth


def approach(route):
    for p in route:
        if p['y']>=-13.6:p['x']=1.65
    return route


def diagonal_shift(distance,length,delta,ramp=2.):
    """양 끝만 곡선으로 잇고 가운데는 일정한 북서 방향으로 직진한다."""
    if not 0<ramp<length/2:raise ValueError('대각선 진입 완화 구간 길이 오류')
    d=max(0.,min(length,distance));slope=delta/(length-ramp)
    if d<ramp:
        t=d/ramp;return slope*ramp*(t**3-.5*t**4),slope*(3*t*t-2*t**3)
    if d<=length-ramp:return slope*(d-ramp/2),slope
    t=(d-(length-ramp))/ramp
    return slope*(length-1.5*ramp)+slope*ramp*(t-t**3+.5*t**4),slope*(1-3*t*t+2*t**3)


def overtake(start_y,start_x,length=4.5,rear_x=-.695,start_yaw=-90.,return_start_y=-17.,return_end_y=-32.,shift_style='smooth',shift_ramp_m=2.,pass_x=-1.65,end_y=-45.,evaluation_end_y=None):
    """뒤 차축의 매끄러운 경로에서 차체 중심을 구한다. 제어기의 추종 기준과 일치."""
    if length<=0 or rear_x>=0:raise ValueError('오토바이 경로/뒤 차축 입력 오류')
    if shift_style not in ('smooth','diagonal'):raise ValueError('오토바이 진입 방식 오류')
    if not end_y<return_end_y<return_start_y:raise ValueError('복귀·직진 종료 지점 순서 오류')
    heading=math.radians(start_yaw);ry=start_y+rear_x*math.sin(heading);rx=start_x+rear_x*math.cos(heading);result=[]
    for i in range(int((ry-(end_y if evaluation_end_y is None else max(end_y,evaluation_end_y)))/.25)+1):
        y=ry-i*.25
        if y>=return_start_y:
            t=max(0.,min(1.,(ry-y)/length));x=rx+(pass_x-rx)*smooth(t)
            dx=(pass_x-rx)*30*t*t*(1-t)*(1-t)/length
            if shift_style=='diagonal':
                offset,dx=diagonal_shift(ry-y,length,pass_x-rx,shift_ramp_m);x=rx+offset
        else:
            span=return_start_y-return_end_y
            if span<=0:raise ValueError('정상 차로 복귀 구간 오류')
            t=max(0.,min(1.,(return_start_y-y)/span));x=pass_x+(1.65-pass_x)*smooth(t);dx=(1.65-pass_x)*30*t*t*(1-t)*(1-t)/span
        yaw=math.atan2(-1.,dx)
        result.append(dict(x=x-rear_x*math.cos(yaw),y=y-rear_x*math.sin(yaw),z=0.,yaw=math.degrees(yaw),pitch=0.,roll=0.,road_id=0,lane_id=0,s=i*.25,lane_width=3.3))
    return result
