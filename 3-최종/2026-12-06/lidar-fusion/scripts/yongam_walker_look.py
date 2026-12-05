"""무단횡단 어린이가 멈칫할 때 차(A) 쪽으로 몸을 돌려 쳐다보게 하는 계산 (CARLA 없이 계산만).

시험 관리용 보행자 연출이다. A 판단에는 아무것도 전달하지 않는다.
"""
import math


def angle_diff(a,b):
    """a-b 를 −180~180 도로."""
    return (a-b+180.)%360.-180.


def yaw_toward(wx,wy,ax,ay):
    """보행자 (wx,wy) 에서 차 (ax,ay) 를 바라보는 방향(도, CARLA yaw 기준)."""
    return math.degrees(math.atan2(ay-wy,ax-wx))


def step_yaw(current,target,max_step):
    """현재 방향에서 목표 방향으로 짧은 쪽으로 최대 max_step 도만 돌림 (사람이 고개·몸을 돌리는 속도 제한)."""
    d=angle_diff(target,current)
    if abs(d)<=max_step:return target
    return current+math.copysign(max_step,d)
