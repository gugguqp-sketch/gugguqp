"""차로 조회 실패 시 동일 OpenDRIVE의 차로 경계로 보수적 재확인.
0.3m 차체 확장은 유지. 경계 연결 간격1cm, 좌우 경계에서2mm 추가 축소.
실제 연석 메시/도로 전체 포장면을 검증하는 센서가 아님.
"""
import math
import carla
from check_turn_encounter_geometry import rectangle


def inside(point,polygon):
 x,y=point;hit=False
 for a,b in zip(polygon,polygon[1:]+polygon[:1]):
  if (a[1]>y)!=(b[1]>y) and x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:hit=not hit
 return hit


def boundary_contains(m,x,y):
 w=m.get_waypoint(carla.Location(x=x,y=y,z=0),project_to_road=True,lane_type=carla.LaneType.Driving)
 if w is None:return False
 prev=None
 for i in range(-50,51):
  s=w.s+i*.01
  if s<0:continue
  q=m.get_waypoint_xodr(w.road_id,w.lane_id,s)
  if q is None or q.lane_type!=carla.LaneType.Driving:prev=None;continue
  t=q.transform;a=math.radians(t.rotation.yaw);half=q.lane_width/2-.002
  if half<=0:prev=None;continue
  left=(t.location.x+half*math.sin(a),t.location.y-half*math.cos(a))
  right=(t.location.x-half*math.sin(a),t.location.y+half*math.cos(a))
  if prev is not None and inside((x,y),[prev[0],left,right,prev[1]]):return True
  prev=(left,right)
 return False


def contained(m,p,margin=.3,dense=False):
 corners=rectangle(p['x'],p['y'],p['yaw'],2.395889759+margin,1.081725+margin)
 points=corners
 if dense:
  a,b,c,d=corners
  points=[(a[0]+u*(b[0]-a[0])+v*(d[0]-a[0]),a[1]+u*(b[1]-a[1])+v*(d[1]-a[1])) for u in [i/10 for i in range(11)] for v in [i/6 for i in range(7)]]
 for x,y in points:
  if m.get_waypoint(carla.Location(x=x,y=y,z=0),False,carla.LaneType.Driving) is None and not boundary_contains(m,x,y):return False
 return True
