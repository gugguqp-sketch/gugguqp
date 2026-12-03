"""차로 조회 실패 시 동일 OpenDRIVE의 차로 경계로 보수적 재확인.
0.3m 차체 확장은 유지. 경계 연결 간격1cm, 좌우 경계에서2mm 추가 축소.
실제 연석 메시/도로 전체 포장면을 검증하는 센서가 아님.
"""
import math
from functools import lru_cache
import carla
from check_turn_encounter_geometry import rectangle


def inside(point,polygon):
 x,y=point;hit=False
 for a,b in zip(polygon,polygon[1:]+polygon[:1]):
  if (a[1]>y)!=(b[1]>y) and x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:hit=not hit
 return hit


def lane_strip_contains(m,w,x,y):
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


@lru_cache(maxsize=1)
def lane_index(m):
 """교차로에서 겹치는 주행 차로를 누락하지 않도록 공간별 후보 보관."""
 cells={}
 for w in m.generate_waypoints(.5):
  if w.lane_type!=carla.LaneType.Driving:continue
  t=w.transform.location
  # 표본 간격과 기존 경계 스트립의 길이를 고려한 후보 검색 영역.
  radius=w.lane_width/2+1.
  for ix in range(math.floor((t.x-radius)/5),math.floor((t.x+radius)/5)+1):
   for iy in range(math.floor((t.y-radius)/5),math.floor((t.y+radius)/5)+1):
    cells.setdefault((ix,iy),[]).append(w)
 return cells


def boundary_contains(m,x,y):
 w=m.get_waypoint(carla.Location(x=x,y=y,z=0),project_to_road=True,lane_type=carla.LaneType.Driving)
 if w is not None and lane_strip_contains(m,w,x,y):return True
 nearest={}
 for q in lane_index(m).get((math.floor(x/5),math.floor(y/5)),[]):
  t=q.transform.location;distance=math.hypot(x-t.x,y-t.y)
  if distance>q.lane_width/2+1.:continue
  key=(q.road_id,q.section_id,q.lane_id)
  if key not in nearest or distance<nearest[key][0]:nearest[key]=(distance,q)
 return any(lane_strip_contains(m,q,x,y) for _,q in nearest.values())


def contained(m,p,margin=.3,dense=False):
 corners=rectangle(p['x'],p['y'],p['yaw'],2.395889759+margin,1.081725+margin)
 points=corners
 if dense:
  a,b,c,d=corners
  points=[(a[0]+u*(b[0]-a[0])+v*(d[0]-a[0]),a[1]+u*(b[1]-a[1])+v*(d[1]-a[1])) for u in [i/10 for i in range(11)] for v in [i/6 for i in range(7)]]
 for x,y in points:
  if m.get_waypoint(carla.Location(x=x,y=y,z=0),False,carla.LaneType.Driving) is None and not boundary_contains(m,x,y):return False
 return True
