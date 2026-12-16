import unittest,math,carla
from pathlib import Path
from validated_road_surface import boundary_contains,inside,lane_strip_contains,contained
class Tests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  p=Path(__file__).resolve().parents[1]/'carla-0.9.15/CarlaUE4/Content/Carla/Maps/OpenDrive/Town04.xodr';cls.m=carla.Map('Town04',p.read_text())
 def test_observed_query_false_negative(self):
  x,y=193.31673831202232,-171.31168067820093
  self.assertIsNone(self.m.get_waypoint(carla.Location(x=x,y=y),False,carla.LaneType.Driving))
  self.assertTrue(boundary_contains(self.m,x,y))
 def test_outside_straight_road_rejected(self):
  w=self.m.get_waypoint(carla.Location(x=202.5,y=-190));t=w.transform;a=math.radians(t.rotation.yaw)
  # 양방향 도로 전체 폭보다 큰 횡방향 거리. 차로 가장자리 밖을 허용하면 안 된다.
  for sign in [-1,1]:self.assertFalse(boundary_contains(self.m,t.location.x-sign*12*math.sin(a),t.location.y+sign*12*math.cos(a)))
 def test_overlapping_junction_lane(self):
  x,y=193.26503167774706,-171.31355983446346
  w=self.m.get_waypoint(carla.Location(x=x,y=y))
  self.assertFalse(lane_strip_contains(self.m,w,x,y))
  self.assertTrue(boundary_contains(self.m,x,y))
 def test_second_failure_expanded_body(self):
  self.assertTrue(contained(self.m,dict(x=194.7935333251953,y=-173.12753295898438,yaw=152.96897888183594),dense=True))
 def test_lane_center_and_margin(self):
  w=self.m.get_waypoint(carla.Location(x=202.5,y=-190));t=w.transform
  self.assertTrue(boundary_contains(self.m,t.location.x,t.location.y))
 def test_just_outside_outer_edge(self):
  w=self.m.get_waypoint(carla.Location(x=202.5,y=-190));t=w.transform;a=math.radians(t.rotation.yaw)
  d=w.lane_width/2+.02;x=t.location.x-d*math.sin(a);y=t.location.y+d*math.cos(a)
  self.assertIsNone(self.m.get_waypoint(carla.Location(x=x,y=y),False,carla.LaneType.Driving))
  self.assertFalse(boundary_contains(self.m,x,y))
 def test_polygon(self):
  p=[(0,0),(2,0),(2,2),(0,2)];self.assertTrue(inside((1,1),p));self.assertFalse(inside((3,1),p))
if __name__=='__main__':unittest.main()
