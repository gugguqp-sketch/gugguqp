"""주차 면/보도 분리·전진 진입 차체 여유·기존 위험 구간 보존 검사."""
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import carla
from yongam_parking import exit_route,ParkingSurface,outer_body_route
from yongam_routes import rectangle,road_contains
from turn_route_follower import RouteFollower

ROOT=Path(__file__).resolve().parents[1]


class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root=ET.parse(ROOT/'maps/yongam-parking-v1/yongam_map.xodr').getroot()
        cls.m=carla.Map('parking-test',ET.tostring(cls.root,encoding='unicode'))
        cls.surface=ParkingSurface(cls.m)

    def test_real_lane_types(self):
        self.assertEqual(self.m.get_waypoint_xodr(8,2,65).lane_type,carla.LaneType.Parking)
        self.assertEqual(self.m.get_waypoint_xodr(8,3,65).lane_type,carla.LaneType.Sidewalk)

    def test_widths(self):
        for s in (0,40,95,110):self.assertAlmostEqual(self.surface.width(s),0.)
        for s in (55,65,75,85):self.assertAlmostEqual(self.surface.width(s),3.)
        self.assertAlmostEqual(self.surface.width(50),1.5)

    def test_whole_body_on_driving_or_parking_surface(self):
        for p in exit_route(self.m):
            self.assertTrue(all(self.surface.contains(*q) for q in rectangle(p,(2.4,1.082))),p)

    def test_final_body_inside_parking_only(self):
        p=exit_route(self.m)[-1];o=self.surface.origin.location
        for x,y in rectangle(p,(2.4,1.082)):
            t=1.65+(x-o.x)*self.surface.right[0]+(y-o.y)*self.surface.right[1]
            self.assertGreater(t,3.3);self.assertLess(t,6.3)
        self.assertAlmostEqual(p['z'],-1.)

    def test_existing_hazard_roads_unchanged(self):
        old=ET.parse(ROOT/'maps/yongam-downhill-v1/yongam_map.xodr').getroot()
        for rid in (1,2,3,4,102,105,107):
            self.assertEqual(ET.tostring(self.root.find("road[@id='%s']"%rid)),ET.tostring(old.find("road[@id='%s']"%rid)))

    def test_stronger_slope_and_outer_sidewalk(self):
        root=ET.parse(ROOT/'maps/yongam-parking-v2/yongam_map.xodr').getroot()
        m=carla.Map('parking-v2',ET.tostring(root,encoding='unicode'))
        self.assertAlmostEqual(m.get_waypoint_xodr(8,2,65).transform.location.z,-2.)
        self.assertAlmostEqual(m.get_waypoint_xodr(8,3,65).lane_width,4.)
        self.assertAlmostEqual(m.get_waypoint_xodr(5,-2,100).lane_width,4.)

    def test_three_metre_drop_preserves_parking_and_hazard_geometry(self):
        root=ET.parse(ROOT/'maps/yongam-parking-v3/yongam_map.xodr').getroot()
        old=ET.parse(ROOT/'maps/yongam-parking-v2/yongam_map.xodr').getroot()
        for a,b in zip(root.findall('road'),old.findall('road')):
            for tag in ('planView','lanes','link','objects'):self.assertEqual(ET.tostring(a.find(tag)) if a.find(tag) is not None else None,ET.tostring(b.find(tag)) if b.find(tag) is not None else None)
        m=carla.Map('parking-v3',ET.tostring(root,encoding='unicode'))
        self.assertAlmostEqual(m.get_waypoint_xodr(8,2,65).transform.location.z,-3.)
        pitch=m.get_waypoint_xodr(8,1,145.8267).transform.rotation.pitch
        self.assertGreater(abs((pitch+180)%360-180),9.)

    def test_outer_turn_swept_body_for_both_followers(self):
        for park,look,rear in [(True,1.5,-1.386),(False,2.7,-1.398)]:
            route=outer_body_route(self.m,end_s=65. if park else 35.,park=park,rear_x=rear)
            f=RouteFollower(route,3.00465,rear,70,lookahead=look)
            yaw=math.radians(route[0]['yaw']);rx=route[0]['x']+rear*math.cos(yaw);ry=route[0]['y']+rear*math.sin(yaw)
            for i in range(2000):
                x,y=rx-rear*math.cos(yaw),ry-rear*math.sin(yaw)
                steer,info=f.update(x,y,yaw,.05*(i+1))
                self.assertLess(info['rear_path_error_m'],.5)
                contains=self.surface.contains if park else lambda x,y:road_contains(self.m,x,y)
                poly=rectangle(dict(x=x,y=y,yaw=math.degrees(yaw)),(2.4,1.082))
                self.assertTrue(all(contains(*p) for p in poly),(park,i,x,y))
                for px,py in poly:
                    wp=self.m.get_waypoint(carla.Location(x=px,y=py,z=-1),True,carla.LaneType.Driving|carla.LaneType.Parking)
                    if wp.road_id==8:self.assertGreater(wp.lane_id,0,(park,i,px,py))
                if info['remaining_m']<1:break
                rx+=2.25*math.cos(yaw)*.05;ry+=2.25*math.sin(yaw)*.05
                yaw+=2.25/3.00465*math.tan(steer*math.radians(70))*.05
            else:self.fail('단순 차축 모델 종료 실패')


if __name__=='__main__':unittest.main()
