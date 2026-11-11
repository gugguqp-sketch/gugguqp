"""보도 확장 시 차량 형상 보존과 모서리 보도 연결을 검증한다."""
from pathlib import Path
import math
import unittest
import xml.etree.ElementTree as ET
import carla
from build_yongam_sidewalk_map import driving_signature
from yongam_routes import build_route

ROOT=Path(__file__).resolve().parents[1]


class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.old_text=(ROOT/'maps/yongam-v1/yongam_map.xodr').read_text();cls.new_text=(ROOT/'maps/yongam-sidewalk-v1/yongam_map.xodr').read_text()
        cls.old=carla.Map('old',cls.old_text);cls.new=carla.Map('wide',cls.new_text)

    def test_driving_and_crosswalks_unchanged(self):
        self.assertEqual(driving_signature(ET.fromstring(self.old_text)),driving_signature(ET.fromstring(self.new_text)))

    def test_ABC_coordinates_unchanged(self):
        for name in 'ABC':
            old=build_route(self.old,name);new=build_route(self.new,name)
            self.assertEqual(len(old),len(new))
            self.assertLess(max(math.dist((a['x'],a['y']),(b['x'],b['y'])) for a,b in zip(old,new)),1e-9)

    def test_widths_reach_existing_frontages(self):
        for road,lane,width in [(1,2,4.7),(3,2,4.7),(2,3,4.4),(4,3,4.4)]:
            self.assertAlmostEqual(self.new.get_waypoint_xodr(road,lane,10.).lane_width,width)

    def test_four_corner_sidewalks_connect(self):
        root=ET.fromstring(self.new_text)
        for connector,inroad,inlane,outroad,outlane in [(103,1,2,2,-3),(107,3,2,4,-3),(112,2,3,3,-2),(116,4,3,1,-2)]:
            length=float(root.find(f"road[@id='{connector}']").get('length'))
            a=self.new.get_waypoint_xodr(connector,-2,1e-5);b=self.new.get_waypoint_xodr(connector,-2,length-1e-5)
            before=self.new.get_waypoint_xodr(inroad,inlane,1e-5);after=self.new.get_waypoint_xodr(outroad,outlane,1e-5)
            self.assertLess(a.transform.location.distance(before.transform.location),.02)
            self.assertLess(b.transform.location.distance(after.transform.location),.02)


if __name__=='__main__':unittest.main()
