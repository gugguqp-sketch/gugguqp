import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import carla
from yongam_routes import build_route,rectangle,paved_contains_for_overtaker
from yongam_pressure_motorcycle import overtake
from build_yongam_sidewalk_map import normalized

ROOT=Path(__file__).resolve().parents[1]


class CompactTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.old=ET.fromstring((ROOT/'maps/yongam-parking-v3/yongam_t_leftonly_map.xodr').read_text())
        raw=(ROOT/'maps/yongam-parking-v3/yongam_compact_center_v1.xodr').read_text()
        cls.new=ET.fromstring(raw);cls.map=carla.Map('compact-test',raw)

    def test_outer_roads_and_west_fixture_are_identical(self):
        for road in self.old.findall('road'):
            if road.get('id') in ('1','3') or road.get('junction')=='900':continue
            self.assertEqual(normalized(road),normalized(self.new.find(f"road[@id='{road.get('id')}']")))

    def test_central_depth_changes_without_lane_width_change(self):
        for rid in (1,3):
            old=self.old.find(f"road[@id='{rid}']");new=self.new.find(f"road[@id='{rid}']")
            self.assertEqual(normalized(old.find('lanes')),normalized(new.find('lanes')))
            self.assertAlmostEqual(float(new.get('length'))-float(old.get('length')),3.)
            self.assertAlmostEqual(abs(float(new.find('planView/geometry').get('y'))),10.6)

    def test_connected_routes_have_no_gaps(self):
        for name,start in [('A',25.),('B',18.2),('C',11.)]:
            route=build_route(self.map,name,start)
            self.assertGreater(len(route),100)
            self.assertLess(max(math.hypot(a['x']-b['x'],a['y']-b['y']) for a,b in zip(route,route[1:])),.8)

    def test_fast_diagonal_route_stays_on_real_paved_surface(self):
        route=overtake(38.,1.65,18.,return_start_y=0.,return_end_y=-35.,shift_style='diagonal',pass_x=-.6)
        for p in route:
            self.assertTrue(all(paved_contains_for_overtaker(self.map,*q) for q in rectangle(p,(1.1,.38))))


if __name__=='__main__':unittest.main()
