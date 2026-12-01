"""외곽 경로 연결과 실제 OpenDRIVE 높이의 회귀 검사. 서버 불필요."""
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import carla
from build_yongam_downhill_map import generate,height
from yongam_extended_routes import build,approach_with_body_margin
from yongam_routes import road_contains,rectangle

ROOT=Path(__file__).resolve().parents[1]


class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source=ET.parse(ROOT/'maps/yongam-sidewalk-v1/yongam_map.xodr').getroot()
        cls.new,cls.report=generate(cls.source)
        cls.m=carla.Map('downhill',ET.tostring(cls.new,encoding='unicode'))

    def test_three_parts_join_exactly(self):
        r=build(self.m)
        for a,b in [('approach','existing_hazards'),('existing_hazards','after_pedestrian')]:
            for k in ('x','y','z','yaw'):self.assertAlmostEqual(r[a][-1][k],r[b][0][k],places=5)

    def test_required_turns_and_lanes(self):
        r=build(self.m)
        self.assertEqual(list(dict.fromkeys(p['road_id'] for p in r['approach'])),[5,214,1])
        self.assertEqual(list(dict.fromkeys(p['road_id'] for p in r['after_pedestrian'])),[4,207,8])
        self.assertEqual(r['after_pedestrian'][-1]['lane_id'],1)

    def test_downhill_and_flat_diagonal(self):
        r=self.new.find("road[@id='8']");low=self.report['downhill_s_low'];high=self.report['downhill_s_high']
        self.assertAlmostEqual(height(r,high)[0],0.,places=7)
        self.assertAlmostEqual(height(r,low)[0],-1.,places=7)
        self.assertGreater(height(r,(low+high)/2)[1],0.)
        self.assertAlmostEqual(height(r,80)[1],0.)
        self.assertAlmostEqual(height(r,80)[0],-1.)

    def test_existing_risk_area_unchanged(self):
        for rid in (1,2,4,102,105,107):
            a=self.source.find("road[@id='%s']"%rid);b=self.new.find("road[@id='%s']"%rid)
            self.assertEqual(ET.tostring(a),ET.tostring(b))

    def test_approach_margin_keeps_body_on_road_and_handoff(self):
        route=approach_with_body_margin(self.m);base=build(self.m)['approach']
        for p in route:
            self.assertTrue(all(road_contains(self.m,*q) for q in rectangle(p,(2.4,1.082))),p)
        for k in ('x','y','yaw'):
            self.assertEqual(route[0][k],base[0][k]);self.assertEqual(route[-1][k],base[-1][k])


if __name__=='__main__':unittest.main()
