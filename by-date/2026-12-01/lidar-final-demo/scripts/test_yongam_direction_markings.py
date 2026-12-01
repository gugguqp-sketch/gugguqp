"""화살표가 실제 차로/허용 연결·정지선 여유·경사 노면에 맞는지 검사."""
import json
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
import carla
from yongam_direction_markings import geometry

ROOT=Path(__file__).resolve().parents[1]

class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        text=(ROOT/'maps/yongam-parking-v3/yongam_t_leftonly_map.xodr').read_text()
        cls.m=carla.Map('direction-test',text);cls.root=ET.fromstring(text)
        cls.specs=json.loads((ROOT/'maps/yongam-parking-v3/direction-markings-v5.json').read_text())['markings']

    def test_every_stroke_is_inside_driving_lane_and_on_surface(self):
        for spec in self.specs:
            _,lines=geometry(self.m,spec)
            self.assertTrue(lines)
            for a,b in lines:
                for p in (a,b):
                    wp=self.m.get_waypoint(p,False,carla.LaneType.Driving)
                    self.assertEqual((wp.road_id,wp.lane_id),(spec['road'],spec['lane']))
                    self.assertAlmostEqual(p.z,wp.transform.location.z+.045,delta=.005)
                    self.assertFalse(wp.is_junction)
                    # 정지선: 본 교차로 s6.45, 서쪽 T자 s100.
                    if spec['road']==1:self.assertGreater(wp.s,6.45+3.)
                    if spec['road']==4:self.assertLess(wp.s,100.-3.)

    def test_marked_turns_have_actual_driving_connectors(self):
        for spec in self.specs:
            for rid in spec['connectors']:
                el=self.root.find(f"road[@id='{rid}']")
                self.assertIsNotNone(el)
                lane=el.find("./lanes/laneSection/right/lane[@id='-1']")
                self.assertEqual(lane.get('type'),'driving')
                linked=any(c.get('incomingRoad')==str(spec['road']) and c.get('connectingRoad')==str(rid)
                           and any(ll.get('from')==str(spec['lane']) for ll in c.findall('laneLink'))
                           for c in self.root.findall('./junction/connection'))
                self.assertTrue(linked)

    def test_T_lane_arrows_and_single_straight_left_per_approach(self):
        self.assertEqual({s['kind'] for s in self.specs if s['road']==4 and s['lane']==-1},{'left'})
        self.assertEqual({s['kind'] for s in self.specs if s['road']==4 and s['lane']==-2},{'right'})
        for lane in (-1,-2):self.assertEqual(sum(s['road']==4 and s['lane']==lane for s in self.specs),1)
        for road in (1,5):self.assertEqual(sum(s['road']==road and s['kind']=='straight_left' for s in self.specs),1)

    def test_sidewalk_or_parking_centers_are_rejected(self):
        for lane in (2,3):
            with self.assertRaises(ValueError):geometry(self.m,dict(road=8,lane=lane,s=70.,kind='straight'))

if __name__=='__main__':unittest.main()
