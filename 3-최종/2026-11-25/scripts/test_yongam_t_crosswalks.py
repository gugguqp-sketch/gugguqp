"""횡단보도 3개가 보도와 연결되고 차로별 신호 적용 범위가 분리되는지 검사."""
import unittest
from pathlib import Path
import xml.etree.ElementTree as ET
import carla
from yongam_t_crosswalks import paint_crosswalks

ROOT=Path(__file__).resolve().parents[1]
class Debug:
    def draw_line(self,*args):pass
class World:
    debug=Debug()
    def __init__(self,m):self.m=m
    def get_map(self):return self.m

class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        text=(ROOT/'maps/yongam-parking-v3/yongam_t_leftonly_map.xodr').read_text()
        cls.root=ET.fromstring(text);cls.m=carla.Map('T-crosswalk-test',text)

    def test_three_crosswalks_have_six_sidewalk_endpoints(self):
        r=paint_crosswalks(World(self.m))
        self.assertEqual(len(r['crosswalks']),3)
        self.assertEqual({c['road'] for c in r['crosswalks']},{4,5,8})
        for c in r['crosswalks']:self.assertEqual(len(c['endpoints']),2)
        self.assertEqual(len(self.root.findall("./road/objects/object[@name='T910_crosswalk']")),3)
        self.assertEqual(len(self.m.get_crosswalks()),35)

    def test_our_approach_has_one_left_only_signal(self):
        signals=self.root.findall("./road[@id='4']/signals/signal")
        self.assertEqual(len(signals),1)
        self.assertEqual(signals[0].find('validity').attrib,dict(fromLane='-1',toLane='-1'))
        self.assertIsNone(self.root.find("./road/signals/signal[@id='91004']"))

if __name__=='__main__':unittest.main()
