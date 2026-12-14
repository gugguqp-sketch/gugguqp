"""보행 기둥/식재 배치가 경고 패드·점자 길·어린이 통로를 막지 않는지 검사."""
import json
import math
from pathlib import Path
import unittest
from yongam_sidewalks import planned_objects


class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.items=planned_objects()
        cls.dim={d['asset']:d for d in json.loads(Path(__file__).resolve().parents[1].joinpath('maps/yongam-sidewalk-v1/landscape-assets.json').read_text())}

    def test_posts_replace_chain_fences(self):
        self.assertEqual(sum(p['kind']=='bollard' for p in self.items),28)
        self.assertFalse(any('chainbarrier' in p['asset'] for p in self.items))

    def test_warning_pad_centers_clear(self):
        pads=[(sx*3.7,sy*16.6) for sx in (-1,1) for sy in (-1,1)]+[(sx*13.3,sy*6.95) for sx in (-1,1) for sy in (-1,1)]
        for p in self.items:
            if p['kind']=='bollard':self.assertGreater(min(math.dist(p['center'],q) for q in pads),.8)

    def test_child_exit_gap_preserved(self):
        for p in self.items:
            if -11<p['center'][1]<11:
                d=self.dim[p['asset']];a=math.radians(p['yaw']);half=(abs(math.cos(a))*d['extent'][0]+abs(math.sin(a))*d['extent'][1])*p['scale']
                self.assertGreater(abs(p['center'][0]+67.5)-half,1.5)

    def test_straight_tactile_guides_not_blocked(self):
        for p in self.items:
            x,y=p['center'];d=self.dim[p['asset']];a=math.radians(p['yaw']);s=p['scale']
            ex=(abs(math.cos(a))*d['extent'][0]+abs(math.sin(a))*d['extent'][1])*s
            ey=(abs(math.sin(a))*d['extent'][0]+abs(math.cos(a))*d['extent'][1])*s
            if abs(x)>16 and abs(y)<11:self.assertGreater(abs(abs(y)-8.2)-ey,.25)
            if abs(y)>20 and abs(x)<8:self.assertGreater(abs(abs(x)-4.9)-ex,.25)


if __name__=='__main__':unittest.main()
