"""새 맵 경로 분기·좌표계·연결 끝점 회귀 검사. 서버 불필요."""
from pathlib import Path
import unittest
import math
import carla
from yongam_routes import build_route,build_cutin_route,road_contains


class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path=Path(__file__).resolve().parents[1]/'maps/yongam-v1/yongam_map.xodr'
        cls.m=carla.Map('yongam_map',path.read_text())

    def test_A_left_to_inner(self):
        r=build_route(self.m,'A')
        self.assertEqual(list(dict.fromkeys(p['road_id'] for p in r)),[1,102,4])
        self.assertEqual(r[-1]['lane_id'],-1)
        self.assertGreater(r[0]['y'],0)

    def test_B_avoids_wide_turn(self):
        r=build_route(self.m,'B')
        self.assertEqual(list(dict.fromkeys(p['road_id'] for p in r)),[3,107,4])
        self.assertEqual(r[-1]['lane_id'],-2)

    def test_C_straight(self):
        self.assertEqual(list(dict.fromkeys(p['road_id'] for p in build_route(self.m,'C'))),[3,105,1])

    def test_connector_tail_inside(self):
        self.assertTrue(road_contains(self.m,-10.296468091894534,-2.8014920750099175))

    def test_outside_points_rejected(self):
        for p in [(-20,-6.8),(-20,6.8),(8,30),(-50,-8)]:
            self.assertFalse(road_contains(self.m,*p),p)

    def test_shared_divider_is_not_road_edge(self):
        for y in (-3.302,-3.3,-3.298,3.3):self.assertTrue(road_contains(self.m,-20,y))
        for y in (-6.601,6.601):self.assertFalse(road_contains(self.m,-20,y))

    def test_cutin_continuous_and_107(self):
        r=build_cutin_route(self.m)
        self.assertIn(107,{p['road_id'] for p in r});self.assertNotIn(108,{p['road_id'] for p in r})
        west=[p for p in r if p['road_id']==4]
        self.assertAlmostEqual(west[0]['y'],-4.95,places=4)
        self.assertAlmostEqual(west[-1]['y'],-1.65,places=4)
        self.assertLess(max(math.dist((a['x'],a['y']),(b['x'],b['y'])) for a,b in zip(r,r[1:])),.65)


if __name__=='__main__':unittest.main()
