"""시나리오 B의 추종 및 P 앞 종료 경로 검증. 서버 불필요."""
from pathlib import Path
import unittest
import carla
from yongam_three_vehicle_trial import following_speed_target
from yongam_routes import build_route


class Tests(unittest.TestCase):
    def test_close_gap_stops(self):
        self.assertEqual(following_speed_target(1.9,2,2),0)

    def test_following_adjusts_speed(self):
        self.assertLess(following_speed_target(2.8,2,2),2)
        self.assertGreater(following_speed_target(5,2,2),2)

    def test_invalid_input(self):
        with self.assertRaises(ValueError):following_speed_target(float('nan'),2,2)

    def test_B_stops_before_parked_fixture(self):
        path=Path(__file__).resolve().parents[1]/'maps/yongam-v1/yongam_map.xodr'
        m=carla.Map('yongam_map',path.read_text());r=build_route(m,'B',31.2,end_s_override=35)
        self.assertEqual(r[-1]['road_id'],4);self.assertEqual(r[-1]['lane_id'],-2)
        self.assertLess(r[-1]['s'],35.6)
        self.assertNotIn(108,{p['road_id'] for p in r})


if __name__=='__main__':unittest.main()
