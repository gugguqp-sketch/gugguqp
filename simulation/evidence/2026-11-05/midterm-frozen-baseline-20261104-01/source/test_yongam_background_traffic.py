"""B의 주차 구간 이후 직진 연결과 반대 차로 미침범을 정적 확인."""
import math
import unittest
from pathlib import Path
import carla
from yongam_background_traffic import continuation
from yongam_routes import rectangle,road_contains


class Tests(unittest.TestCase):
    def test_continuation_uses_through_connector_and_keeps_full_body_in_lane(self):
        root=Path(__file__).resolve().parents[1]
        m=carla.Map('background-B',(root/'maps/yongam-parking-v3/yongam_signal_map.xodr').read_text())
        route=continuation(m)
        self.assertEqual(list(dict.fromkeys(p['road_id'] for p in route)),[8,235,7])
        self.assertGreater(len(route),1000)
        self.assertLess(max(math.dist((a['x'],a['y']),(b['x'],b['y'])) for a,b in zip(route,route[1:])),.8)
        for p in route:
            for x,y in rectangle(p,(2.4,1.082)):
                self.assertTrue(road_contains(m,x,y))
                wp=m.get_waypoint(carla.Location(x=x,y=y),False,carla.LaneType.Driving)
                self.assertIsNotNone(wp)
                if wp.road_id in (7,8):self.assertGreater(wp.lane_id,0)


if __name__=='__main__':unittest.main()
