"""근접 추종 출발 배치와 추월 경로의 실제 차체/포장 경계 검사."""
import math
from pathlib import Path
import unittest
import carla
from yongam_intro_traffic import motorcycle_intro_route
from yongam_extended_routes import approach_with_body_margin
from yongam_pressure_motorcycle import overtake
from yongam_routes import rectangle,road_contains,paved_contains_for_overtaker
from t_junction_fixture import polygon_distance


class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m=carla.Map('pressure-test',(Path(__file__).resolve().parents[1]/'maps/yongam-parking-v2/yongam_map.xodr').read_text())

    def test_initial_bike_has_normal_gap_and_uses_lane_center(self):
        a=approach_with_body_margin(self.m)[0];r=motorcycle_intro_route(self.m)
        gap=polygon_distance(rectangle(a,(2.4,1.082)),rectangle(r[0],(1.1,.38)))
        self.assertGreater(gap,5.);self.assertLess(gap,8.)
        self.assertLess(r[0]['x'],a['x'])
        self.assertAlmostEqual(r[0]['y'],a['y'])
        for p in r:self.assertTrue(all(road_contains(self.m,*q) for q in rectangle(p,(1.1,.38))))

    def test_overtake_is_continuous_and_on_pavement(self):
        r=overtake(23.,1.65,4.5)
        self.assertAlmostEqual(r[0]['x'],1.65)
        self.assertLess(min(p['x'] for p in r),-1.6)
        self.assertLess(max(math.dist((a['x'],a['y']),(b['x'],b['y'])) for a,b in zip(r,r[1:])),.9)
        for p in r:self.assertTrue(all(paved_contains_for_overtaker(self.m,*q) for q in rectangle(p,(1.1,.38))))

    def test_rear_motion_aligns_with_body_heading(self):
        r=overtake(23.,1.65,7.)
        self.assertAlmostEqual(r[0]['x'],1.65);self.assertAlmostEqual(r[0]['y'],23.)
        for a,b in zip(r,r[1:]):
            ay,by=math.radians(a['yaw']),math.radians(b['yaw'])
            ax,az=a['x']-.695*math.cos(ay),a['y']-.695*math.sin(ay)
            bx,bz=b['x']-.695*math.cos(by),b['y']-.695*math.sin(by)
            tangent=math.atan2(bz-az,bx-ax);heading=(ay+by)/2
            self.assertLess(abs((tangent-heading+math.pi)%(2*math.pi)-math.pi),.04)

    def test_recovers_straight_lane_before_north_road(self):
        r=overtake(23.,1.65,7.,return_start_y=4.,return_end_y=-11.6)
        checked=0
        for p in r:
            for x,y in rectangle(p,(1.1,.38)):
                if y>=-15:continue
                w=self.m.get_waypoint(carla.Location(x=x,y=y),False,carla.LaneType.Driving)
                self.assertIsNotNone(w);self.assertEqual((w.road_id,w.lane_id),(3,-1));checked+=1
        self.assertGreater(checked,100)

    def test_stationary_A_has_margin_during_early_lateral_departure(self):
        r=overtake(23.05,1.65,6.5,return_start_y=4.,return_end_y=-11.6)
        for y in (16.18,16.66):
            a=rectangle(dict(x=1.65,y=y,yaw=-90),(2.4,1.082))
            minimum=min(polygon_distance(a,rectangle(p,(1.1,.38))) for p in r)
            self.assertGreater(minimum,.8)


if __name__=='__main__':unittest.main()
