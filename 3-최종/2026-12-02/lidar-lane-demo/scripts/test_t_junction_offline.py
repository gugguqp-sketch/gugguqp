"""T자형 7m 도로의 조향·외곽·정차 차량 간격 검사. 서버 사용 없음."""
import json
import math
import unittest
from t_junction_geometry import Pursuit, shape, clearances
from t_junction_passage_test import PATH_FILE
from prepare_single_vehicle_path import body_polygon
from truck_fixture import polygon_distance

PLAN=json.loads(PATH_FILE.read_text())


class JunctionTests(unittest.TestCase):
    def test_path_matches(self):
        for p in PLAN['points']:self.assertAlmostEqual(shape(p['s_m'])[0],p['n_m'])

    def test_road_boundary(self):
        box=PLAN['bounding_box']
        self.assertLess(clearances(body_polygon(15,3,0,box))['road_clearance_m'],.3)

    def test_turn_sign(self):
        for n,sign in ((1.85,-1),(1.65,1)):
            p=Pursuit(3,-1.386,70);p.update(10,n,0,0)
            u,_=p.update(10,n,0,.1);self.assertGreater(sign*u,0)

    def test_kinematic_passage(self):
        box=PLAN['bounding_box'];offset=-1.386;p=Pursuit(3.005,offset,70)
        x,y,yaw=10+offset,1.75,0.
        obstacle=body_polygon(50-box['location']['x'],box['extent']['y']-box['location']['y'],0,box)
        minimum_road=minimum_gap=10.;error=0
        for i in range(6500):
            s,n=x-offset*math.cos(yaw),y-offset*math.sin(yaw)
            u,_=p.update(s,n,yaw,i*.02)
            poly=body_polygon(s,n,yaw,box);c=clearances(poly)
            minimum_road=min(minimum_road,c['road_clearance_m'])
            minimum_gap=min(minimum_gap,polygon_distance(poly,obstacle))
            error=max(error,abs(n-shape(s)[0]))
            self.assertGreaterEqual(c['road_clearance_m'],.3)
            if c['core_clearance_m'] is not None:self.assertGreaterEqual(c['core_clearance_m'],.3)
            if s>=86.5:break
            x+=.016*math.cos(yaw);y+=.016*math.sin(yaw)
            yaw+=.016/3.005*math.tan(u*math.radians(70))
        else:self.fail('끝점 미도달')
        self.assertGreaterEqual(minimum_gap,.3);self.assertLess(error,.25)
        print(f'단순 모델: 도로 여유 {minimum_road:.3f}m, 정차차 간격 {minimum_gap:.3f}m, 경로오차 {error:.3f}m. 실제 물리 검증 아님.')


if __name__=='__main__':unittest.main()
