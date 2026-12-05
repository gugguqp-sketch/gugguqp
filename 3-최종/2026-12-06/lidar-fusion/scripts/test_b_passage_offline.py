"""B 반대 방향의 부호·앞쪽 외곽·정지·경계 검사. 서버 사용 없음."""
import json
import math
import unittest
import carla
from b_truck_passage_test import PATH_FILE, local_pose, footprint, StopController
from b_path_geometry import Pursuit
from truck_fixture import polygon, polygon_distance

PLAN=json.loads(PATH_FILE.read_text())
R=PLAN['reference']
REF=carla.Transform(carla.Location(x=R['x'],y=R['y'],z=R['z']),carla.Rotation(yaw=R['yaw']))
BOX=carla.BoundingBox(carla.Location(**PLAN['bounding_box']['location']),carla.Vector3D(**PLAN['bounding_box']['extent']))


def at(s,n):
    a=math.radians(R['yaw'])
    return carla.Transform(carla.Location(x=R['x']+(s-25)*math.cos(a)-(n-2)*math.sin(a),
        y=R['y']+(s-25)*math.sin(a)+(n-2)*math.cos(a),z=R['z']),carla.Rotation(yaw=R['yaw']+180))


class BTests(unittest.TestCase):
    def test_coordinates_and_front(self):
        q,n,yaw=local_pose(at(90,-2),REF)
        self.assertAlmostEqual(q,10,places=4);self.assertAlmostEqual(n,2,places=4)
        self.assertAlmostEqual(yaw,0,places=4)
        body=footprint(BOX,at(90,-2),REF)
        self.assertAlmostEqual(body['front_s_m'],12.4251085,places=4)
        self.assertLess(body['world_min_s_m'],90)
        self.assertGreater(local_pose(at(80,-2),REF)[0],q)

    def test_stop_sign(self):
        c=StopController(12.425)
        c.update(0,12.425,0)
        c.update(100,88.75,.15)
        c.update(100.1,88.76,.05)
        _,event,_=c.update(101.2,88.76,0)
        self.assertEqual(event,'stop_confirmed')
        self.assertAlmostEqual(100-88.76,11.24)
        with self.assertRaises(RuntimeError):StopController(12.425).update(0,12.2,0)

    def test_steering_sign(self):
        for n,sign in ((2,0),(2.1,-1),(1.9,1)):
            p=Pursuit(3,-1.386,70);p.update(10,n,0,0)
            u,_=p.update(10,n,0,.1)
            if sign:self.assertGreater(u*sign,0)
            else:self.assertAlmostEqual(u,0)

    def test_all_route_geometry(self):
        truck=[(46.032145,-.4),(53.967855,-.4),(53.967855,2.491088),(46.032145,2.491088)]
        parked=[(7.6,.918),(12.43,.918),(12.43,3.082),(7.6,3.082)]
        for point in PLAN['points']:
            t=at(point['world_s_m'],-2)
            body=footprint(BOX,t,REF);poly=polygon(BOX,t,REF)
            self.assertGreaterEqual(body['road_clearance_m'],.3)
            if body['core_clearance_m'] is not None:self.assertGreaterEqual(body['core_clearance_m'],.3)
            self.assertGreaterEqual(polygon_distance(poly,truck),.3)
            self.assertGreaterEqual(polygon_distance(poly,parked),.3)


if __name__=='__main__':unittest.main()
