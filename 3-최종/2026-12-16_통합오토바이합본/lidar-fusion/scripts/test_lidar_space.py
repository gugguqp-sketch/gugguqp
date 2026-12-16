import unittest
import numpy as np
from lidar_space import Space


class LiDARSpaceTest(unittest.TestCase):
    def setUp(self):
        self.car=Space(dict(rear_x_m=-1.4,wheelbase_m=3.,max_angle_deg=70),4.8,2.16,.03,.05)
        self.car.nav.row=3.5
        self.ground=np.array([(x,y) for x in (-.8,0,.8) for y in (4,6,8)])
        self.obs=np.array([(sign*x,5.) for x in np.arange(1.65,3.6,.05) for sign in (-1,1)])

    def test_moves_with_returns(self):
        for shift in (-1,0,1):
            mid,gap=self.car.search(self.obs+[shift,0],self.ground+[shift,0])
            self.assertAlmostEqual(mid,shift)
            self.assertAlmostEqual(gap,3.3)

    def test_no_ground_evidence(self):
        self.assertIsNone(self.car.search(self.obs,self.ground[:-1]))

    def test_narrow(self):
        self.assertIsNone(self.car.search(self.obs*[.7,1],self.ground))

    def test_isolated_obstacle(self):
        self.assertIsNone(self.car.search(np.vstack([self.obs,[0.,5.]]),self.ground))

    def test_no_pillars_or_bad_packet(self):
        for raw in [None,b'bad',np.zeros((1000,4),'f').tobytes()]*3:
            steer,gas,brake,rev=self.car.step(raw,0.)
            self.assertEqual(gas,0.)
            self.assertGreater(brake,0.)
        self.assertEqual(self.car.phase,'lost')

    def test_no_blind_reverse(self):
        self.car.phase='reverse'
        _,gas,brake,rev=self.car.step(None,1.)
        self.assertEqual(gas,0.)
        self.assertGreater(brake,0.)
        self.assertTrue(rev)


if __name__=='__main__':unittest.main()
