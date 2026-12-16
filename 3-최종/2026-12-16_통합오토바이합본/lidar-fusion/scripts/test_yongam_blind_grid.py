import unittest
from types import SimpleNamespace
from yongam_blind_grid import BlindGrid


class BlindGridTest(unittest.TestCase):
    def setUp(self):
        self.g = BlindGrid()
        self.ego = dict(x=-25., y=-1.65, yaw=180., speed=4.)
        self.origin = SimpleNamespace(x=-25., y=-1.65, z=2.2)
        self.track = dict(observed=True, hits=9, velocity_confirmed=True,
                          vx=0., vy=0., lo=(-32.,-6.,.5), hi=(-27.,-4.,2.))
        self.rays = [(-43., -1.65-18*k/100, .5) for k in range(20,60)]

    def step(self,t,points):
        self.g.measure(t,self.origin,points)
        return self.g.limit(t,self.ego,[self.track],8.)

    def test_unseen_slow_not_stop_and_pass(self):
        cap=self.step(0.,[(-28.,-4.,1.)])
        self.assertTrue(0 < cap < 8)
        self.assertEqual(self.g.latest['observed_cells'],0)
        self.ego['x']=-32.1
        self.assertEqual(self.step(.1,[]),8.)

    def test_clear_repeatedly_and_expiry(self):
        self.assertLess(self.step(0.,self.rays),8.)
        for t in (.1,.2,.3):
            self.assertLess(self.step(t,self.rays),8.)
        self.assertEqual(self.step(.4,self.rays),8.)
        self.assertLess(self.step(.5,[]),8.)

    def test_no_stop_or_raise_target(self):
        for target in (0.,1.,3.):
            self.assertEqual(self.g.limit(0.,self.ego,[self.track],target),target)

    def test_turn_moving_and_missing(self):
        self.assertEqual(self.g.limit(0.,self.ego,[dict(self.track,vx=3.)],8.),8.)
        self.assertEqual(self.g.limit(0.,dict(self.ego,yaw=-90.),[self.track],8.),8.)
        self.step(.1,[])
        self.assertEqual(self.g.limit(.8,self.ego,[],8.),8.)

    def test_rear_only_and_relocated_van(self):
        rear=dict(self.track,lo=(-27.2,-6.,.5))
        near=self.g.limit(0.,self.ego,[rear],8.)
        far=self.g.limit(.1,self.ego,[dict(rear,lo=(-35.2,-6.,.5),hi=(-35.,-4.,2.))],8.)
        self.assertLess(near,far)
        self.assertLess(far,8.)
        self.assertEqual(self.g.limit(.9,self.ego,[dict(rear,lo=(-27.2,-4.2,.5))],8.),8.)

    def test_rear_dropout_does_not_accelerate(self):
        rear=dict(self.track,lo=(-27.2,-6.,.5))
        cap=self.g.limit(.1,self.ego,[rear],8.)
        self.assertLessEqual(self.g.limit(.55,self.ego,[],8.),cap)
        self.assertEqual(self.g.limit(.6,dict(self.ego,x=-28.),[],8.),8.)
