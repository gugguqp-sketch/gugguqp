"""정차 물체 가장자리에서 진입하는 짧은 관측 이력 검사."""
import unittest
from yongam_side_entry import entering_ids


class EntryTest(unittest.TestCase):
    def setUp(self):
        self.ego = dict(x=-29., y=-1.65, yaw=180., speed=4.8)
        self.van = dict(id=1, observed=True, velocity_confirmed=True, hits=15,
                        vx=.1, vy=.0, lo=(-32.55,-4.5,.55), hi=(-27.,-3.8,2.3))
        self.target = dict(id=2, observed=True, velocity_confirmed=False, hits=2,
                           lo=(-33.7,-5.,1.), hi=(-33.45,-4.59,1.7))
        self.history = {2:[(1.,-33.6,-5.1,-33.7,-5.32,-33.45,-4.88),
                           (1.1,-33.6,-4.8,-33.7,-5.,-33.45,-4.59)]}

    def check(self):
        return entering_ids(self.ego, [self.van,self.target],self.history,1.1)

    def test_approach(self):
        self.assertEqual(self.check(),{2})

    def test_expanding_box(self):
        self.history[2][0]=(1.,-33.6,-4.9,-33.7,-5.,-33.45,-4.88)
        self.assertFalse(self.check())

    def test_receding(self):
        self.history[2][0]=(1.,-33.6,-4.4,-33.7,-4.67,-33.45,-4.32)
        self.assertFalse(self.check())

    def test_stale(self):
        self.assertFalse(entering_ids(self.ego,[self.van,self.target],self.history,1.4))

    def test_no_occluder(self):
        self.assertFalse(entering_ids(self.ego,[self.target],self.history,1.1))

    def test_single(self):
        self.history[2].pop(0)
        self.assertFalse(self.check())

    def test_brake_before_edge_then_release(self):
        from yongam_side_entry import BlindEdge
        guard=BlindEdge()
        self.assertEqual(guard.limit(1., self.ego, [], 5.),5.)
        self.assertAlmostEqual(guard.limit(1.1, self.ego, [self.van],5.),4.15)
        self.ego['speed']=4.
        self.assertEqual(guard.limit(1.3, self.ego, [],5.),3.4)
        self.assertEqual(guard.limit(1.5, self.ego, [],5.),5.)
        self.assertEqual(guard.limit(1.6, self.ego, [self.van],2.),2.)
        self.assertEqual(guard.limit(1.7, dict(self.ego,x=-34.), [self.van],5.),5.)

    def test_moving_van_is_not_stationary(self):
        from yongam_side_entry import BlindEdge
        self.assertEqual(BlindEdge().limit(1., self.ego, [dict(self.van,vx=2.)],5.),5.)

    def test_short_track_can_hold_brake(self):
        from route_obstacle_guard import RouteObstacleGuard
        route=[dict(x=-29-i*.25,y=-1.65,yaw=180) for i in range(60)]
        guard=RouteObstacleGuard()
        result=guard.update(1.1,self.ego,[self.target],route,0,5.,early_ids=self.check())
        self.assertTrue(result['stop'])
        self.assertEqual(result['ids'],[2])
        self.assertTrue(guard.update(1.15,self.ego,[],route,0,5.,fresh=False)['stop'])
        self.assertFalse(RouteObstacleGuard().update(1.1,self.ego,[self.target],route,0,5.)['stop'])
