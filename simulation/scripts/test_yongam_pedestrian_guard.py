"""횡단 관측/소실/실제 통과 및 빈 조건의 불필요 정지 검사."""
import unittest
from yongam_pedestrian_guard import CrossingGuard,OcclusionApproach,RetreatGuard,RapidRetreatGuard


def target(y):
    return dict(id=1,lo=[-21.,y-.2,.3],hi=[-20.6,y+.2,1.1],vx=0.,vy=1.2,hits=8,age_s=0.,observed=True)


class Tests(unittest.TestCase):
    def test_shorter_return_confirmation_still_requires_observed_sidewalk(self):
        g=RapidRetreatGuard(clear_hold_s=.2);ego=dict(x=-12.,speed=5.)
        g.update(0.,ego,[target(-3.8)]);g.update(.5,ego,[target(-2.8)]);g.update(.8,ego,[target(-1.8)])
        g.update(1.4,ego,[dict(target(-3.),vy=-2.)])
        self.assertTrue(g.update(2.,ego,[])['stop'])
        self.assertTrue(g.update(2.5,ego,[dict(target(-6.5),vy=-2.)])['stop'])
        self.assertTrue(g.update(2.8,ego,[dict(target(-7.2),vy=-2.)])['stop'])
        self.assertFalse(g.update(3.01,ego,[dict(target(-7.2),vy=0.)])['stop'])

    def test_return_confirmation_cannot_be_disabled(self):
        with self.assertRaises(ValueError):RapidRetreatGuard(clear_hold_s=0.)

    def test_late_visible_crossing_does_not_wait_for_velocity_fit(self):
        g=RapidRetreatGuard();ego=dict(x=-12.,speed=5.)
        self.assertFalse(g.update(0.,ego,[dict(target(-2.8),hits=1,vy=0.)])['stop'])
        self.assertTrue(g.update(.3,ego,[dict(target(-2.2),hits=2,vy=0.)])['stop'])
        self.assertTrue(g.update(2.,ego,[])['stop'])

    def test_car_fragment_moving_along_road_is_not_lateral_crossing(self):
        g=RapidRetreatGuard();ego=dict(x=-12.,speed=5.)
        g.update(0.,ego,[dict(target(-2.8),hits=1,vy=0.)])
        t=dict(target(-2.2),lo=[-23.,-2.4,.3],hi=[-22.6,-2.,1.1],hits=2,vy=0.)
        self.assertFalse(g.update(.3,ego,[t])['stop'])

    def test_late_first_observation_inside_corridor_stops_for_occupancy(self):
        g=RapidRetreatGuard();ego=dict(x=-13.,speed=4.)
        g.update(0.,ego,[dict(target(-2.4),hits=1,vy=0.)])
        self.assertTrue(g.update(.2,ego,[dict(target(-2.2),hits=2,vy=0.)])['stop'])

    def test_crossing_stops_and_missing_does_not_release(self):
        g=CrossingGuard();ego=dict(x=-12.,speed=2.)
        self.assertFalse(g.update(0.,ego,[target(-3.8)])['stop'])
        self.assertTrue(g.update(.5,ego,[target(-3.1)])['stop'])
        self.assertTrue(g.update(2.,ego,[])['stop'])

    def test_observed_clear_crossing_releases(self):
        g=CrossingGuard();ego=dict(x=-12.,speed=2.)
        g.update(0.,ego,[target(-3.8)]);g.update(.5,ego,[target(-3.1)])
        self.assertTrue(g.update(4.,ego,[target(1.)])['stop'])
        self.assertFalse(g.update(4.7,ego,[target(1.4)])['stop'])

    def test_parked_object_slows_but_does_not_stop(self):
        t=dict(target(-4.9),lo=[-24.,-6.,.4],hi=[-20.,-3.9,1.5],vx=0.,vy=0.)
        ego=dict(x=-12.,speed=3.);g=CrossingGuard();p=OcclusionApproach()
        for i in range(10):
            self.assertFalse(g.update(i*.1,ego,[t])['stop'])
            self.assertEqual(p.update(i*.1,ego,[t],4.)['target_m_s'],2.5)

    def test_empty_scene_keeps_free_speed(self):
        self.assertEqual(OcclusionApproach().update(0.,dict(x=-12.,speed=3.),[],4.)['target_m_s'],4.)

    def test_retreat_requires_observed_original_sidewalk(self):
        g=RetreatGuard();ego=dict(x=-12.,speed=5.)
        g.update(0.,ego,[target(-3.8)]);g.update(.5,ego,[target(-3.1)])
        g.update(.8,ego,[target(-1.8)])
        t=dict(target(-3.),vy=-2.)
        self.assertTrue(g.update(1.4,ego,[t])['retreat_observed'])
        self.assertTrue(g.update(2.,ego,[])['stop'])
        self.assertTrue(g.update(2.5,ego,[dict(target(-6.5),vy=-2.)])['stop'])
        self.assertTrue(g.update(2.8,ego,[dict(target(-7.2),vy=-2.)])['return_observed'])
        self.assertFalse(g.update(3.5,ego,[dict(target(-7.2),vy=0.)])['stop'])

    def test_opposite_side_is_not_original_sidewalk(self):
        g=RetreatGuard();ego=dict(x=-12.,speed=5.)
        g.update(0.,ego,[target(-3.8)]);g.update(.5,ego,[target(-3.1)])
        self.assertTrue(g.update(4.,ego,[target(1.)])['stop'])
        self.assertTrue(g.update(5.,ego,[target(2.)])['stop'])
        self.assertFalse(g.passed)

    def test_prediction_cannot_start_new_pedestrian_stop(self):
        g=RetreatGuard();ego=dict(x=-12.,speed=3.)
        g.update(0.,ego,[target(-3.8)])
        self.assertFalse(g.update(.5,ego,[dict(target(-3.1),observed=False)])['stop'])

    def test_large_object_fragment_is_not_new_pedestrian(self):
        g=RetreatGuard();ego=dict(x=-12.,speed=3.)
        large=dict(target(-4.),lo=[-23.,-5.,.3],hi=[-19.,-3.,1.5])
        g.update(0.,ego,[large])
        self.assertFalse(g.update(.5,ego,[target(-3.1)])['stop'])

    def test_fragment_starting_inside_ego_lane_is_not_roadside_entry(self):
        g=RetreatGuard();ego=dict(x=-12.,speed=3.)
        g.update(0.,ego,[target(-1.8)])
        self.assertFalse(g.update(.5,ego,[target(-1.2)])['stop'])

    def test_first_sparse_observation_preserves_roadside_origin(self):
        g=RetreatGuard();ego=dict(x=-12.,speed=5.)
        g.update(0.,ego,[dict(target(-3.8),hits=1,vy=0.)])
        g.update(.3,ego,[dict(target(-3.2),hits=2,vy=0.)])
        self.assertTrue(g.update(.5,ego,[dict(target(-2.8),hits=3,vy=2.)])['stop'])


if __name__=='__main__':unittest.main()
