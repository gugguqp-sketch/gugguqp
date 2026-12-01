"""선택 flow가 현재 추적 속도 제한을 실제로 사용하는지 검사."""
import unittest
from yongam_flow_guard import FlowTurnGuard, _speed_scales

class FlowCapConfiguration(unittest.TestCase):
    def candidate(self, speed):
        return dict(vx=0.,vy=-speed)
    def test_actual_30_cap_does_not_mark_20_as_clipped(self):
        guard=FlowTurnGuard(dict(track_speed_cap_m_s=30.))
        t=self.candidate(20.)
        self.assertFalse(guard._saturated(t))
        self.assertEqual(_speed_scales(t,30.),(1.,))
        self.assertEqual(guard._stop_distance(t),(20.,20.))
    def test_legacy_10_cap_retains_conservative_22_policy(self):
        guard=FlowTurnGuard(dict(track_speed_cap_m_s=10.))
        self.assertEqual(guard._stop_distance(self.candidate(10.)),(22.,20.))
    def test_assumed_speed_never_below_existing_estimate(self):
        guard=FlowTurnGuard(dict(track_speed_cap_m_s=30.))
        distance,speed=guard._stop_distance(self.candidate(30.))
        self.assertGreaterEqual(speed,30.)
        self.assertGreaterEqual(distance,32.)

class FlowPreentryYield(unittest.TestCase):
    def scenario(self, enabled):
        from test_yongam_flow_guard import left_turn_route,nearest,track
        route=left_turn_route();ego=dict(x=1.65,y=17.,yaw=-90.,speed=2.)
        t=track('rear',1.65,40.,0.,-6.,half=(.4,1.))
        guard=FlowTurnGuard(dict(turn_preentry_rear_yield=enabled))
        return guard,ego,t,route,nearest(route,1.65,17.)
    def test_waits_before_crossing_lane_for_closing_rear(self):
        g,e,t,r,i=self.scenario(True)
        s=g.update(0.,e,[t],r,i,4.)
        self.assertTrue(s['stop']);self.assertIn('진입 전',s['reason'])
    def test_observed_stopped_candidate_does_not_immediately_release(self):
        g,e,t,r,i=self.scenario(True);g.update(0.,e,[t],r,i,4.)
        t=dict(t,vx=0.,vy=0.)
        self.assertTrue(g.update(.5,e,[t],r,i,4.)['stop'])
    def test_observed_passage_releases_after_confirmation(self):
        from test_yongam_flow_guard import track
        g,e,t,r,i=self.scenario(True);g.update(0.,e,[t],r,i,4.)
        past=track('rear',1.65,10.,0.,-6.,half=(.4,1.))
        g.update(1.,e,[past],r,i,4.)
        self.assertFalse(g.update(1.4,e,[past],r,i,4.)['stop'])

if __name__=='__main__':unittest.main()
