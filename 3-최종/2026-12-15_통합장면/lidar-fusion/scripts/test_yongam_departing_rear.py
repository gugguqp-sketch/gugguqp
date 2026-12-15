"""진행 중 뒤 물체가 옆으로 빠져나오는 관측을 정지 근거로 구분한다."""
import unittest
from yongam_flow_guard import FlowTurnGuard
from test_yongam_flow_guard import left_turn_route, nearest, track


class DepartingRear(unittest.TestCase):
    def decision(self, vx, option=True):
        route=left_turn_route()
        cfg=dict(turn_emergency_min_m=8.,turn_emergency_time_s=1.,track_speed_cap_m_s=30.)
        if option:cfg['turn_rear_departure_m_s']=.5
        guard=FlowTurnGuard(cfg)
        ego=dict(x=1.65,y=20.,yaw=-90.,speed=4.5)
        candidate=track(12,1.65,34.,vx,-23.,half=(.4,1.))
        return guard.update(1.,ego,[candidate],route,nearest(route,ego['x'],ego['y']),6.5)

    def test_observed_left_motion_triggers_emergency(self):
        self.assertTrue(self.decision(-1.)['emergency'])

    def test_straight_same_lane_rear_does_not_trigger_side_emergency(self):
        self.assertFalse(self.decision(0.)['emergency'])

    def test_old_configuration_keeps_old_classification(self):
        self.assertFalse(self.decision(-1.,False)['emergency'])


class ApproachingMotionFilter(unittest.TestCase):
    def test_slow_noisy_roadside_motion_is_not_remembered_as_overtaker(self):
        guard=FlowTurnGuard(dict(turn_threat_min_m_s=2.))
        curb=track(3,-3.8,20.,0.,-1.4,half=(.1,.1))
        self.assertEqual(guard._remember(1.,dict(x=1.65,y=15.),[curb]),[])

    def test_high_speed_observed_candidate_is_kept(self):
        guard=FlowTurnGuard(dict(turn_threat_min_m_s=2.))
        moving=track(3,-1.2,30.,-1.,-23.,half=(.4,1.))
        self.assertEqual([x['id']for x in guard._remember(1.,dict(x=1.65,y=15.),[moving])],[3])

    def test_default_keeps_previous_slow_motion_threshold(self):
        guard=FlowTurnGuard()
        moving=track(3,-1.2,30.,0.,-1.4,half=(.4,1.))
        self.assertEqual(len(guard._remember(1.,dict(x=1.65,y=15.),[moving])),1)


class CroppedBoundaryMotion(unittest.TestCase):
    def guard(self):
        g=FlowTurnGuard(dict(turn_roi_x_bounds_m=[-8.,8.],turn_roi_boundary_plane_m=.02));g.full_stop_at=1.;g.resume_at=2.
        return g

    def test_boundary_wall_keeps_occupancy_without_apparent_motion(self):
        wall=track(115,-7.99999,-16.4,0.,7.4,half=(.000004,1.95),hits=4)
        filtered=self.guard()._live_tracks([wall])[0]
        self.assertEqual((filtered['vx'],filtered['vy']),(0.,0.))
        self.assertEqual((filtered['lo'],filtered['hi']),(wall['lo'],wall['hi']))
        self.assertEqual(wall['vy'],7.4)

    def test_fast_inside_candidate_keeps_measured_motion(self):
        moving=track(96,-1.6,25.,-1.,-23.,half=(.4,1.))
        filtered=self.guard()._live_tracks([moving])[0]
        self.assertEqual((filtered['vx'],filtered['vy']),(-1.,-23.))

    def test_no_relaxation_before_emergency_and_confirmed_clearance(self):
        wall=track(115,-7.99999,-16.4,0.,7.4,half=(.000004,1.95),hits=4)
        g=self.guard();g.resume_at=.5
        self.assertEqual(g._live_tracks([wall])[0]['vy'],7.4)

    def test_old_configuration_does_not_change_boundary_motion(self):
        wall=track(115,-7.99999,-16.4,0.,7.4,half=(.000004,1.95),hits=4)
        self.assertEqual(FlowTurnGuard()._live_tracks([wall])[0]['vy'],7.4)


if __name__ == '__main__':unittest.main()
