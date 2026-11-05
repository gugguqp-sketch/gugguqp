"""초입 센서 양보 및 관측 통과 후 빠른 회전 재개 검사."""
from pathlib import Path
import unittest
import carla
from yongam_routes import build_route
from yongam_entry_guard import EntryGuard,FastTurnGuard,ResponsiveTurnGuard


def north_track(lo_y=-23.,hi_y=-20.):
    return dict(id=1,lo=[-2.7,lo_y,.4],hi=[-.6,hi_y,1.7],vx=0.,vy=8.,hits=6,age_s=0.,observed=True)


class Tests(unittest.TestCase):
    def test_configured_stop_line_keeps_bumper_before_crosswalk(self):
        g=EntryGuard(stop_front_y=20.3)
        self.assertGreater(g.update(0.,dict(x=1.65,y=26.,speed=3.),[north_track()],6.5)['target_m_s'],0.)
        r=g.update(1.,dict(x=1.65,y=22.7,speed=0.),[north_track()],6.5)
        self.assertEqual(r['target_m_s'],0.)
        self.assertFalse(r['allowed'])
        self.assertGreater(g.stop_front_y,20.05)

    def test_observation_timestamp_requires_measured_motion(self):
        g=EntryGuard();ego=dict(x=1.65,y=25.,speed=3.)
        g.update(0.,ego,[dict(north_track(),vy=0.)],6.5)
        self.assertIsNone(g.first_seen_at)
        g.update(.1,ego,[north_track()],6.5)
        self.assertAlmostEqual(g.first_seen_at,.1)
        self.assertEqual(g.first_seen_ego['speed'],3.)
        self.assertFalse(g.passed)

    def test_continues_approach_then_stops_at_entry(self):
        g=EntryGuard()
        a=g.update(0.,dict(x=1.65,y=30.,speed=3.),[north_track()],6.5)
        self.assertGreater(a['target_m_s'],3.)
        b=g.update(2.,dict(x=1.65,y=16.7,speed=0.),[north_track(-10.,-6.)],6.5)
        self.assertEqual(b['target_m_s'],0.)
        self.assertFalse(b['allowed'])

    def test_sensor_loss_alone_never_allows_entry(self):
        g=EntryGuard();ego=dict(x=1.65,y=16.7,speed=0.)
        g.update(0.,ego,[north_track()],6.5)
        self.assertFalse(g.update(5.,ego,[],6.5)['allowed'])

    def test_observed_passage_allows_after_clear(self):
        g=EntryGuard();ego=dict(x=1.65,y=16.7,speed=0.)
        g.update(0.,ego,[north_track()],6.5)
        self.assertFalse(g.update(4.,ego,[north_track(16.,20.)],6.5)['allowed'])
        self.assertTrue(g.update(4.4,ego,[north_track(20.,24.)],6.5)['allowed'])

    def test_continuous_motion_reconnects_fragment_id(self):
        g=EntryGuard();ego=dict(x=1.65,y=16.7,speed=0.)
        g.update(0.,ego,[north_track()],6.5)
        g.update(4.,ego,[north_track(4.,8.)],6.5)
        changed=dict(north_track(20.,24.),id=2)
        self.assertFalse(g.update(6.,ego,[changed],6.5)['allowed'])
        self.assertTrue(g.update(6.4,ego,[changed],6.5)['allowed'])

    def test_fast_turn_releases_after_actual_route_clear(self):
        m=carla.Map('yongam',Path(__file__).resolve().parents[1].joinpath('maps/yongam-v1/yongam_map.xodr').read_text())
        r=build_route(m,'A');index=min(range(len(r)),key=lambda i:abs(r[i]['y']-12.))
        ego=dict(x=1.65,y=12.,speed=1.7);g=FastTurnGuard()
        t=dict(id=1,lo=[-1.15,16.,.4],hi=[-.35,18.,1.8],vx=0.,vy=-4.,hits=6,age_s=0.,observed=True)
        self.assertTrue(g.update(0.,ego,[t],r,index,2.2)['stop'])
        passed=dict(t,lo=[-1.15,-5.,.4],hi=[-.35,-3.,1.8])
        self.assertTrue(g.update(4.,ego,[passed],r,index,2.2)['stop'])
        self.assertFalse(g.update(4.4,ego,[passed],r,index,2.2)['stop'])

    def test_responsive_guard_does_not_resume_on_lost_track(self):
        m=carla.Map('yongam',Path(__file__).resolve().parents[1].joinpath('maps/yongam-v1/yongam_map.xodr').read_text())
        r=build_route(m,'A');index=min(range(len(r)),key=lambda i:abs(r[i]['y']-12.))
        ego=dict(x=1.65,y=12.,speed=0.);g=ResponsiveTurnGuard()
        t=dict(id=1,lo=[-1.15,16.,.4],hi=[-.35,18.,1.8],vx=0.,vy=-4.,hits=6,age_s=0.,observed=True)
        self.assertTrue(g.update(0.,ego,[t],r,index,2.2)['stop'])
        self.assertTrue(g.update(4.,ego,[],r,index,2.2)['stop'])
        passed=dict(t,lo=[-1.15,5.,.4],hi=[-.35,7.,1.8])
        self.assertTrue(g.update(4.1,ego,[passed],r,index,2.2)['stop'])
        self.assertFalse(g.update(4.4,ego,[passed],r,index,2.2)['stop'])


if __name__=='__main__':unittest.main()
