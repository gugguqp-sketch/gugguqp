"""라이다 후보 기반 추종의 위험/비위험 조건 회귀 검사. 서버 불필요."""
import unittest
import struct
import carla
from yongam_lidar_follow import speed_decision,groups,world_points,WestLidar


def candidate(y0,y1,vx=-1.,vy=0.,rear=-20.):
    return dict(id=1,lo=[rear-4.,y0,.4],hi=[rear,y1,1.8],vx=vx,vy=vy,hits=6,age_s=0.)


class Tests(unittest.TestCase):
    def test_staggered_tracking_keeps_ten_hz_and_every_scan(self):
        sensors=[WestLidar(phase_delay_s=k/30) for k in range(3)];updates=[[] for _ in sensors]
        for i in range(30):
            for k,s in enumerate(sensors):
                if s.ingest_points(i/30,[]):updates[k].append(i)
        self.assertEqual([u[0] for u in updates],[0,1,2])
        self.assertTrue(all(len(u)==10 for u in updates))
        self.assertTrue(all(s.frames==30 for s in sensors))

    def test_stationary_edge_rejects_apparent_motion_from_changing_point_extent(self):
        default = WestLidar()
        coherent = WestLidar(require_edge_motion=True)
        moving = WestLidar(require_edge_motion=True)
        for i in range(6):
            partial = [(-10. + x*.1, -4. - y*.15, 1.) for x in range(3) for y in range(3+2*i)]
            genuine = [(-10. + x*.1, -4. + i*.2 - y*.15, 1.) for x in range(3) for y in range(3)]
            default.ingest_points(i*.2, partial)
            coherent.ingest_points(i*.2, partial)
            moving.ingest_points(i*.2, genuine)
        self.assertLess(default.tracks[0]['vy'], -.5)
        self.assertAlmostEqual(coherent.tracks[0]['vy'], 0.)
        self.assertAlmostEqual(moving.tracks[0]['vy'], 1.)

    def test_parked_outer_lane_does_not_force_brake(self):
        d=speed_decision(dict(x=-10.,speed=3.),[candidate(-6.03,-3.87,vx=0.)],4.)
        self.assertEqual(d['target_m_s'],4.)

    def test_lateral_movement_predicts_encroachment(self):
        stationary=candidate(-5.8,-3.6)
        moving=dict(stationary,vy=.8)
        ego=dict(x=-10.,speed=3.)
        self.assertEqual(speed_decision(ego,[stationary],4.)['target_m_s'],4.)
        self.assertLess(speed_decision(ego,[moving],4.)['target_m_s'],4.)

    def test_more_space_allows_reacceleration(self):
        ego=dict(x=-10.,speed=2.)
        near=speed_decision(ego,[candidate(-2.7,-.6,rear=-18.)],4.)
        far=speed_decision(ego,[candidate(-2.7,-.6,rear=-24.)],4.)
        self.assertLess(near['target_m_s'],far['target_m_s'])

    def test_small_observation_gap_does_not_clear_track(self):
        ego=dict(x=-10.,speed=2.)
        track=candidate(-2.7,-.6,rear=-17.)
        self.assertLess(speed_decision(ego,[dict(track,age_s=.4)],4.)['target_m_s'],4.)

    def test_separated_reflections_stay_separate(self):
        pts=[(x,-2.,1.) for x in (-10.,-10.1,-10.2,-10.3,-20.,-20.1,-20.2,-20.3)]
        self.assertEqual(len(groups(pts)),2)

    def test_side_returns_not_removed_as_ego(self):
        raw=struct.pack('<ffff',0.,2.2,-1.,1.)+struct.pack('<ffff',2.2,0.,-1.,1.)
        pts=world_points(carla.Transform(carla.Location(z=2.2)),raw,roi=(-5,5,-5,5))
        self.assertEqual(len(pts),1)
        self.assertAlmostEqual(pts[0][1],2.2)

    def test_shared_decode_preserves_tracking_results(self):
        independent=WestLidar();shared=WestLidar();tr=carla.Transform(carla.Location(z=2.2))
        for i in range(7):
            pts=[(-10.-i*.1+j*.03,-4.+j*.02,-1.,.8) for j in range(7)]+[(5.,10.,-1.,.8)]
            raw=b''.join(struct.pack('<ffff',*p) for p in pts)
            independent.ingest(i*.1,tr,raw)
            shared.ingest_points(i*.1,world_points(tr,raw,(-160.,160.,-180.,110.)))
            self.assertEqual(independent.tracks,shared.tracks)

    def test_lowered_road_uses_relative_height(self):
        tr=carla.Transform(carla.Location(x=-75,y=-70,z=.2))
        raw=struct.pack('<ffff',10.,0.,-1.,.8)
        self.assertEqual(world_points(tr,raw,(-160,160,-180,110)),[])
        pts=world_points(tr,raw,(-160,160,-180,110),ground_z=-2.)
        self.assertEqual(len(pts),1);self.assertAlmostEqual(pts[0][2],-.8)


class NorthExtentTests(unittest.TestCase):
    def test_longitudinal_vehicle_scan_window_is_not_dropped(self):
        from yongam_lidar_follow import groups
        points=[(-1.8+x*.2,-20.+y*.3,1.) for x in range(4) for y in range(21)]
        self.assertEqual(groups(points),[])
        self.assertEqual(len(groups(points,max_y_extent=7.)),1)

    def test_long_wall_is_still_rejected(self):
        from yongam_lidar_follow import groups
        points=[(-1.8+x*.2,-20.+y*.3,1.) for x in range(4) for y in range(40)]
        self.assertEqual(groups(points,max_y_extent=7.),[])


if __name__=='__main__':unittest.main()
