"""고속 물체의 관측 연결과 초기 속도 미확정 처리를 검증한다."""
import unittest
from yongam_lidar_follow import WestLidar


def cloud(x, y):
    return [(x+dx, y+dy, z) for dx in (-.3, 0., .3)
            for dy in (-.9, -.6, -.3, 0., .3, .6, .9) for z in (.5, 1.)]


class FastMotorcycleTracking(unittest.TestCase):
    def perception(self):
        p = WestLidar(roi=(-8., 8., -55., 50.), max_velocity=30.,
                      merge_gap=.9, bootstrap_association=False,
                      max_group_y_m=6.5)
        p.tracker.gate = 3.2
        return p

    def test_fast_approach_keeps_identity_and_estimates_speed(self):
        p = self.perception()
        ids = []
        for i in range(12):
            p.ingest_points(i*.1, cloud(1.65, 42.-22.*i*.1))
            observed = [t for t in p.tracks if t['observed']]
            self.assertEqual(len(observed), 1)
            ids.append(observed[0]['id'])
        self.assertEqual(len(set(ids)), 1)
        t = next(t for t in p.tracks if t['observed'])
        self.assertTrue(t['velocity_confirmed'])
        self.assertAlmostEqual(t['vy'], -22., delta=.5)

    def test_initial_association_velocity_is_not_control_velocity(self):
        p = self.perception()
        for i in range(3):
            p.ingest_points(i*.1, cloud(1.65, 42.-22.*i*.1))
            t = next(t for t in p.tracks if t['observed'])
            self.assertFalse(t['velocity_confirmed'])
            self.assertEqual((t['vx'], t['vy']), (0., 0.))

    def test_separated_static_returns_do_not_inherit_fast_motion(self):
        p = self.perception()
        for i in range(12):
            p.ingest_points(i*.1, cloud(1.65, 42.-22.*i*.1)+cloud(-6., 29.))
        tracks = [t for t in p.tracks if t['observed']]
        self.assertEqual(len(tracks), 2)
        static = min(tracks, key=lambda t: t['lo'][0])
        self.assertAlmostEqual(static['vy'], 0., delta=.01)


if __name__ == '__main__':
    unittest.main()
