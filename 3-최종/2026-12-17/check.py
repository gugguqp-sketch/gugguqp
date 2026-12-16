"""발표용 통합 코드의 경계 조건을 합성 입력으로 점검한다."""
import unittest
from types import SimpleNamespace
from paint_lanes import PaintLaneDetector
from yongam_market_control import LaneAssist
from yongam_snow_scene import SnowScanSupport
from lidar_snow_optics import reject_isolated_near_returns


class Questions(unittest.TestCase):
    def test_paint_left_right_both_none(self):
        for sides, expected in [([], 'none'), ([-1.7], 'one'), ([1.7], 'one'), ([-1.7, 1.7], 'both')]:
            with self.subTest(sides=sides):
                points = [(x/5, j/10, 0, .9 if j/10 in sides else .1)
                          for x in range(5, 101) for j in range(-40, 41)]
                result = PaintLaneDetector().update(0, points, (0, 0), dict(x=0, y=0, yaw=0))
                self.assertEqual(result['status'], expected)

    def test_market(self):
        def observation(offset, width=3.4):
            return dict(status='both', width_m=width, center=[[0, offset], [-18, offset]])
        for offset, width, target in [(.29, 3.4, .12), (-.29, 3.4, -.12), (.06, 3.4, 0),
                                      (.31, 3.4, 0), (.2, 4., 0)]:
            with self.subTest(offset=offset, width=width):
                a = LaneAssist(None, 0)
                for i in range(3):
                    a.observe(i*.1, observation(offset, width))
                    self.assertAlmostEqual(a.target, target if i == 2 else 0)
        a = LaneAssist(None, 0)
        for i, offset in enumerate([.2, -.2, .2]):
            a.observe(i*.1, observation(offset))
        self.assertEqual(a.kind, 'map')
        for i in range(3):
            a.observe(.3 + i*.1, observation(.2))
        self.assertEqual(a.kind, 'paint')
        a.observe(.6, dict(status='one'))
        self.assertEqual(a.kind, 'memory')
        a.step(.9, .05, 20, None, SimpleNamespace(rotation=SimpleNamespace(yaw=180)))
        self.assertEqual((a.kind, a.target), ('map', 0))

    def test_previous_sweeps(self):
        for history, expected in [([1., 1.], 1), ([1., .2], 0), ([.2, .2], 0)]:
            support = SnowScanSupport()
            for i, strength in enumerate(history + [.2]):
                kept = support.retain(3*i, [(4, 0, 1, strength, 4.12)])
            self.assertEqual(len(kept), expected)

    def test_near_return_optical_only(self):
        points = [(4, 0, 0, 1), (4, .04, 0, 1), (0, 5, 0, 1), (0, 9, 0, 1)]
        self.assertEqual(reject_isolated_near_returns(points, [True]*4), [True, True, False, True])


if __name__ == '__main__':
    unittest.main(verbosity=2)
