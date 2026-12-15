"""실제 주행에서 나온 이상점 제거 후 빈 차선 후보의 처리."""
import json
from pathlib import Path
import unittest
from yongam_camera_lane import CameraLaneKeeper


class RejectedLanePoints(unittest.TestCase):
    def keeper(self):
        p = Path(__file__).resolve().parents[1]/'configs/yongam/complete-signal-flow-fast-v12-cross-camera.json'
        return CameraLaneKeeper(json.loads(p.read_text())['camera_lane'], 2.875, -1.386, 70.)

    def test_all_outliers_return_no_lane_without_crashing(self):
        points = [(4., -1.), (5., 1.), (6., 1.), (7., -1.)]
        self.assertIsNone(self.keeper().lane_center(points, []))

    def test_valid_other_boundary_remains_available(self):
        points = [(4., -1.), (5., 1.), (6., 1.), (7., -1.)]
        white = [(float(x), 1.65) for x in range(4, 10)]
        center = self.keeper().lane_center(points, white)
        self.assertIsNotNone(center)
        self.assertAlmostEqual(center[0], 0.)
        self.assertEqual(center[2], ['white'])


if __name__ == '__main__':
    unittest.main()
