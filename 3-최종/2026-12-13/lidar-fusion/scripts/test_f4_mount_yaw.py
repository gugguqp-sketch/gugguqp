"""창과 서버 없이 LiDAR 장착 방향에 독립적인 자기 차체 제외를 확인한다."""
import struct
import unittest

import carla

from yongam_lidar_follow import world_points


class MountTest(unittest.TestCase):
    def test_car_mask_stays_in_vehicle_axes(self):
        roi = (-10, 10, -10, 10)
        car_returns = [(2.1, .72, .74), (-2.35, -.65, .85), (.14, 1.8, .75)]
        for yaw in (0, 120, 240):
            mount = carla.Transform(carla.Location(z=2.2), carla.Rotation(yaw=yaw))
            inverse = mount.get_inverse_matrix()
            raw = bytearray()
            for a, b, c in car_returns:
                xyz = [a*m[0]+b*m[1]+c*m[2]+m[3] for m in inverse[:3]]
                raw.extend(struct.pack('<ffff', *xyz, 1.))
            points = world_points(mount, raw, roi, mount_yaw_deg=yaw)
            self.assertEqual(len(points), 1)
            for actual, expected in zip(points[0], car_returns[2]):
                self.assertAlmostEqual(actual, expected, places=5)


if __name__ == '__main__':
    unittest.main()
