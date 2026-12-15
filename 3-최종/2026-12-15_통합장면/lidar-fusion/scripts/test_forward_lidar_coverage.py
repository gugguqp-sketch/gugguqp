import unittest

from forward_lidar_coverage import ForwardLidarCoverage, POINT, remove_forward_returns


def cloud(*points):
    return b''.join(POINT.pack(x, y, 0., 1.) for x, y in points for _ in range(8))


class ForwardLidarCoverageTest(unittest.TestCase):
    def test_side_packet_does_not_refresh_front_and_clear_needs_hold(self):
        sensor = ForwardLidarCoverage()
        front = cloud((8, -4), (8, 0), (8, 4))
        sensor.observe(1., 0., front)
        self.assertTrue(sensor.evaluate(1., 0.)['recovering'])
        self.assertTrue(sensor.evaluate(1.1, .2)['ready'])
        sensor.observe(1.2, .3, cloud((-8, 0), (3, 12)))
        self.assertEqual(set(sensor.evaluate(1.2, .3)['missing']), {'left', 'center', 'right'})
        sensor.observe(1.3, .4, front)
        self.assertFalse(sensor.evaluate(1.3, .4)['ready'])
        self.assertTrue(sensor.evaluate(1.4, .5)['ready'])

    def test_travel_limit_applies_before_time_limit(self):
        sensor = ForwardLidarCoverage()
        sensor.observe(1., 0., cloud((8, -4), (8, 0), (8, 4)))
        self.assertFalse(sensor.evaluate(1.1, .70)['ready'])
        self.assertEqual(len(sensor.evaluate(1.1, .70)['missing']), 3)

    def test_fault_preserves_non_forward_returns(self):
        self.assertEqual(remove_forward_returns(cloud((8, -4), (8, 0), (-8, 0), (3, 12))),
                         cloud((-8, 0), (3, 12)))
