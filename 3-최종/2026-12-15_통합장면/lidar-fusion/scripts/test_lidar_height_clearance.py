"""차량 자체 반사와 경사로 절대 높이 때문에 생기는 오판을 확인한다."""

import unittest

from lidar_height_clearance import gate_opening, observe


def sample(beam_height, grade=-.1):
    road = [(float(x) + step*.02, lateral, grade*(x+step*.02))
            for x in range(3, 15) for step in range(12) for lateral in (-.5, .5)]
    bonnet = [(1.4, side*.07, .95) for side in range(-12, 13)]
    bar = [(9.0 + step*.015, side*.07, grade*(9.0+step*.015)+beam_height+step*.02)
           for step in range(4) for side in range(-12, 13)]
    return road + bonnet + bar


class HeightClearanceTest(unittest.TestCase):
    def test_ramp_height_and_vehicle_self_returns(self):
        for measured in (1.17, 2.12):
            with self.subTest(measured=measured):
                observed = observe(sample(measured), 1.72, 2.4, .99, inclined=True)
                self.assertAlmostEqual(observed.beam_z-observed.road_z, measured, delta=.04)
                self.assertAlmostEqual(observed.beam_distance, 9.0, delta=.06)
                self.assertAlmostEqual(observed.road_grade, -.1, delta=.01)

    def test_no_observation_cannot_give_clearance(self):
        observed = observe([], 1.72, 2.4, .99, inclined=True)
        self.assertIsNone(observed.beam_z)
        self.assertIsNone(observed.road_z)

    def test_gate_observation_distinguishes_blocking_returns_and_clear_rays(self):
        sensor = (0, 0, 1.72)
        gate_distance = 5
        # 봉이 막고 있을 때에는 봉보다 앞에서 끝나는 광선만 있다.
        closed = [(4.9, lateral, 1.04) for lateral in (-.8, -.4, 0, .4, .8)]
        self.assertEqual(gate_opening(closed, sensor, gate_distance, 0), (5, [0, 0, 0, 0]))

        # 봉이 오른 뒤에는 좌우의 서로 다른 두 높이 구역 뒤에서 반사된다.
        backdrop = [(10, 2*lateral, 2*height-sensor[2])
                    for lateral in (-.4, -.3, .3, .4) for height in (1.12, 1.40)]
        self.assertEqual(gate_opening(backdrop, sensor, gate_distance, 0), (0, [2, 2, 2, 2]))
        self.assertEqual(gate_opening([], sensor, gate_distance, 0), (0, [0, 0, 0, 0]))


if __name__ == '__main__':
    unittest.main()
