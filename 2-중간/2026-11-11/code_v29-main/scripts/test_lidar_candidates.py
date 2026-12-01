"""일반 LiDAR 입력의 경계 조건을 검증한다."""
import struct
import unittest
from lidar_candidates import candidates


def packet(points):
    return b''.join(struct.pack('<ffff', *p, 1) for p in points)


class CandidateTests(unittest.TestCase):
    def test_two_separate_objects_and_ground(self):
        raw = packet([(10+i*.1, 0, -1) for i in range(4)] +
                     [(20+i*.1, 4, -1) for i in range(4)] +
                     [(5+i, 0, -2.2) for i in range(20)])
        found = candidates([raw])
        self.assertEqual(len(found), 2)
        self.assertEqual([x['point_count'] for x in found], [4, 4])

    def test_partial_packets_need_accumulation(self):
        packets = [packet([(10+i*.1, 0, -1)]) for i in range(3)]
        self.assertEqual(candidates(packets[:1]), [])
        self.assertEqual(len(candidates(packets)), 1)

    def test_invalid_and_ego_returns(self):
        self.assertEqual(candidates([packet([(float('nan'),0,0), (0,0,-1), (46,0,-1)])]), [])
        with self.assertRaises(ValueError):
            candidates([b'bad'])

    def test_negative_coordinate_neighbors(self):
        self.assertEqual(len(candidates([packet([(-10,-.1,-1),(-10,0,-1),(-10,.1,-1)])])), 1)


if __name__ == '__main__':
    unittest.main()
