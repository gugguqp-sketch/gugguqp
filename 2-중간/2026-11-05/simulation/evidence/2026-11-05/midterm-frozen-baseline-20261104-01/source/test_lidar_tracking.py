"""물체 추적의 관측 누락·대응 조건 검증."""
import unittest
from lidar_tracking import Tracker, merge_fragments


def detection(x,y=0):return dict(centroid_m=[x,y,0])


class Tests(unittest.TestCase):
    def test_merge_fragments_preserves_far_objects(self):
        def d(x):return dict(point_count=3,centroid_m=[x,0,0],bounds_min_m=[x-.1,-.1,-1],bounds_max_m=[x+.1,.1,0],nearest_return_m=x)
        merged=merge_fragments([d(10),d(11),d(20)])
        self.assertEqual(len(merged),2)
        self.assertEqual(merged[0]['point_count'],6)

    def test_motion_and_expiry(self):
        t=Tracker()
        for i in range(8):r=t.update(i*.2,[detection(10-i*.2)])
        self.assertEqual(r[0]['id'],1)
        self.assertTrue(r[0]['confirmed'])
        self.assertLess(r[0]['velocity'][0],-.8)
        r=t.update(1.6,[])
        self.assertFalse(r[0]['observed'])
        self.assertEqual(t.update(2.3,[]),[])

    def test_one_to_one(self):
        t=Tracker();t.update(0,[detection(10),detection(12)])
        r=t.update(.2,[detection(10.5)])
        self.assertEqual(sum(x['observed'] for x in r),1)
        with self.assertRaises(ValueError):t.update(.2,[])


if __name__=='__main__':unittest.main()
