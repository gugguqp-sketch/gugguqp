"""제한된 차로의 센서 통과 증거 검사."""
import unittest
from lidar_crossing_trial import PassageEvidence


def group(x):return dict(x=x,min_x=x-.2,max_x=x+.2,points=10)


class Tests(unittest.TestCase):
    def test_observed_passage(self):
        p=PassageEvidence()
        for i in range(30):r=p.update(i*.2,[group(215-i)])
        self.assertTrue(r)

    def test_disappearance_is_not_passage(self):
        p=PassageEvidence();p.update(0,[group(210)])
        self.assertFalse(p.update(2,[]))
        self.assertFalse(p.update(2.2,[group(190)]))

    def test_static_object_is_not_passage(self):
        p=PassageEvidence()
        for i in range(30):self.assertFalse(p.update(i*.2,[group(210)]))

    def test_conflict_region_still_occupied(self):
        p=PassageEvidence()
        for i in range(30):self.assertFalse(p.update(i*.2,[group(215-i),group(200)]))


if __name__=='__main__':unittest.main()
