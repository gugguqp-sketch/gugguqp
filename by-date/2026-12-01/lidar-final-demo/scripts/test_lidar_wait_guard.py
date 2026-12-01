"""관측 누락이나 지연을 출발 허가로 오해하지 않는지 확인."""
import unittest
from lidar_wait_guard import evaluate


class Tests(unittest.TestCase):
    def test_wait_for_object(self):
        result=evaluate([dict(id=1,confirmed=True,xy=[20,-3])],.1)
        self.assertEqual(result['state'],'WAIT')
        self.assertEqual(result['track_ids'],[1])

    def test_missing_is_not_clear(self):
        for age in (.1,1):
            self.assertFalse(evaluate([],age)['permit_entry'])


if __name__=='__main__':unittest.main()
