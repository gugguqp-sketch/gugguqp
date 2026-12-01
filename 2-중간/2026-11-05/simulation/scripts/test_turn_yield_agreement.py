import unittest
from turn_yield_agreement import Offer,propose
class Tests(unittest.TestCase):
 def offer(self,name,wait,turn):return Offer(name,0,wait,.6 if wait else 0,.5,.04,turn)
 def test_both_compute_same(self):
  a=self.offer('X',True,'left');b=self.offer('Y',False,'right');self.assertEqual(propose(a,b,.1),'Y');self.assertEqual(propose(b,a,.1),'Y')
 def test_reversed_space_changes_order(self):
  a=self.offer('X',False,'left');b=self.offer('Y',True,'right');self.assertEqual(propose(a,b,.1),'X');self.assertEqual(propose(b,a,.1),'X')
 def test_no_safe_wait(self):self.assertIsNone(propose(self.offer('X',False,'left'),self.offer('Y',False,'right'),.1))
 def test_timeout(self):
  with self.assertRaises(ValueError):propose(self.offer('X',True,'left'),self.offer('Y',True,'right'),1)
if __name__=='__main__':unittest.main()
