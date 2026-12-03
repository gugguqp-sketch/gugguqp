import unittest
from crossroad_policy import CrossroadPolicy
class Tests(unittest.TestCase):
 def pair(self):return CrossroadPolicy('A',dict(x=-20,y=0,yaw=0)),CrossroadPolicy('B',dict(x=0,y=-20,yaw=90))
 def test_handshake_and_release(self):
  a,b=self.pair();ma,mb=a.message(0),b.message(0)
  a.step(0,True,False,mb);b.step(0,True,False,ma)
  ma,mb=a.message(.1),b.message(.1)
  self.assertEqual(a.step(.1,True,False,mb),'STOPPED');self.assertEqual(b.step(.1,True,False,ma),'YIELD')
  self.assertEqual(a.step(.2,True,False,b.message(.2)),'GO')
  self.assertEqual(b.step(.2,True,False,a.message(.2)),'YIELD')
  a.step(.3,False,True,b.message(.3));self.assertEqual(b.step(.3,True,False,a.message(.3)),'GO')
 def test_missing_and_stale(self):
  a,b=self.pair()
  with self.assertRaises(RuntimeError):a.step(1,False,False,b.message(0))
  with self.assertRaises(RuntimeError):a.step(1,False,False,None)
 def test_earlier_stop(self):
  a,b=self.pair();a.ready_at=3;a.phase='STOPPED';b.ready_at=1;b.phase='STOPPED'
  a.step(3,True,False,b.message(3));self.assertEqual(a.phase,'YIELD')
 def test_name_does_not_choose_winner(self):
  a,b=self.pair();a.name='Z';b.name='A';a.ready_at=b.ready_at=0;a.phase=b.phase='STOPPED'
  b.step(.1,True,False,a.message(.1));self.assertEqual(b.phase,'YIELD')
if __name__=='__main__':unittest.main()
