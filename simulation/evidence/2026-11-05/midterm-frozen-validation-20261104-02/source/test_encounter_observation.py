"""서버 없이 관측 제한과 독립 제동 상태를 확인한다."""
import unittest
from encounter_observation import observe, Observation, EncounterStop


class Tests(unittest.TestCase):
    def test_range_and_no_hidden_data(self):
        o=observe(dict(x=0,y=0,yaw=0),dict(x=46,y=0,speed=.5),0)
        self.assertFalse(o.visible);self.assertIsNone(o.speed_m_s);self.assertIsNone(o.distance_m)

    def test_behind(self):
        self.assertFalse(observe(dict(x=0,y=0,yaw=0),dict(x=-2,y=0,speed=.5),0).visible)

    def test_detection_then_stop_hold(self):
        p=EncounterStop()
        self.assertEqual(p.step(0,.5,Observation(0,False,None,None)),'APPROACH')
        self.assertEqual(p.step(1,.5,Observation(1,True,40,.4)),'BRAKE')
        self.assertEqual(p.step(2,0,Observation(2,False,None,None)),'BRAKE')
        self.assertEqual(p.step(3.1,0,Observation(3.1,False,None,None)),'WAIT')
        self.assertEqual(p.approach_speed,.5)
        self.assertEqual(EncounterStop().phase,'APPROACH')

    def test_stale_stops(self):
        self.assertEqual(EncounterStop().step(2,.5,Observation(0,False,None,None)),'STALE_STOP')


if __name__=='__main__':unittest.main()
