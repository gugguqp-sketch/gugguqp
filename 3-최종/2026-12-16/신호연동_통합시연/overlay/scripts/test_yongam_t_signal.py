"""신호의 상충 방지·정지선 제한·기존 위험 제동 보존을 서버 없이 검사."""
import unittest
import carla
from yongam_t_signal import TSignal


class Light:
    def set_state(self,value):self.state=value
    def get_state(self):return self.state


class SignalTest(unittest.TestCase):
    def setUp(self):
        s=self.signal=TSignal.__new__(TSignal)
        s.cfg=dict(stopped_hold_s=2.,cross_yellow_s=2.,all_red_s=1.)
        s.low=None;s.transition=None;s.stage=None;s.stop_x=-110.3;s.events=[];s.rows=[]
        s.lights={sid:Light() for sid in ('91001','91002','91003')}
        s._set('CROSS_GREEN',0.)
        self.state=dict(pose=dict(x=-100.,y=-1.65,yaw=180.),speed=0.)
        self.poly=[(-102.4,-2.),(-97.6,-1.)]
        self.road=dict(road_id=4,s=89.7)

    def test_red_holds_and_sequence_has_clearance(self):
        s=self.signal
        for t in (0.,1.9):s.update(t,self.state,self.poly)
        self.assertEqual(s.stage,'CROSS_GREEN')
        s.update(2.1,self.state,self.poly);self.assertEqual(s.stage,'CROSS_YELLOW')
        self.assertEqual(s.lights['91001'].get_state(),carla.TrafficLightState.Red)
        s.update(4.2,self.state,self.poly);self.assertEqual(s.stage,'ALL_RED')
        self.assertTrue(all(a.get_state()==carla.TrafficLightState.Red for a in s.lights.values()))
        s.update(5.3,self.state,self.poly);self.assertEqual(s.stage,'EGO_GREEN')
        self.assertTrue(all(s.lights[k].get_state()==carla.TrafficLightState.Red for k in ('91002','91003')))

    def test_moving_resets_stop_confirmation(self):
        s=self.signal;s.update(0.,self.state,self.poly)
        s.update(1.,dict(self.state,speed=.5),self.poly)
        s.update(2.,self.state,self.poly);s.update(3.,self.state,self.poly)
        self.assertEqual(s.stage,'CROSS_GREEN')

    def test_all_red_waits_for_cross_traffic_to_clear(self):
        s=self.signal
        s.update(0.,self.state,self.poly)
        s.update(2.1,self.state,self.poly)
        s.update(4.2,self.state,self.poly)
        s.update(9.,self.state,self.poly,cross_clear=False)
        self.assertEqual(s.stage,'ALL_RED')
        self.assertTrue(all(a.get_state()==carla.TrafficLightState.Red for a in s.lights.values()))
        s.update(9.1,self.state,self.poly,cross_clear=True)
        self.assertEqual(s.stage,'EGO_GREEN')

    def test_red_line_braking_and_violation(self):
        s=self.signal
        cap,*_=s.limit(0.,'A',self.state,self.road,self.poly,6.5)
        self.assertGreater(cap,0.);self.assertLess(cap,6.5)
        cap,*_=s.limit(1.,'A',self.state,self.road,[(-109.,-1.)],6.5)
        self.assertEqual(cap,0.)
        with self.assertRaises(RuntimeError):s.limit(2.,'A',self.state,self.road,[(-111.,-1.)],6.5)

    def test_green_preserves_lidar_stop(self):
        s=self.signal;s._set('EGO_GREEN',5.)
        cap,*_=s.limit(6.,'A',self.state,self.road,self.poly,0.)
        self.assertEqual(cap,0.)


if __name__=='__main__':unittest.main()
