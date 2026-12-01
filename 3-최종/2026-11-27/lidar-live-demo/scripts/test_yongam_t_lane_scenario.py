"""T자 변경 경로의 실제 차체 여유와 적색 우회전 절차를 검사한다."""
import json
from pathlib import Path
import unittest
import carla
from yongam_complete_support import expand
from yongam_routes import build_route,build_cutin_route,rectangle,road_contains
from yongam_t_lane_scenario import LaneTSignal,right_path_clear
from t_junction_fixture import polygon_distance
from test_yongam_t_signal import Light

ROOT=Path(__file__).resolve().parents[1]

class RouteTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg=json.loads((ROOT/'configs/yongam/complete-signal-v18.json').read_text())
        cls.m=carla.Map('Tlane-test',(ROOT/cls.cfg['map_file']).read_text())
        cls.routes={}
        for name in ('A','B'):
            p=cls.cfg['vehicles'][name]
            base=build_route(cls.m,name,p['start_s'],end_s_override=p.get('end_s')) if name=='A' else build_cutin_route(cls.m,p['start_s'],p['end_s'],cls.cfg['merge_start_s'],cls.cfg['merge_end_s'])
            cls.routes[name]=expand(cls.m,name,base,parallel=cls.cfg['parallel_parking'],t_lane_scenario=cls.cfg['t_lane_scenario'])

    def test_correct_connectors_and_complete_body_on_road(self):
        for name,connector in [('A',201),('B',202)]:
            r=self.routes[name];ids={p['road_id'] for p in r}
            self.assertIn(connector,ids);self.assertNotIn(207,ids)
            for p in r:self.assertTrue(all(road_contains(self.m,*q) for q in rectangle(p,(2.4,1.082))))
        lane2=[p for p in self.routes['A'] if p['road_id']==4 and p['s']>99]
        self.assertTrue(lane2);self.assertTrue(all(p['y']<-4.8 for p in lane2))

    def test_slot_between_parked_car_and_stopped_B(self):
        r=[p for p in self.routes['A'] if p['road_id']==4 and p['s']>76]
        for lane,s in [(-1,96.),(-1,97.),(-2,self.cfg['parked_vehicles'][-1]['s'])]:
            t=self.m.get_waypoint_xodr(4,lane,s).transform
            other=rectangle(dict(x=t.location.x,y=t.location.y,yaw=180),(2.4,1.082))
            self.assertGreater(min(polygon_distance(rectangle(p,(2.4,1.082)),other) for p in r),.5)

    def test_observed_occupied_right_path_blocks_release(self):
        r=[p for p in self.routes['A'] if p['road_id'] in (201,8)];p=r[4]
        track=dict(hits=4,age_s=0.,lo=[p['x']-.5,p['y']-.5,0],hi=[p['x']+.5,p['y']+.5,2],vx=0,vy=0)
        self.assertTrue(right_path_clear(r,0,r[0],[]))
        self.assertFalse(right_path_clear(r,0,r[0],[track]))

    def test_prediction_compares_matching_arrival_times(self):
        # 실주행 실패: A는31m앞에약12초뒤 도달, 물체는4초뒤그곳을지남.
        route=[dict(x=float(x),y=0.,yaw=0.) for x in range(36)]
        distant=dict(id=1,hits=9,age_s=0.,lo=[29.,11.5,0.],hi=[31.,12.5,2.],vx=0.,vy=-3.)
        self.assertTrue(right_path_clear(route,0,route[0],[distant]))
        # 같은 물체가 현재 경로에 있으면 먼 거리라도 점유를 확인한다.
        occupied=dict(distant,lo=[29.,-.5,0.],hi=[31.,.5,2.],vy=0.)
        self.assertFalse(right_path_clear(route,0,route[0],[occupied]))
        # 가까운 지점의 실제 도착 시점에 진입하는 물체는 계속 차단한다.
        nearby=dict(distant,lo=[4.5,5.5,0.],hi=[5.5,6.5,2.])
        self.assertFalse(right_path_clear(route,0,route[0],[nearby]))

    def test_sliding_flat_wall_slice_is_not_extrapolated_but_current_occupancy_blocks(self):
        route=[dict(x=float(x),y=0.,yaw=0.) for x in range(36)]
        wall=dict(id=1,hits=14,age_s=0.,lo=[9.,12.,.3],hi=[11.,12.000001,2.],vx=0.,vy=-3.)
        self.assertTrue(right_path_clear(route,0,route[0],[wall]))
        occupied=dict(wall,lo=[9.,0.,.3],hi=[11.,.000001,2.])
        self.assertFalse(right_path_clear(route,0,route[0],[occupied]))

class SignalTests(unittest.TestCase):
    def setUp(self):
        s=self.signal=LaneTSignal.__new__(LaneTSignal)
        s.cfg=dict(right_stop_s=1.,left_wait_s=6.,cross_yellow_s=2.,all_red_s=1.)
        s.stop_x=-110.3;s.events=[];s.rows=[];s.stage=None;s.transition=None
        s.right_low=None;s.right_stopped_at=None;s.right_release_at=None;s.right_clear=False
        s.waiter_stopped_at=None;s.waiter_wait_s=0.
        s.lights={sid:Light() for sid in ('91001','91002','91003')};s._set('CROSS_GREEN',0.)
        self.state=dict(pose=dict(x=-107.1,y=-4.95,yaw=180.),speed=0.,road=4)
        self.road=dict(road_id=4,s=99.)
        self.poly=[(-109.5,-5.),(-104.7,-4.)]

    def test_red_requires_actual_stop_and_clear_observation(self):
        s=self.signal
        s.right_clear=True
        self.assertEqual(s.limit(0.,'A',self.state,self.road,self.poly,5.)[0],0.)
        s.right_clear=False
        self.assertEqual(s.limit(1.1,'A',self.state,self.road,self.poly,5.)[0],0.)
        s.right_clear=True
        self.assertEqual(s.limit(1.2,'A',self.state,self.road,self.poly,5.)[0],2.6)
        self.assertEqual(s.lights['91001'].get_state(),carla.TrafficLightState.Red)
        self.assertEqual(s.limit(1.3,'A',self.state,self.road,self.poly,0.)[0],0.)

    def test_dedicated_green_right_can_proceed_without_staged_stop(self):
        s=self.signal;s.cfg['right_green_signal']=True;s.lights['91004']=Light()
        s.lights['91004'].set_state(carla.TrafficLightState.Green);s.right_clear=True
        self.assertEqual(s.limit(0.,'A',self.state,self.road,self.poly,5.)[0],2.6)
        self.assertIsNone(s.right_stopped_at)
        self.assertEqual(s.lights['91001'].get_state(),carla.TrafficLightState.Red)
        s.right_clear=False
        self.assertEqual(s.limit(.1,'A',self.state,self.road,self.poly,5.)[0],0.)
        s.right_clear=True;s.lights['91004'].set_state(carla.TrafficLightState.Red)
        self.assertEqual(s.limit(.2,'A',self.state,self.road,self.poly,5.)[0],0.)

    def test_left_only_light_does_not_stop_clear_outer_right_lane(self):
        s=self.signal;s.cfg['right_uncontrolled']=True;s.right_clear=True
        self.assertEqual(s.limit(0.,'A',self.state,self.road,self.poly,5.)[0],2.6)
        self.assertEqual(s.rows[-1]['light'],'Uncontrolled')
        self.assertIsNone(s.right_stopped_at)
        s.right_clear=False
        self.assertEqual(s.limit(.1,'A',self.state,self.road,self.poly,5.)[0],0.)

    def test_faster_right_turn_keeps_observation_gate(self):
        s=self.signal;s.cfg.update(right_uncontrolled=True,right_turn_m_s=4.2)
        s.right_clear=True
        self.assertEqual(s.limit(0.,'A',self.state,self.road,self.poly,6.)[0],4.2)
        s.right_clear=False
        self.assertEqual(s.limit(.1,'A',self.state,self.road,self.poly,6.)[0],0.)

    def test_prediction_uses_faster_arrival_time(self):
        route=[dict(x=i*.25,y=0.,yaw=0.) for i in range(101)]
        track=dict(id=99,hits=5,age_s=0.,lo=[14.8,-10.2],hi=[15.2,-9.8],vx=0.,vy=2.8)
        self.assertTrue(right_path_clear(route,0,route[0],[track]))
        self.assertFalse(right_path_clear(route,0,route[0],[track],plan_speed=4.2))
        with self.assertRaises(ValueError):right_path_clear(route,0,route[0],[],plan_speed=0.)

    def test_B_must_keep_waiting_on_red(self):
        self.assertEqual(self.signal.limit(1.,'B',self.state,self.road,[(-110.,-2.)],5.)[0],0.)
        with self.assertRaises(RuntimeError):self.signal.limit(2.,'B',self.state,self.road,[(-111.,-2.)],5.)

    def test_crossing_red_without_stopping_is_rejected(self):
        self.signal.right_clear=True
        with self.assertRaises(RuntimeError):self.signal.limit(0.,'A',self.state,self.road,[(-111.,-5.)],5.)

    def test_left_green_follows_A_clearance_and_clearance_intervals(self):
        s=self.signal;s.waiter_wait_s=7.
        s.update(8.,self.state,self.poly);self.assertEqual(s.stage,'CROSS_GREEN')
        clear=dict(pose=dict(x=-125.,y=-20.))
        s.update(9.,clear,self.poly);self.assertEqual(s.stage,'CROSS_YELLOW')
        s.update(11.1,clear,self.poly);self.assertEqual(s.stage,'ALL_RED')
        s.update(12.2,clear,self.poly);self.assertEqual(s.stage,'EGO_GREEN')

if __name__=='__main__':unittest.main()
