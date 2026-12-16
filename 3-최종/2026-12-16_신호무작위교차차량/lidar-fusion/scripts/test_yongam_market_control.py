"""마트 진입 보정, 교차 차량, 후진 정차와 합성 눈 처리 회귀 검사."""
import math
import random
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from yongam_market_control import LaneAssist, CrossCheck
from yongam_deck_parking import stop_at_center
from yongam_signal_fusion import MarketApproach
from yongam_snow_lidar_trial import WeakReturnScale, process_demo_packet, POINT
from yongam_route_preview import RoutePreview


class ControlTests(unittest.TestCase):
    def test_consistent_edges_only(self):
        assist=LaneAssist(None,0.)
        def detect(d):
            return dict(status='both',width_m=3.3,center=[[0,d],[-18,d]])
        for i in range(2):
            assist.observe(i*.1,detect(.2))
            self.assertEqual(assist.target,0.)
        assist.observe(.2,detect(.18))
        self.assertGreater(assist.target,0.)
        assist.observe(.3,dict(status='one'))
        self.assertEqual(assist.kind,'memory')
        pose=SimpleNamespace(rotation=SimpleNamespace(yaw=180))
        assist.step(.5,.05,20,None,pose)
        self.assertEqual((assist.target,assist.kind),(0.,'map'))
        for i in range(5):
            assist.observe(1+i*.1,detect(.06))
        self.assertEqual(assist.target,0.)
        for i in range(5):
            assist.observe(2+i*.1,detect(.8))
        self.assertEqual(assist.target,0.)

    def test_cross_suppresses_release_even_after_green(self):
        m=MarketApproach(None,[],None,None,None,stop_margin_m=7.4)
        m.reader=Mock()
        m.reader.update.return_value=True
        self.assertEqual(m.limit(0,1,.05,7.4,0.,6.,cross_hold=True),0.)
        self.assertNotIn('release',m.events)
        self.assertFalse(m.allowed)
        self.assertEqual(m.limit(.6,13,.05,7.4,0.,6.),6.)
        self.assertEqual(m.events['release'],.6)
        m.reader.update.return_value=False
        self.assertEqual(m.limit(.65,14,.05,7.4,0.,6.),0.)

    def test_recent_cross(self):
        c=CrossCheck(SimpleNamespace(x=0.,y=0.))
        self.assertFalse(c.hold(1))
        c.last_cross=1.
        self.assertTrue(c.hold(1.5))
        self.assertFalse(c.hold(1.6))

    def test_reverse_and_grade(self):
        self.assertTrue(stop_at_center(dict(back=.02,aisle=.03),.4,.05))
        self.assertFalse(stop_at_center(dict(back=.09,aisle=.01),.4,.05))
        w=Mock()
        route=[dict(x=i*.25,y=0,z=-i*.025) for i in range(120)]
        preview=RoutePreview(w)
        n=preview.draw_route(route,0,route[0],'drive',limit=34)
        self.assertGreater(n,2)
        for call in w.debug.draw_line.call_args_list:
            a,b=call.args[:2]
            self.assertLessEqual(b.x,8.5)
            self.assertLess(b.z,a.z)
            self.assertAlmostEqual(b.z,.22-b.x*.1,places=5)

    def test_weak_signal_adaptation(self):
        scale=WeakReturnScale()
        self.assertEqual(scale.update(0,500),1)
        self.assertLess(scale.update(500,500),1)
        self.assertGreaterEqual(scale.update(500,500),.75)
        self.assertEqual(WeakReturnScale().update(20,24),1)

    def test_adaptive_paths_match(self):
        try:
            import scipy
        except ImportError:
            self.skipTest('선택 가속 라이브러리 없음')
        rng=random.Random(4)
        packet=b''.join(POINT.pack(10+rng.random()*4,rng.random()*10,rng.random()*3,.94)
                         for _ in range(1800))
        for mode in ('hybrid','raw'):
            a,b=[process_demo_packet(packet,mode,9,indexed=idx,adaptive=WeakReturnScale())
                 for idx in (False,True)]
            self.assertEqual(a[1],b[1])
            self.assertEqual(a[0],b[0])
