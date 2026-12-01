"""오토바이 경로와 관측 기반 정지/통과 확인 회귀 검사."""
import math
from pathlib import Path
import unittest
import carla
from yongam_routes import build_route,paved_contains_for_overtaker
from yongam_motorcycle import motorcycle_route,TurnGuard


class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m=carla.Map('yongam',Path(__file__).resolve().parents[1].joinpath('maps/yongam-v1/yongam_map.xodr').read_text())
        cls.route=build_route(cls.m,'A')
        cls.index=min(range(len(cls.route)),key=lambda i:abs(cls.route[i]['y']-12.))

    def test_route_continuity_and_overtaking(self):
        r=motorcycle_route(self.m)
        self.assertLess(max(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(r,r[1:])),.6)
        self.assertAlmostEqual(r[0]['x'],1.65)
        self.assertAlmostEqual(min(r,key=lambda p:abs(p['y']-10))['x'],-.75)
        self.assertAlmostEqual(r[-1]['x'],1.65)
        for p in r:self.assertTrue(paved_contains_for_overtaker(self.m,p['x'],p['y']))
        self.assertFalse(paved_contains_for_overtaker(self.m,4.,30.))

    def track(self,**kwargs):
        return dict(dict(id=1,lo=[-1.15,16.,.4],hi=[-.35,18.,1.8],vx=0.,vy=-4.,hits=6,age_s=0.,observed=True),**kwargs)

    def test_forecast_overlap_stops(self):
        guard=TurnGuard();d=guard.update(0.,dict(x=1.65,y=12.,speed=1.7),[self.track()],self.route,self.index,2.2)
        self.assertTrue(d['stop'])

    def test_missing_track_alone_never_releases(self):
        guard=TurnGuard();ego=dict(x=1.65,y=12.,speed=1.7)
        self.assertTrue(guard.update(0.,ego,[self.track()],self.route,self.index,2.2)['stop'])
        self.assertTrue(guard.update(3.,ego,[],self.route,self.index,2.2)['stop'])

    def test_observed_passage_then_stable_clear(self):
        guard=TurnGuard();ego=dict(x=1.65,y=12.,speed=1.7)
        guard.update(0.,ego,[self.track()],self.route,self.index,2.2)
        passed=self.track(lo=[-1.15,-11.,.4],hi=[-.35,-9.,1.8])
        self.assertTrue(guard.update(7.,ego,[passed],self.route,self.index,2.2)['stop'])
        self.assertFalse(guard.update(8.,ego,[passed],self.route,self.index,2.2)['stop'])

    def test_distant_parallel_path_not_automatic_braking(self):
        guard=TurnGuard();far=self.track(lo=[-7.,16.,.4],hi=[-6.,18.,1.8])
        self.assertFalse(guard.update(0.,dict(x=1.65,y=12.,speed=1.7),[far],self.route,self.index,2.2)['stop'])


if __name__=='__main__':unittest.main()
