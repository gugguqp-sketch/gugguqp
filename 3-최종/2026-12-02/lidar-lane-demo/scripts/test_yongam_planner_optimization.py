"""최적화 전후 오토바이 계획의 최소 거리와 선택 결과가 같은지 검증."""
import json
import random
import unittest
from unittest.mock import patch
from t_junction_fixture import polygon_distance
from pathlib import Path
from yongam_routes import rectangle
import yongam_random_motorcycle as current
ROOT=Path(__file__).resolve().parents[1]

def reference_clearance(route, a_poly, m_box, a_speed=0., a_yaw=-90.):
    """최적화 전의 모든 다각형 쌍을 검사하는 수치 기준."""
    (ex,ey),(ox,oy)=m_box
    south=max(q[1] for q in a_poly)+6.
    bodies=current._a_bodies(a_poly,a_speed,a_yaw)
    north=min(q[1] for b in bodies for q in b)-3.
    best=1e9
    for p in route[::2]:
        if p['y']>south:continue
        if p['y']<north:break
        m=rectangle(p,(ex,ey),(ox,oy))
        best=min(best,min(polygon_distance(m,b) for b in bodies))
    return best

class PlannerEquivalence(unittest.TestCase):
    def test_rotated_rectangle_clearances_identical(self):
        rng=random.Random(10);cfg=json.loads((ROOT/'configs/yongam/complete-signal-v29-flow.json').read_text())
        for i in range(60):
            pose=dict(x=rng.uniform(-2,2),y=rng.uniform(25,45),yaw=rng.uniform(-100,-80));route,_,_=current.runtime_overtake(pose,cfg,-.695)
            a=rectangle(dict(x=rng.uniform(-4,2),y=rng.uniform(5,20),yaw=rng.uniform(-140,-80)),(2.4,1.08));speed=rng.uniform(0,6);yaw=rng.uniform(-140,-80)
            args=(route,a,((1.1,.38),(0.,0.)),speed,yaw)
            self.assertAlmostEqual(current.route_clearance(*args),reference_clearance(*args),places=9)
    def test_identical_launch_plan_in_stopped_and_moving_cases(self):
        cfg=json.loads((ROOT/'configs/yongam/complete-signal-v29-flow.json').read_text())
        for y,v,ayaw in [(19.5,0.,-90.),(13.,3.6,-90.),(8.,3.5,-110.),(2.,0.,-125.)]:
            a=rectangle(dict(x=1.65,y=y,yaw=ayaw),(2.4,1.08));args=(dict(x=1.65,y=35.,yaw=-90.),cfg,-.695,a,((1.1,.38),(0.,0.)),v,ayaw)
            full_route=current.pressure_overtake
            def original_route(*a,**kw):
                kw.pop('evaluation_end_y',None)
                return full_route(*a,**kw)
            with patch.object(current,'route_clearance',reference_clearance), patch.object(current,'pressure_overtake',original_route):
                before=current.plan_launch(*args)
            after=current.plan_launch(*args)
            self.assertEqual(before['route'],after['route']);self.assertEqual(before['ok'],after['ok']);self.assertAlmostEqual(before['clearance_m'],after['clearance_m'],places=9)

if __name__=='__main__':unittest.main()
