"""후진 원호 전체 차체의 앞뒤 차량/반대 차로/보도 침범 회귀 검사."""
import json
import math
from pathlib import Path
import unittest
from yongam_parallel import layout,arcs,forward_adjust_plan
from yongam_routes import rectangle
from t_junction_fixture import polygon_distance
from yongam_complete_support import observed_points_risk


class Tests(unittest.TestCase):
    def test_forward_then_short_reverse_swept_body(self):
        cfg=json.loads((Path(__file__).resolve().parents[1]/'configs/yongam/complete-v7.json').read_text());p=layout(cfg)
        segments,_=forward_adjust_plan(p['stage_u'],p['stage_v'])
        parked=[rectangle(dict(x=66-v['s'],y=3.15,yaw=0),(2.4,1.082)) for v in cfg['parallel_parking']['parked'][:2]]
        for seg in segments:
            for q in seg:
                body=rectangle(dict(x=q['u'],y=q['v'],yaw=math.degrees(q['phi'])),(2.4,1.082))
                self.assertGreaterEqual(min(polygon_distance(body,b) for b in parked),.5)
                self.assertTrue(all(-1.65<y<4.65 for x,y in body))
        last=segments[-1][-1]
        self.assertTrue(all(1.65<y<4.65 for x,y in rectangle(dict(x=last['u'],y=last['v'],yaw=0),(2.4,1.082))))
        self.assertLess(segments[-1][-1]['distance'],2.)

    def test_swept_body_has_clearance(self):
        cfg=json.loads((Path(__file__).resolve().parents[1]/'configs/yongam/complete-v6.json').read_text())
        p=layout(cfg);segments,_=arcs(p['stage_u'],p['stage_v'])
        parked=[rectangle(dict(x=66-v['s'],y=3.15,yaw=0),(2.4,1.082)) for v in cfg['parallel_parking']['parked']]
        for seg in segments:
            for q in seg:
                body=rectangle(dict(x=q['u'],y=q['v'],yaw=math.degrees(q['phi'])),(2.4,1.082))
                self.assertGreaterEqual(min(polygon_distance(body,b) for b in parked),.5)
                self.assertTrue(all(-1.65<y<4.65 for x,y in body))

    def test_infeasible_small_reverse_distance_rejected(self):
        with self.assertRaises(ValueError):arcs(2.,.35)

    def test_point_occupancy_keeps_free_lane_but_blocks_obstacle(self):
        points=[(x,3.15+y,.8) for x in (3.,4.,5.) for y in (-1.08,1.08)]
        route=[dict(x=i*.25,y=.35,yaw=0.) for i in range(40)]
        ego=dict(x=0.,y=.35,speed=2.5)
        self.assertIsNone(observed_points_risk(ego,route,0,points))
        blocked=[dict(p,y=2.5) for p in route]
        self.assertIsNotNone(observed_points_risk(dict(ego,y=2.5),blocked,0,points))


if __name__=='__main__':unittest.main()
