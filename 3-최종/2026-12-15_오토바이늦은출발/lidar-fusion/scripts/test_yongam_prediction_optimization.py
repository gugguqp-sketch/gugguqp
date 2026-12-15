"""거리 최소값과 임계값 검사 최적화의 독립 수치 기준 비교."""
import math,random,unittest
from yongam_routes import rectangle
from t_junction_fixture import polygon_distance
from yongam_motorcycle import predicted_gap,predicted_clear

def reference(ego,t,route,index,speed):
    values=[];d=0.;last=(ego['x'],ego['y']);w=None
    for p in route[max(0,index-1):]:
        q=(p['x'],p['y']);d+=math.dist(last,q);last=q
        if d>speed*4.5+1:break
        own=rectangle(p,(2.4,1.08),margin=.15);at=d/speed
        lo=[t['lo'][k]+t[('vx','vy')[k]]*at-.25 for k in range(2)]
        hi=[t['hi'][k]+t[('vx','vy')[k]]*at+.25 for k in range(2)]
        obj=[(lo[0],lo[1]),(hi[0],lo[1]),(hi[0],hi[1]),(lo[0],hi[1])]
        gap=polygon_distance(own,obj);values.append(gap)
        if w is None or gap<w['gap_m']:w=dict(body=own,box=obj,arrival_s=at,gap_m=gap)
    return min(values,default=1e9),w

class PredictionEquivalence(unittest.TestCase):
    def test_curves_speeds_moving_static_and_witness(self):
        rng=random.Random(77)
        for case in range(160):
            route=[dict(x=10*math.sin(i*.04),y=20-10*math.cos(i*.04),yaw=math.degrees(i*.04)) for i in range(80)]
            ego=dict(x=route[0]['x'],y=route[0]['y'])
            t=dict(lo=[rng.uniform(-20,20),rng.uniform(-10,40)],vx=rng.uniform(-8,8),vy=rng.uniform(-25,5))
            t['hi']=[t['lo'][0]+rng.uniform(.1,3),t['lo'][1]+rng.uniform(.1,5)]
            speed=rng.choice([.7,1.2,3.,6.,7.]);idx=rng.randrange(0,90)
            gap,w=reference(ego,t,route,idx,speed);actual=[]
            self.assertAlmostEqual(gap,predicted_gap(ego,t,route,idx,speed,actual),places=10)
            self.assertEqual([] if w is None else [w],actual)
            for margin in [-.1,0.,.5,.8,gap]:
                self.assertEqual(gap>margin,predicted_clear(ego,t,route,idx,speed,margin))

if __name__=='__main__':unittest.main()
