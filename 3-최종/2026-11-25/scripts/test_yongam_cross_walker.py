"""CARLA 없이: 어린이 무단횡단(반대편 보도까지) 선택 기능 검사."""
import json
import unittest
from pathlib import Path
from yongam_pedestrian_guard import RapidRetreatGuard,RetreatGuard,configured_crossing_guard
import yongam_walker_look as look

ROOT=Path(__file__).resolve().parents[1]


def child(y,vy=3.5,hits=8,tid=1,x=-21.):
    # 라이다 판단 영역 y<=3.3 밖 점은 잘림(실제 WestLidar roi 와 같음)
    lo,hi=y-.2,min(y+.2,3.3)
    return dict(id=tid,lo=[x-.2,lo,.3],hi=[x+.2,hi,1.1],vx=0.,vy=vy,hits=hits,age_s=0.,observed=True)


def run_crossing(guard,speed=3.5,dt=1/30,freeze_y=None,freeze_s=0.):
    """정차 밴 뒤(y −3.8)에서 나와 건너는 어린이. freeze_s>0 이면 y freeze_y 에서 그만큼 멈춤. A 는 x −12 에 정지해 있다고 둠."""
    ego=dict(x=-12.,speed=0.);y=-3.8;t=0.;log=[];frozen_at=None
    while t<8.:
        if freeze_s>0 and frozen_at is None and y>=freeze_y:frozen_at=t
        moving=frozen_at is None or t-frozen_at>=freeze_s
        v=speed if moving else 0.
        tracks=[child(y,vy=v)] if y-.2<3.3 else []
        r=guard.update(t,ego,tracks);log.append((t,y,r));t+=dt;y+=v*dt
    return log


class Tests(unittest.TestCase):
    def test_cross_mode_stops_then_releases_after_child_leaves_lane(self):
        g=configured_crossing_guard(True,.2,.45);log=run_crossing(g)
        self.assertIsNotNone(g.stop_at);self.assertIsNotNone(g.resume_at);self.assertTrue(g.crossed_seen)
        y_at_resume=next(y for t,y,r in log if t>=g.resume_at)
        self.assertGreater(y_at_resume-.2,.45)                     # 어린이 몸 전체가 A 차로(−3.3~0) 밖 맞은편 차로
        confirm=next(t for t,y,r in log if r['return_observed'])
        self.assertTrue(.19<=g.resume_at-confirm<=.35)               # 팀 검사(verify_flow) 범위 그대로
        self.assertIn('맞은편',log[-1][2]['reason'])

    def test_freeze_in_front_of_car_keeps_A_stopped_until_child_crosses(self):
        g=configured_crossing_guard(True,.2,.45);log=run_crossing(g,freeze_y=-1.85,freeze_s=1.2)
        frozen=[(t,r) for t,y,r in log if abs(y-(-1.85))<.13 and r['stop']]
        self.assertGreater(frozen[-1][0]-frozen[0][0],1.1)          # 멈춘 1.2 초 동안 계속 정지 유지
        self.assertIsNotNone(g.resume_at)
        self.assertGreater(next(y for t,y,r in log if t>=g.resume_at)-.2,.45)

    def test_freeze_look_turns_toward_car_at_human_speed(self):
        # 어린이(x −58, y −1.85, 북쪽 yaw 90)가 동쪽에서 멈춘 A(x −49.5, y −1.65)를 봄
        target=look.yaw_toward(-58.,-1.85,-49.5,-1.65);self.assertAlmostEqual(target,1.35,places=1)
        yaw=90.;steps=0
        while abs(look.angle_diff(yaw,target))>.5:yaw=look.step_yaw(yaw,target,300./30);steps+=1
        self.assertTrue(8<=steps<=10)                              # 약 0.3 초에 돌아봄 (1.2 초 멈춤 안)
        self.assertEqual(look.step_yaw(170.,-170.,10.),180.)        # ±180 도 넘어가도 짧은 쪽으로
        self.assertEqual(look.angle_diff(-170.,170.),20.)

    def test_default_guard_still_never_releases_on_opposite_side(self):
        g=configured_crossing_guard(True,.2);log=run_crossing(g)
        self.assertIsNotNone(g.stop_at);self.assertIsNone(g.resume_at);self.assertFalse(g.passed)
        self.assertNotIn('crossed_observed',log[-1][2])             # 기본 출력 칸도 그대로

    def test_cross_release_requires_moving_away(self):
        g=configured_crossing_guard(True,.2,.45);ego=dict(x=-12.,speed=0.)
        for i,y in enumerate((-3.8,-3.0,-2.0,-1.0)):g.update(i*.2,ego,[child(y)])
        self.assertTrue(g.blocked)
        for k in range(20):g.update(1.+k*.05,ego,[child(1.,vy=0.)])  # 맞은편 차로에 멈춰 섬 → 해제 안 함
        self.assertIsNone(g.resume_at)

    def test_non_responsive_guard_also_accepts_option(self):
        g=configured_crossing_guard(False,.6,.45)
        self.assertIsInstance(g,RetreatGuard);self.assertNotIsInstance(g,RapidRetreatGuard);self.assertEqual(g.opposite_release_y,.45)

    def test_cross_config_only_changes_walker(self):
        base=json.loads((ROOT/'configs/yongam/complete-signal-flow-fast-v10-rear.json').read_text())
        cross=json.loads((ROOT/'configs/yongam/complete-signal-flow-fast-v11-cross.json').read_text())
        self.assertEqual({k:v for k,v in cross.items() if k not in ('walker','version','description')},{k:v for k,v in base.items() if k not in ('walker','version','description')})
        w=cross['walker'];self.assertEqual(w['mode'],'cross');self.assertGreater(w['cross_y'],6.6)   # 북쪽 보도 연석(y 6.6) 너머
        self.assertEqual({k:v for k,v in w.items() if k not in ('mode','cross_y','opposite_release_y','cross_note','freeze_y','freeze_s','freeze_look','look_turn_deg_s')},base['walker'])
        self.assertNotIn('mode',base['walker'])


if __name__=='__main__':
    unittest.main()
