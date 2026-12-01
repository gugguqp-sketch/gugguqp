"""CARLA 없이: 카메라 차선 유지(yongam_camera_lane) 검사.

가상 카메라 영상을 만든다: 서쪽 도로처럼 A 가 x 감소 방향(yaw 180)으로 달리고, 차로 중심 y −1.65,
노란 이중 중앙선 y ±0.15, 흰 점선 y −3.3(3 m 칠·5 m 띄움), 정차한 흰 차 y −4.0~−5.9.
"""
import json
import math
import unittest
from pathlib import Path

import yongam_camera_lane as cl

ROOT=Path(__file__).resolve().parents[1]
CFG=json.loads((ROOT/'configs/yongam/complete-signal-flow-fast-v12-cross-camera.json').read_text())['camera_lane']
WB,REAR_X,MAX_DEG=2.875,-1.386,70.
# 실제 CARLA 카메라 영상에서 잰 색 (BGRA 순서): 밝은 회색 도로, 옅은 노랑 중앙선, 흰 점선, 흰 차
ROAD=(205,210,216,255);YELLOW=(215,255,255);WHITE=(254,254,254);CAR=(240,240,240)


def cam_pose(veh,mount):
    m=cl.matrix(veh)
    off=(mount['x'],0.,mount['z'])
    return dict(x=veh['x']+sum(m[0][i]*off[i] for i in range(3)),y=veh['y']+sum(m[1][i]*off[i] for i in range(3)),
                z=veh['z']+sum(m[2][i]*off[i] for i in range(3)),pitch=veh['pitch']+mount['pitch'],yaw=veh['yaw'],roll=0.)


def render(keeper,cam,yellow=True,white=True,car=True,lines=True):
    w,h=keeper.w,keeper.h;raw=bytearray(bytes(ROAD)*(w*h))
    if not lines:return bytes(raw)
    for row in keeper.rows:
        for u in range(w):
            g=cl.ground_point(cam,u+.5,row+.5,w,h,keeper.fov,0.)
            if g is None:continue
            gx,gy=g;col=None
            if yellow and (abs(gy-.15)<.06 or abs(gy+.15)<.06):col=YELLOW                # 옅은 노랑
            elif white and abs(gy+3.3)<.075 and (-gx)%8.<3.:col=WHITE
            elif car and -5.9<=gy<=-4.0 and -60<=gx<=-48:col=CAR                       # 흰 정차 차량(방해물)
            if col:i=4*(row*w+u);raw[i:i+3]=bytes(col)
    return bytes(raw)


def keeper():
    return cl.CameraLaneKeeper(CFG,WB,REAR_X,MAX_DEG,steer_rate=.5)


def veh(y=-1.65,yaw=180.,x=-40.):
    return dict(x=x,y=y,z=0.,pitch=0.,yaw=yaw,roll=0.)


class Tests(unittest.TestCase):
    def estimate(self,v,**kw):
        k=keeper();cam=cam_pose(v,CFG['mount'])
        return k.update(render(k,cam,**kw),cam,v,0.,0.,10.)

    def test_matrix_axes_match_carla(self):
        m=cl.matrix(dict(x=0,y=0,z=0,pitch=0,yaw=180,roll=0))
        self.assertAlmostEqual(m[0][0],-1);self.assertAlmostEqual(m[1][1],-1)   # 서쪽을 보면 오른쪽은 −y
        m=cl.matrix(dict(x=0,y=0,z=0,pitch=-10,yaw=0,roll=0));self.assertLess(m[2][0],0)   # pitch 음수 = 아래를 봄

    def test_ground_point_round_trip(self):
        k=keeper();v=veh();cam=cam_pose(v,CFG['mount'])
        for row in k.rows:
            g=cl.ground_point(cam,k.w/2,row+.5,k.w,k.h,k.fov,0.);x,y=cl.to_vehicle(v,*g)
            self.assertAlmostEqual(y,0.,places=6);self.assertTrue(2.<x<20.)

    def test_centered_car_sees_lane_center_straight_ahead(self):
        steer,info=self.estimate(veh())
        self.assertEqual(sorted(info['used']),['white','yellow'])
        self.assertLess(abs(info['lane_center_offset_m']),.05);self.assertLess(abs(info['heading_error_deg']),.5)
        self.assertLess(abs(steer),.02)

    def test_offset_toward_center_line_steers_right(self):
        steer,info=self.estimate(veh(y=-1.25))                     # 중앙선 쪽으로 0.4 m 치우침
        self.assertAlmostEqual(info['lane_center_offset_m'],.4,delta=.05);self.assertGreater(steer,0)

    def test_offset_toward_parked_cars_steers_left(self):
        steer,info=self.estimate(veh(y=-2.05))
        self.assertAlmostEqual(info['lane_center_offset_m'],-.4,delta=.05);self.assertLess(steer,0)

    def test_heading_error(self):
        _,info=self.estimate(veh(yaw=183.))
        self.assertAlmostEqual(abs(info['heading_error_deg']),3.,delta=.4)

    def test_real_carla_colors(self):
        self.assertTrue(cl.is_yellow(255,255,215));self.assertTrue(cl.is_yellow(243,246,132))   # 카메라·관전 화면 노랑
        for c in ((216,210,205),(196,190,185),(193,186,180),(200,120,60),(192,143,125),(240,240,240)):self.assertFalse(cl.is_yellow(*c),c)   # 도로·보도·주황 차·벽돌·흰색
        self.assertTrue(cl.is_white(254,254,254,213.));self.assertFalse(cl.is_white(216,210,205,213.))   # 밝은 도로는 흰선 아님
        self.assertFalse(cl.is_white(255,255,215,213.))

    def test_bright_road_is_not_white_line(self):
        _,info=self.estimate(veh(),yellow=False,white=False,car=False)
        self.assertEqual(info['white_points'],0);self.assertEqual(info['yellow_points'],0)

    def test_white_car_is_not_a_lane_line(self):
        _,info=self.estimate(veh(),yellow=True,white=False,car=True)
        self.assertEqual(info['used'],['yellow']);self.assertLess(abs(info['lane_center_offset_m']),.05)

    def test_only_dashed_line_visible(self):
        _,info=self.estimate(veh(y=-1.45),yellow=False)
        self.assertEqual(info['used'],['white']);self.assertAlmostEqual(info['lane_center_offset_m'],.2,delta=.06)

    def test_no_lines_returns_none_for_map_fallback(self):
        steer,info=self.estimate(veh(),lines=False)
        self.assertIsNone(steer);self.assertEqual(info['yellow_points']+info['white_points'],0)

    def test_debug_image_marks_detected_lines(self):
        import tempfile,zlib,struct
        k=keeper();v=veh(y=-1.25);cam=cam_pose(v,CFG['mount']);raw=render(k,cam)
        k.update(raw,cam,v,0.,0.,10.);rgb=cl.annotate(raw,k,cam,v,0.)
        self.assertEqual(len(rgb),k.w*k.h*3)
        # 노란 중앙선 점(차 기준 y −1.25 쪽으로 0.4 m 가까움) 하나를 다시 영상에 투영하면 그 자리가 빨강
        x,y=k.last[0][0];u,vv=cl.project(cam,v,x,y,0.,k.w,k.h,k.fov);i=3*(int(round(vv))*k.w+int(round(u)))
        self.assertEqual(tuple(rgb[i:i+3]),(255,0,0))
        q=cl.project(cam,v,5.,.4,0.,k.w,k.h,k.fov);i=3*(int(round(q[1]))*k.w+int(round(q[0])))
        self.assertEqual(tuple(rgb[i:i+3]),(255,0,200))          # 조향 목표점 = 차로 중심(오른쪽 0.4 m) 5 m 앞
        with tempfile.TemporaryDirectory() as d:
            f=d+'/a.png';cl.write_png(f,k.w,k.h,rgb);data=open(f,'rb').read()
            self.assertEqual(data[:8],b'\x89PNG\r\n\x1a\n');w_,h_=struct.unpack('>II',data[16:24]);self.assertEqual((w_,h_),(k.w,k.h))
            n=struct.unpack('>I',data[33:37])[0];body=zlib.decompress(data[41:41+n])
            self.assertEqual(len(body),k.h*(1+3*k.w))
            cl.write_viewer(d+'/v.html',[dict(file='a.png',sim_s=1.,text='시험')]);self.assertIn('a.png',open(d+'/v.html',encoding='utf-8').read())

    def test_live_view_browser_mode_writes_refreshing_page(self):
        import tempfile,os
        k=keeper();v=veh();cam=cam_pose(v,CFG['mount']);raw=render(k,cam);k.update(raw,cam,v,0.,0.,10.)
        with tempfile.TemporaryDirectory() as d:
            lv=cl.LiveView(d,k.w,k.h,force_browser=True);self.assertEqual(lv.started,'browser')
            lv.show(cl.annotate(raw,k,cam,v,0.),['조향: 카메라','노란 21점'],1.)
            lv.show(cl.annotate(raw,k,cam,v,0.),['무시됨'],1.05)                   # 0.2 초 안에는 다시 안 씀
            self.assertTrue(os.path.exists(d+'/camera-live.png'));self.assertIn('setInterval',open(d+'/camera-live.html',encoding='utf-8').read())
            self.assertIn('조향: 카메라',open(d+'/camera-live.js',encoding='utf-8').read())

    def test_live_view_window_mode_with_fake_pygame(self):
        import sys,types,os,tempfile
        calls=[]
        class Surf:
            def fill(self,c):calls.append('fill')
            def blit(self,s,pos):calls.append(('blit',pos))
        fake=types.SimpleNamespace(QUIT=256,init=lambda:None,
            display=types.SimpleNamespace(set_caption=lambda t:None,set_mode=lambda size:Surf(),flip=lambda:calls.append('flip'),quit=lambda:calls.append('quit')),
            font=types.SimpleNamespace(match_font=lambda n:None,Font=lambda p,s:types.SimpleNamespace(render=lambda t,a,c:('text',t))),
            image=types.SimpleNamespace(frombuffer=lambda b,size,fmt:('img',size,fmt)),
            transform=types.SimpleNamespace(scale=lambda img,size:('scaled',size)),
            event=types.SimpleNamespace(get=lambda:[]))
        old_mod=sys.modules.get('pygame');old_disp=os.environ.get('DISPLAY');sys.modules['pygame']=fake;os.environ['DISPLAY']=':0'
        try:
            with tempfile.TemporaryDirectory() as d:
                lv=cl.LiveView(d,480,270,scale=1.5);self.assertEqual(lv.mode,'window')
                lv.show(bytes(480*270*3),['조향: 카메라'],0.);self.assertIn('flip',calls);self.assertIn(('blit',(0,66)),calls)
                fake.event.get=lambda:[types.SimpleNamespace(type=256)]                 # 창 닫기 → 주행은 계속, 표시만 끔
                lv.show(bytes(480*270*3),['x'],.1);self.assertEqual(lv.mode,'closed')
        finally:
            if old_mod is None:sys.modules.pop('pygame',None)
            else:sys.modules['pygame']=old_mod
            if old_disp is None:os.environ.pop('DISPLAY',None)
            else:os.environ['DISPLAY']=old_disp

    def test_closed_loop_converges_without_leaving_lane(self):
        """9.5 m/s, 0.4 m 치우침 + 3° 틀어짐에서 출발. 카메라 10 장/초, 제어 30 Hz, 조향 변화 0.5/s."""
        k=keeper();x,y,yaw=-20.,-1.25,math.radians(183.);v=9.5;dt=1/30;steer=0.;center=None;worst=0.;t=0.
        for i in range(int(7/dt)):
            p=dict(x=x,y=y,z=0.,pitch=0.,yaw=math.degrees(yaw),roll=0.)
            if i%3==0:
                cam=cam_pose(p,CFG['mount']);_,info=k.update(render(k,cam,car=False),cam,p,0.,steer,dt)
                if 'lane_center_offset_m' in info:center=(info['lane_center_offset_m'],math.tan(math.radians(info['heading_error_deg'])),t)
            steer=k.steer(center,steer,dt)
            delta=steer*math.radians(MAX_DEG)
            x+=v*math.cos(yaw)*dt;y+=v*math.sin(yaw)*dt;yaw+=v/WB*math.tan(delta)*dt;t+=dt
            worst=max(worst,abs(y+1.65))
        self.assertLess(abs(y+1.65),.1)                             # 7 초 뒤 차로 중심 ±0.1 m
        self.assertLess(worst,.5)                                    # 실행 중단 기준(경로 오차 0.5 m) 안
        self.assertLess(abs(math.degrees(yaw)-180),1.)


if __name__=='__main__':
    unittest.main()
