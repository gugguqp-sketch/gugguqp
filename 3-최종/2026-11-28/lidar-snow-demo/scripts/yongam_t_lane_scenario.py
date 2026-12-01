"""T자: B는 1차로 좌회전 대기, A는 2차로로 변경 후 적색 일시정지·서행 우회전."""
import math
from yongam_extended_routes import chain
from yongam_parking import blend
from yongam_t_signal import TSignal
from yongam_routes import rectangle
from t_junction_fixture import polygon_distance


def left_turn_route(m,rear_x=-1.386):
    points=chain(m,[(4,-1),(202,-1),(5,-1)],78.+rear_x,30.+rear_x,step=.25)
    for p in points:
        d=-.2*blend((p['s']-90)/12) if p['road_id']==4 else -.2 if p['road_id']==202 else -.2*(1-blend(p['s']/10))
        a=math.radians(p['yaw']);p['x']-=math.sin(a)*d;p['y']+=math.cos(a)*d
    headings=[math.radians(p['yaw']) for p in points]
    for i in range(1,len(points)-1):headings[i]=math.atan2(points[i+1]['y']-points[i-1]['y'],points[i+1]['x']-points[i-1]['x'])
    for p,a in zip(points,headings):
        p['x']-=rear_x*math.cos(a);p['y']-=rear_x*math.sin(a);p['yaw']=math.degrees(a)
    return points


def right_path_clear(route,index,ego,tracks,on_block=None,plan_speed=2.6):
    """관측 물체의 현재/예측 점유와 앞으로35m 우회전 차체를 비교. 객체 정답 입력 없음."""
    if not math.isfinite(plan_speed) or plan_speed<=0:raise ValueError('우회전 예측 속도는 양의 유한값이어야 함')
    distance=0.;previous=(ego['x'],ego['y'])
    for p in route[max(0,index):]:
        distance+=math.dist(previous,(p['x'],p['y']));previous=(p['x'],p['y'])
        if distance>35:break
        body=rectangle(p,(2.4,1.08),margin=.15)
        # 경로의 같은 도착 시점과 비교한다. 먼 지점의 도착 시간을 4초로
        # 잘라 비교하면, 교차 차량의 4초 뒤 위치를 A의 12초 뒤 위치와
        # 겹치는 것으로 잘못 판단한다. 현재 점유는 전 구간 확인하며,
        # 등속 예측은 신뢰 범위인 4초 이내 도달 지점에만 적용한다.
        arrival=distance/plan_speed
        for t in tracks:
            if t['hits']<3 or t['age_s']>.3:continue
            # 벽의 동일 평면 위 반사점은 스캔 방향에 따라 옆으로 미끄러진다.
            # 한 축 두께가없는 조각의 중심 이동은 물체 이동을 지지하지 않는다.
            # 이 경우도 현재 점유는 검사하며 이동 외삽만 하지 않는다.
            motion_supported=min(t['hi'][k]-t['lo'][k] for k in (0,1))>=.08
            for dt in ((0.,arrival) if arrival<=4. and motion_supported else (0.,)):
                lo,hi=t['lo'],t['hi'];dx,dy=t['vx']*dt,t['vy']*dt
                box=[(lo[0]+dx-.15,lo[1]+dy-.15),(hi[0]+dx+.15,lo[1]+dy-.15),
                     (hi[0]+dx+.15,hi[1]+dy+.15),(lo[0]+dx-.15,hi[1]+dy+.15)]
                if max(q[0] for q in body)<box[0][0]-.1 or min(q[0] for q in body)>box[1][0]+.1 or max(q[1] for q in body)<box[0][1]-.1 or min(q[1] for q in body)>box[2][1]+.1:continue
                if polygon_distance(body,box)<.1:
                    if on_block is not None:on_block(dict(route_point=p,distance_m=distance,arrival_s=dt,track=t,body=body,box=box))
                    return False
    return True


class LaneTSignal(TSignal):
    def __init__(self,world,cfg):
        super().__init__(world,cfg)
        self.right_low=None;self.right_stopped_at=None;self.right_release_at=None
        self.right_clear=False;self.waiter_stopped_at=None;self.waiter_wait_s=0.

    def waiter(self,now,state,poly):
        gap=min(p[0] for p in poly)-self.stop_x
        stopped=state['road']==4 and 0<gap<4 and state['speed']<.1
        if stopped:
            if self.waiter_stopped_at is None:self.waiter_stopped_at=now
            self.waiter_wait_s=now-self.waiter_stopped_at

    def update(self,now,ego,poly):
        if self.cfg.get('right_green_signal'):
            import carla
            right_green=self.right_clear and self.stage not in ('CROSS_YELLOW','ALL_RED')
            self.lights['91004'].set_state(carla.TrafficLightState.Green if right_green else carla.TrafficLightState.Red)
        if self.cfg.get('right_green_signal') or self.cfg.get('left_directional'):
            if now-getattr(self,'last_lamp_draw',-1.)>=.09:
                self.last_lamp_draw=now;self.directional_lamps()
        if self.stage=='CROSS_GREEN':
            # 신호 운영만 사용하는 시험 상태. A의 교통상황 판단에는 B 정답을 전달하지 않는다.
            if self.waiter_wait_s>=self.cfg.get('left_wait_s',6.) and ego['pose']['x']<-118 and ego['pose']['y']<-12:
                self.transition=now;self._set('CROSS_YELLOW',now)
        elif self.stage=='CROSS_YELLOW' and now-self.transition>=self.cfg['cross_yellow_s']:
            self.transition=now;self._set('ALL_RED',now)
        elif self.stage=='ALL_RED' and now-self.transition>=self.cfg['all_red_s']:
            self._set('EGO_GREEN',now)

    def limit(self,now,name,state,selected,poly,desired):
        light=str(self.lights['91001'].get_state());gap=min(p[0] for p in poly)-self.stop_x
        applies=selected['road_id']==4 and selected['s']>70 and math.cos(math.radians(state['pose']['yaw']))<-.7
        target=desired;allowed=False
        if name=='A' and self.cfg.get('right_green_signal'):
            light=str(self.lights['91004'].get_state())
        if name=='A' and self.cfg.get('right_uncontrolled'):
            # 지도에서 91001의 유효 차로는 1차로뿐이다. 2차로는 무신호 우회전.
            light='Uncontrolled'
        if name=='A' and applies and self.cfg.get('right_uncontrolled'):
            allowed=self.right_clear
            target=min(desired,self.cfg.get('right_turn_m_s',2.6)) if allowed else min(desired,math.sqrt(3.6*max(0.,gap-1.)))
            if allowed and self.right_release_at is None:
                self.right_release_at=now
                print(f'{now:.1f}초: A 2차로 우회전 진행공간 관측 확인·계속 진행',flush=True)
        elif name=='A' and applies and self.cfg.get('right_green_signal'):
            allowed=light=='Green' and self.right_clear
            if not allowed:
                if gap<-.05 and self.right_release_at is None:raise RuntimeError('우회전 녹색 신호 전 정지선 침범')
                target=min(desired,math.sqrt(3.6*max(0.,gap-1.)))
            else:
                target=min(desired,self.cfg.get('right_turn_m_s',2.6))
                if self.right_release_at is None:
                    self.right_release_at=now
                    print(f'{now:.1f}초: A 우회전 녹색 화살표·관측 확인 후 무정차 진입',flush=True)
        elif name=='A' and applies:
            if state['speed']<.1 and 0<gap<4:
                if self.right_low is None:self.right_low=now
                if now-self.right_low>=self.cfg.get('right_stop_s',1.):self.right_stopped_at=self.right_low
            elif self.right_stopped_at is None:self.right_low=None
            allowed=light=='Green' or (self.right_stopped_at is not None and self.right_clear)
            if light!='Green' and not allowed:
                if gap<-.05 and self.right_release_at is None:raise RuntimeError('적색 우회전 일시정지/관측 확인 전 정지선 침범')
                target=min(desired,math.sqrt(3.6*max(0.,gap-1.)))
            else:
                target=min(desired,self.cfg.get('right_turn_m_s',2.6))
                if self.right_release_at is None and self.right_stopped_at is not None:
                    self.right_release_at=now
                    print(f'{now:.1f}초: A 적색 일시정지·관측 확인 후 2차로 우회전',flush=True)
        elif name=='B' and applies and light!='Green':
            if gap<-.05:raise RuntimeError('B 좌회전 적색 정지선 침범')
            target=min(desired,math.sqrt(3.6*max(0.,gap-.5)))
        self.rows.append(dict(sim_s=now,vehicle=name,light=light,stage=self.stage,applies=applies,
            front_gap_m=gap,speed_m_s=state['speed'],input_target_m_s=desired,target_m_s=target,x=state['pose']['x'],
            y=state['pose']['y'],right_clear=self.right_clear,right_allowed=allowed,right_stopped_at=self.right_stopped_at))
        return target,light,gap,applies

    def directional_lamps(self):
        # 기본 모델의 원형 녹색 등화 앞에 진행 방향을 표시한다. 판정은 native 신호 API다.
        import carla
        for sid,side in ([('91001',1),('91004',-1)] if self.cfg.get('right_green_signal') else [('91001',1)]):
            lamp=self.lights[sid]
            # 적색/황색은 기본 원형 등화를 그대로 표시한다.
            # 녹색일 때에만 좌회전 화살표를 덧그린다.
            if self.cfg.get('left_directional') and sid=='91001' and lamp.get_state()!=carla.TrafficLightState.Green:
                continue
            if not hasattr(self,'lamp_boxes'):self.lamp_boxes={k:self.lights[k].get_light_boxes()[0] for k in self.lights}
            box=self.lamp_boxes[sid];cx,cy,cz=box.location.x+.23,box.location.y,box.location.z-.38
            state=lamp.get_state();green=state==carla.TrafficLightState.Green;color=carla.Color(0,1,0)
            if self.cfg.get('left_directional') and sid=='91001':
                cz=box.location.z-.38
                color=carla.Color(0,1,0)
                green=True
            for i in range(10):
                z=-.17+i*.038;half=math.sqrt(max(0.,.18**2-z*z))
                self.world.debug.draw_line(carla.Location(x=cx,y=cy-half,z=cz+z),carla.Location(x=cx,y=cy+half,z=cz+z),.04,carla.Color(0,0,0),.12,False)
            if green:
                points=[(-.1,0),(.1,0),(.015,.08),(.1,0),(.015,-.08)]
                for a,b in zip(points,points[1:]):
                    self.world.debug.draw_line(carla.Location(x=cx+.04,y=cy+side*a[0],z=cz+a[1]),carla.Location(x=cx+.04,y=cy+side*b[0],z=cz+b[1]),.045,color,.12,False)

    def report(self):
        result=super().report();result.update(mode='left_only_right_uncontrolled' if self.cfg.get('right_uncontrolled') else 'left_wait_right_stop',right_stopped_at=self.right_stopped_at,
            right_release_at=self.right_release_at,B_waiter_stopped_at=self.waiter_stopped_at)
        return result
