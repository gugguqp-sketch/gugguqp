"""교차로 초입 접근·맞은편 통과 확인과 회전 위험의 빠른 해제.

상대 actor 상태/시험 시각 없이 일반 라이다 추적 후보, 자기 상태와 지도만 사용.
지정된 평탄 교차로용이며 범용 인식/양보권 판정이 아니다.
"""
import math
from yongam_routes import rectangle
from yongam_motorcycle import TurnGuard,predicted_gap
from t_junction_fixture import polygon_distance


class EntryGuard:
    def __init__(self,entry_y=13.6,stop_front_y=None,empty_confirmation_s=None,remember_unconfirmed=False):
        self.entry_y=entry_y;self.origins={};self.chains={};self.seen=False;self.passed=False
        self.clear_since=None;self.allowed=False;self.stop_at=None;self.allow_at=None
        self.first_seen_at=None;self.first_seen_ego=None
        self.stop_front_y=entry_y+.7 if stop_front_y is None else stop_front_y
        self.empty_confirmation_s=empty_confirmation_s;self.empty_since=None;self.empty_confirmed=False
        self.remember_unconfirmed=remember_unconfirmed
        if empty_confirmation_s is not None and (not math.isfinite(empty_confirmation_s) or empty_confirmation_s<.3):raise ValueError('비출현 확인 시간은0.3초 이상 필요')

    def update(self,now,ego,tracks,free_speed,observation_valid=True):
        approaching=[]
        for t in tracks:
            # 약한 초기 관측의 위치는 기억하되, 움직임/위험 판단에는 기존 확인
            # 횟수와 속도 조건을 그대로 요구한다. 같은 추적 ID의 과거 관측뿐이다.
            if self.remember_unconfirmed and t['observed'] and -.6>(t['lo'][0]+t['hi'][0])/2>-3.4:
                self.origins.setdefault(t['id'],t['lo'][1])
            if t['hits']<3 or not -.6>(t['lo'][0]+t['hi'][0])/2>-3.4:continue
            if t['vy']>.5:
                self.origins.setdefault(t['id'],t['lo'][1])
                cx=(t['lo'][0]+t['hi'][0])/2;cy=(t['lo'][1]+t['hi'][1])/2
                if t['observed'] and self.origins[t['id']]>=0:
                    for previous in list(self.chains.values()):
                        dt=now-previous['time']
                        if not 0<dt<=2.5 or previous['origin']>=0:continue
                        predicted=(previous['x']+previous['vx']*dt,previous['y']+previous['vy']*dt)
                        if math.hypot(cx-predicted[0],cy-predicted[1])<3. and abs(t['vy']-previous['vy'])<3.:
                            self.origins[t['id']]=previous['origin'];break
                if t['observed']:
                    self.chains[t['id']]=dict(time=now,x=cx,y=cy,vx=t['vx'],vy=t['vy'],origin=self.origins[t['id']])
                self.chains={i:p for i,p in self.chains.items() if now-p['time']<=2.5}
                if t['lo'][1]<0 or (self.remember_unconfirmed and self.origins[t['id']]<0):
                    self.seen=True
                    if self.first_seen_at is None and t['observed']:
                        self.first_seen_at=now;self.first_seen_ego=dict(ego)
                if t['observed'] and self.origins[t['id']]<0 and t['lo'][1]>self.entry_y+1.:
                    self.passed=True
                if t['lo'][1]<self.entry_y+1 and t['hi'][1]>-50:approaching.append(t['id'])
        if self.empty_confirmation_s is not None and not self.seen and not approaching and observation_valid and 0<=ego['y']-2.4-self.stop_front_y<=2. and ego['speed']<3.:
            if self.empty_since is None:self.empty_since=now
            if now-self.empty_since>=self.empty_confirmation_s:self.allowed=True;self.allow_at=now;self.empty_confirmed=True
        else:self.empty_since=None
        if self.allowed:return dict(target_m_s=free_speed,allowed=True,reason='신선한 근거리 관측에서 접근 후보 없음 확인' if self.empty_confirmed else '센서로 맞은편 통과 확인',approaching_ids=approaching)
        if self.passed and not approaching:
            if self.clear_since is None:self.clear_since=now
            if now-self.clear_since>=.3:self.allowed=True;self.allow_at=now
        else:self.clear_since=None
        if self.allowed:return dict(target_m_s=free_speed,allowed=True,reason='센서로 맞은편 통과 확인',approaching_ids=approaching)
        # 정지선이 지정되면 앞 범퍼가 그 앞에 머물게 한다. 통과 허가는 관측으로 판단한다.
        front_y=ego['y']-2.4;remaining=front_y-self.stop_front_y
        cap=math.sqrt(max(0.,2*1.8*remaining))
        if remaining<.15:cap=0.
        if ego['speed']<.1 and cap==0. and self.stop_at is None:self.stop_at=now
        return dict(target_m_s=min(free_speed,cap),allowed=False,
                    reason='관측 중인 맞은편 차량에 초입 양보' if self.seen else '초입 접근·센서 관측 확인 중',approaching_ids=approaching)


class FastTurnGuard(TurnGuard):
    def __init__(self):
        super().__init__();self.passage_line=None

    def update(self,now,ego,tracks,route,index,free_speed):
        # 현재 관측한 측방 통과 회랑과 자기 회전 차체가 겹치는 실제 끝 경계를 계산한다.
        # 고정된 북쪽 -6m까지 기다리던 기준 대신 지도·차체 크기 기반 경계를 사용한다.
        for t in tracks:
            if not self.blocked or t['id']!=self.threat_id or not t['observed']:continue
            band=(t['lo'][0]-.4,t['hi'][0]+.4);north=[]
            for p in route[index:]:
                own=rectangle(p,(2.4,1.08),margin=.1)
                if min(q[0] for q in own)<=band[1] and max(q[0] for q in own)>=band[0]:north.extend(q[1] for q in own)
            if north:
                self.passage_line=min(north)-.5
                if self.start_y.get(t['id'],t['hi'][1])-t['hi'][1]>5 and t['hi'][1]<self.passage_line:self.passed=True
        result=super().update(now,ego,tracks,route,index,free_speed)
        if self.blocked and self.passed and self.clear_since is not None and now-self.clear_since>=.3:
            # 부모가 연속으로 확인한 위험 해소 시간을0.3초 적용한다.
            self.blocked=False;self.resume_at=now;self.reason='관측 차체의 회전 구간 이탈 확인 후 재개'
            result.update(stop=False,reason=self.reason)
        return result


class ResponsiveTurnGuard(FastTurnGuard):
    """실제 관측한 추월 차체와 여러 재출발 속도의 미래 점유가 모두 비면 재개.

    이전처럼 상대가 회전 경로 전체의 가장 북쪽을 지날 때까지 기다리지 않는다.
    관측 손실은 해제가 아니며, 시험 객체의 출발/종료 설정을 받지 않는다.
    """
    def __init__(self):
        super().__init__();self.local_clear_since=None

    def update(self,now,ego,tracks,route,index,free_speed):
        result=super().update(now,ego,tracks,route,index,free_speed)
        if not self.blocked:return result
        threat=next((t for t in tracks if t['id']==self.threat_id and t['observed'] and t.get('age_s',0)<=.2),None)
        clear=threat is not None and threat['vy']<-.5 and threat['hi'][1]<ego['y']-2.9
        if clear:
            own=rectangle(dict(**ego,yaw=route[index]['yaw']),(2.4,1.08),margin=.1)
            for t in tracks:
                if t['hits']<3:continue
                lo,hi=t['lo'],t['hi'];poly=[(lo[0],lo[1]),(hi[0],lo[1]),(hi[0],hi[1]),(lo[0],hi[1])]
                # 정적 보도 기둥은 기존0.5m 예측 여유 유지. 이동 위협에는0.8m 적용.
                clearance=.8 if math.hypot(t['vx'],t['vy'])>.5 else .5
                if polygon_distance(own,poly)<.7 or min(predicted_gap(ego,t,route,index,v) for v in (.7,1.5,max(1.5,min(free_speed,3.4))))<clearance:
                    clear=False;break
        if not clear:self.local_clear_since=None
        elif self.local_clear_since is None:self.local_clear_since=now
        elif now-self.local_clear_since>=.2 and ego['speed']<.15:
            self.blocked=False;self.passed=True;self.resume_at=now
            self.reason='관측 추월 차체 이탈·재출발 경로 여유 확인'
            result.update(stop=False,reason=self.reason,passage_observed=True)
        return result
