"""서쪽 정차 물체의 가림 사전 감속과 관측된 횡단 물체 정지/해제.

보행자 종류를 분류하는 인식기가 아니며 입력은 일반 라이다 후보와 자기 상태뿐이다.
"""
import math


class OcclusionApproach:
    def __init__(self,speed_cap=2.5):self.obstacles={};self.speed_cap=speed_cap

    def update(self,now,ego,tracks,free_speed):
        for t in tracks:
            if t['hits']>=5 and t['observed'] and math.hypot(t['vx'],t['vy'])<.7 and -6.7<t['lo'][1]<-3.3 and t['hi'][1]<-3.3:
                self.obstacles[t['id']]=dict(lo=t['lo'],hi=t['hi'],time=now)
        self.obstacles={i:t for i,t in self.obstacles.items() if now-t['time']<5 and ego['x']-2.4>t['lo'][0]-1.}
        nearby=[t for t in self.obstacles.values() if -3<ego['x']-2.4-t['hi'][0]<9]
        return dict(target_m_s=min(free_speed,self.speed_cap) if nearby else free_speed,reason='관측된 정차 물체 옆 가림 구역 사전 감속' if nearby else '가림 사전 감속 구간 아님')


class CrossingGuard:
    def __init__(self):
        self.origins={};self.blocked=False;self.passed=False;self.threat_id=None
        self.clear_since=None;self.stop_at=None;self.resume_at=None;self.allow_opposite_side_release=True;self.noncompact_tracks=set();self.clear_hold_s=.6

    def near_large_track(self,t,tracks):
        for other in tracks:
            moving=other['hits']>=6 and abs(other['vx'])>1.5
            if other['id']==t['id'] or (other['id'] not in self.noncompact_tracks and not moving) or other.get('age_s',0)>.5:continue
            dx=max(0.,other['lo'][0]-t['hi'][0],t['lo'][0]-other['hi'][0]);dy=max(0.,other['lo'][1]-t['hi'][1],t['lo'][1]-other['hi'][1])
            if math.hypot(dx,dy)<(3. if moving else 1.5):return True
        return False

    def update(self,now,ego,tracks):
        threat=None
        for t in tracks:
            cy=(t['lo'][1]+t['hi'][1])/2
            if t['observed']:self.origins.setdefault(t['id'],cy)
            if t['observed'] and (t['hi'][0]-t['lo'][0]>=1.5 or t['hi'][1]-t['lo'][1]>=2.):self.noncompact_tracks.add(t['id'])
            if t['hits']<3:continue
            if self.allow_opposite_side_release and self.blocked and t['id']==self.threat_id and t['observed'] and t['lo'][1]>.45:
                self.passed=True
            gap=ego['x']-2.4-t['hi'][0]
            compact=t['hi'][0]-t['lo'][0]<1.5 and t['hi'][1]-t['lo'][1]<2.
            movement=cy-self.origins.get(t['id'],cy)
            lateral_risk=t['lo'][1]-.3<-.42 and t['hi'][1]+max(0.,t['vy'])*2.+.3>-2.88
            if t['observed'] and t['hi'][1]>-3. and t['id'] not in self.noncompact_tracks and not self.near_large_track(t,tracks) and self.origins.get(t['id'],cy)<-3.3 and compact and movement>.4 and t['vy']>.45 and abs(t['vx'])<1.5 and 0<gap<14 and lateral_risk:threat=t
        if threat is not None and self.resume_at is None:
            if not self.blocked:self.stop_at=now
            self.blocked=True;self.threat_id=threat['id'];self.clear_since=None
        if self.blocked and self.passed and threat is None:
            if self.clear_since is None:self.clear_since=now
            if now-self.clear_since>=self.clear_hold_s:self.blocked=False;self.resume_at=now
        return dict(stop=self.blocked,passage_observed=self.passed,threat_id=self.threat_id,
                    reason='관측 횡단 물체의 진로 접근으로 정지' if self.blocked else '관측 횡단 통과·추가 위험 해소 확인' if self.resume_at is not None else '횡단 위험 관측 없음')


class RetreatGuard(CrossingGuard):
    """접근한 작은 물체의 후퇴와 원래 보도 영역 복귀를 관측한 뒤 해제."""
    def __init__(self,sidewalk_edge_y=-6.6,opposite_release_y=None):
        super().__init__();self.allow_opposite_side_release=False;self.sidewalk_edge_y=sidewalk_edge_y;self.deepest_y=-1e9;self.retreat_seen=False;self.last_target=None
        # 선택(무단횡단 시나리오): 정지시킨 물체가 A 차로를 완전히 벗어나 맞은편 차로(y>opposite_release_y)로
        # 계속 멀어지는 것을 관측해도 해제 근거로 인정. 기본 None 이면 기존처럼 원래 보도 복귀만 인정.
        self.opposite_release_y=opposite_release_y;self.crossed_seen=False

    def update(self,now,ego,tracks):
        matching=next((t for t in tracks if t['id']==self.threat_id and t['observed']),None)
        if self.blocked and matching is None and self.last_target is not None:
            last=self.last_target;dt=now-last['time']
            if 0<dt<1.:
                matches=[t for t in tracks if t['observed'] and t['hits']>=3 and t['hi'][0]-t['lo'][0]<1.5 and math.dist([(t['lo'][i]+t['hi'][i])/2 for i in (0,1)],[last['x']+last['vx']*dt,last['y']+last['vy']*dt])<1.2]
                if matches:matching=min(matches,key=lambda t:abs((t['lo'][0]+t['hi'][0])/2-last['x']));self.threat_id=matching['id']
        if self.blocked and matching is not None:
            cy=(matching['lo'][1]+matching['hi'][1])/2;self.deepest_y=max(self.deepest_y,cy)
            if matching['vy']<-.3 and self.deepest_y-cy>.65:self.retreat_seen=True
            if self.retreat_seen and matching['hi'][1]<self.sidewalk_edge_y-.2:self.passed=True
            if self.beyond_opposite(matching) and matching['vy']>.2:self.passed=True;self.crossed_seen=True
        result=super().update(now,ego,tracks)
        target=next((t for t in tracks if t['id']==self.threat_id and t['observed']),None)
        if target is not None:
            cy=(target['lo'][1]+target['hi'][1])/2;self.deepest_y=max(self.deepest_y,cy)
            self.last_target=dict(time=now,x=(target['lo'][0]+target['hi'][0])/2,y=cy,vx=target['vx'],vy=target['vy'])
        if self.resume_at is not None:result['reason']='관측된 후퇴·원래 보도 복귀·진행 공간 해소 확인'
        if self.crossed_seen and self.resume_at is not None:result['reason']='관측된 맞은편 차로 건너감·진행 공간 해소 확인'
        result.update(retreat_observed=self.retreat_seen,return_observed=self.passed)
        if self.opposite_release_y is not None:result['crossed_observed']=self.crossed_seen
        return result

    def beyond_opposite(self,t):
        return self.opposite_release_y is not None and t['lo'][1]>self.opposite_release_y


class RapidRetreatGuard(RetreatGuard):
    """가림에서 늦게 분리된 작은 물체의 첫 두 관측 이동도 제동에 사용한다.

    속도 추정기가4회 관측을 채우기 전이라도 일관된 횡방향 변위가 있으면 대응.
    물체 종류/실제 보행자 위치/출발 시각을 읽지 않는다.
    """
    def __init__(self,clear_hold_s=.6):
        if not math.isfinite(clear_hold_s) or clear_hold_s<.2:raise ValueError('보도 복귀 후 확인 시간은0.2초 이상 필요')
        super().__init__();self.first_observations={};self.clear_hold_s=clear_hold_s

    def update(self,now,ego,tracks):
        for t in tracks:
            if not t['observed']:continue
            x,y=[(t['lo'][k]+t['hi'][k])/2 for k in (0,1)]
            first=self.first_observations.setdefault(t['id'],dict(x=x,y=y,time=now))
            dt=now-first['time'];dx=x-first['x'];dy=y-first['y'];gap=ego['x']-2.4-t['hi'][0]
            compact=t['hi'][0]-t['lo'][0]<1.5 and t['hi'][1]-t['lo'][1]<2.
            crossing=first['y']<-2.6 and dy>.4 and dy/dt>.45 if dt>0 else False
            occupied=t['lo'][1]<-.42 and t['hi'][1]>-2.88 and 0<gap<ego['speed']*.35+ego['speed']**2/8+2.5
            if self.resume_at is None and t['id'] not in self.noncompact_tracks and not self.near_large_track(t,tracks) and compact and t['hits']>=2 and .1<dt<1.2 and (crossing or occupied) and abs(dx)/dt<1.5 and 0<gap<14 and t['hi'][1]>-2.88 and not self.beyond_opposite(t):
                if not self.blocked:self.stop_at=now
                self.blocked=True;self.threat_id=t['id'];self.clear_since=None
        return super().update(now,ego,tracks)


def configured_crossing_guard(responsive,clear_hold_s,opposite_release_y=None):
    """관측 대응 방식과 복귀 확인 시간을 독립적으로 설정한다.

    opposite_release_y: 무단횡단 선택 시나리오에서만 지정(맞은편 차로 건너감도 해제 근거). 기본 None.
    """
    if not math.isfinite(clear_hold_s) or clear_hold_s<.2:raise ValueError('보도 복귀 후 확인 시간은0.2초 이상 필요')
    guard=RapidRetreatGuard(clear_hold_s=clear_hold_s) if responsive else RetreatGuard()
    guard.clear_hold_s=clear_hold_s;guard.opposite_release_y=opposite_release_y
    return guard
