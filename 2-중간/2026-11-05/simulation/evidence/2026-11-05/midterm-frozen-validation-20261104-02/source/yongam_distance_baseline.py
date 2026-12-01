"""비교용 보수 기준방법: 같은 관측 후보의 현재 거리/회랑만 사용.

미래 경로 점유·가림 사전 감속은 사용하지 않는다. 시험관리 정답 입력 없음.
이 기준방법은 안전 보장 방법이 아니며 실제 차체 평가/중단 기준은 유지한다.
"""
import math
from yongam_entry_guard import ResponsiveTurnGuard
from yongam_pedestrian_guard import RapidRetreatGuard


class DistanceTurnGuard(ResponsiveTurnGuard):
    def update(self,now,ego,tracks,route,index,free_speed):
        nearby=[]
        for t in tracks:
            if t['hits']<3 or not t['observed'] or t.get('age_s',1)>.3 or t['vy']>-.5:continue
            x,y=[(t['lo'][k]+t['hi'][k])/2 for k in (0,1)]
            if abs(x-ego['x'])<8 and math.hypot(x-ego['x'],y-ego['y'])<14:nearby.append(t)
        if nearby:
            if not self.blocked:self.stop_at=now;self.resume_at=None;self.passed=False
            self.threat_id=nearby[0]['id'];self.blocked=True;self.clear_since=None
        elif self.blocked:
            if self.clear_since is None:self.clear_since=now
            if now-self.clear_since>=1.:
                self.blocked=False;self.passed=True;self.resume_at=now
        return dict(stop=self.blocked,threat_id=self.threat_id,passage_observed=self.passed,
                    reason='거리 기준: 이동 후보14m 이내 보수 정지' if self.blocked else '거리 기준: 근접 후보 해소 확인')


class DistanceCrossingGuard(RapidRetreatGuard):
    def update(self,now,ego,tracks):
        nearby=[]
        for t in tracks:
            compact=t['hi'][0]-t['lo'][0]<1.5 and t['hi'][1]-t['lo'][1]<2.
            gap=ego['x']-2.4-t['hi'][0]
            if t['hits']>=2 and t['observed'] and t.get('age_s',1) <=.3 and compact and 0<gap<12 and t['lo'][1]<-.42 and t['hi'][1]>-2.88:
                nearby.append(t)
        if nearby:
            if not self.blocked:self.stop_at=now;self.resume_at=None;self.passed=False
            self.threat_id=nearby[0]['id'];self.blocked=True;self.clear_since=None
        elif self.blocked:
            if self.clear_since is None:self.clear_since=now
            if now-self.clear_since>=1.:
                self.blocked=False;self.passed=True;self.resume_at=now
        # 평가 시 현재방법의 '후퇴 관측'과 혼동하지 않도록 이 값은False로 유지.
        return dict(stop=self.blocked,threat_id=self.threat_id,passage_observed=self.passed,
                    retreat_observed=False,return_observed=False,
                    reason='거리 기준: 현재 회랑12m 이내 후보 정지' if self.blocked else '거리 기준: 현재 회랑 해소 확인')
