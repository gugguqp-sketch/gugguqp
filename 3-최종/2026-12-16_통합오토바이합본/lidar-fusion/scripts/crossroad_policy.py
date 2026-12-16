"""두 차량·동폭·직진·전방 정지 표지 시험용 차량별 메시지 기반 정책.
실제 무선/전체 도로교통법 구현 아님. 중앙 진행 순서 지정 없음.
"""
import math

class CrossroadPolicy:
    def __init__(self,name,start):
        self.name=name;self.start=start;self.phase='APPROACH';self.ready_at=None;self.reason='정지 표지 접근'
    def step(self,now,stopped,cleared,peer):
        if peer is None or not 0<=now-peer['time']<=.5:
            raise RuntimeError('상대 메시지 누락/시간 초과: 진행 중단')
        if self.phase=='APPROACH' and stopped:
            self.phase='STOPPED';self.ready_at=now
        if self.phase in ('STOPPED','YIELD') and peer['ready_at'] is not None:
            a=math.radians(self.start['yaw']);dx=peer['origin']['x']-self.start['x'];dy=peer['origin']['y']-self.start['y']
            peer_right=-math.sin(a)*dx+math.cos(a)*dy>0 # CARLA 좌표의 오른쪽
            delta=self.ready_at-peer['ready_at']
            self_first=(delta<0) if abs(delta)>1 else not peer_right
            if peer['phase'] in ('CLEARED','DONE'):
                self.phase='GO';self.reason='상대 후미 교차로 이탈 통보'
            elif not self_first:
                self.phase='YIELD';self.reason='먼저 정지한 상대 또는 동시 도착 우측 상대에 양보'
            elif peer['phase']=='YIELD':
                self.phase='GO';self.reason='상대 양보 확인 후 진입'
        if self.phase=='GO' and cleared:self.phase='CLEARED';self.reason='후미까지 교차로 이탈'
        return self.phase
    def message(self,now):
        return dict(sender=self.name,time=now,origin=self.start,phase=self.phase,ready_at=self.ready_at)
