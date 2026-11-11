"""표시·평가 전용 분석. 제어 목표를 만들거나 상대 actor 정답을 읽지 않는다."""
import math


def focus_metrics(ego,tracks,ids):
    """현재 판단 추적기의 후보만 선택. 다른 추적기의 같은 ID와 혼합하지 않음."""
    candidates=[t for t in tracks if t['id'] in ids]
    if not candidates:return None
    t=min(candidates,key=lambda t:math.hypot((t['lo'][0]+t['hi'][0])/2-ego['x'],(t['lo'][1]+t['hi'][1])/2-ego['y']))
    x,y=[(t['lo'][k]+t['hi'][k])/2 for k in (0,1)]
    dx,dy=x-ego['x'],y-ego['y'];distance=math.hypot(dx,dy)
    angle=math.radians(ego['yaw']);speed=ego.get('speed_m_s',0.)
    closing=0. if distance<1e-6 else -((t.get('vx',0.)-speed*math.cos(angle))*dx+(t.get('vy',0.)-speed*math.sin(angle))*dy)/distance
    stable=t.get('hits',0)>=4 and t.get('velocity_confirmed',True) and t.get('age_s',1.)<=.2 and t.get('observed',False) and min(t['hi'][k]-t['lo'][k] for k in (0,1))>=.08
    return dict(id=t['id'],center_distance_m=distance,closing_m_s=closing if stable else None,
                motion='접근 중' if stable and closing>.3 else '멀어짐' if stable and closing<-.3 else '상대 이동 작음' if stable else '추정 불안정',
                stable=stable,age_s=t.get('age_s'),hits=t.get('hits'),saturated=bool(t.get('saturated')),speed_cap=t.get('speed_cap'))


class ReactionTimeline:
    """매 제어 프레임의 실제 판단/제동/속도에서 이벤트 시점을 기록한다."""
    def __init__(self):self.episodes=[];self.active=None

    def update(self,row,decision):
        now=row.get('sim_s')
        if now is None:return
        kind=decision.get('kind');active=bool(decision.get('active'))
        if active and (self.active is None or self.active['kind']!=kind):
            self.active=dict(kind=kind,label=decision.get('label',kind),risk_at=now,brake_at=None,stopped_at=None,clear_at=None,resumed_at=None,
                             source=decision.get('source'),candidate_ids=list(decision.get('ids',[])))
            self.episodes.append(self.active)
        if self.active is None:return
        e=self.active
        if row.get('brake',0.)>.05 and e['brake_at'] is None:e['brake_at']=now
        if e['brake_at'] is not None and row.get('speed_m_s',1.)<.1 and e['stopped_at'] is None:e['stopped_at']=now
        if not active and e['clear_at'] is None:e['clear_at']=now
        if e['clear_at'] is not None and row.get('speed_m_s',0.)>.3 and row.get('throttle',0.)>0:
            e['resumed_at']=now;self.active=None

    def report(self):
        result=[]
        for episode in self.episodes[-12:]:
            e=dict(episode)
            e['brake_latency_s']=None if e['brake_at'] is None else e['brake_at']-e['risk_at']
            e['resume_latency_s']=None if e['resumed_at'] is None or e['clear_at'] is None else e['resumed_at']-e['clear_at']
            result.append(e)
        return result


def slim(value):
    """그래프/시점 조회용. 센서 점군은 원본 telemetry.jsonl에 보존한다."""
    return {k:value.get(k) for k in ('frame','sim_s','ego','phase','reason','decision','evaluation','timeline')}
