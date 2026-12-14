"""오토바이 시험 경로/조향 치수와 관측 기반 좌회전 위험 정지.

경로는 시험 M에만 전달한다. TurnGuard는 상대 경로/ID/출발 조건을 받지 않는다.
"""
import math
from yongam_routes import rectangle
from t_junction_fixture import polygon_distance


def smooth(t):
    t=max(0.,min(1.,t));return 10*t**3-15*t**4+6*t**5


def motorcycle_route(m,start_y=45.,shift_start_y=34.,shift_end_y=19.,approach=False):
    points=[]
    for i in range(int((start_y+45.)/.5)+1):
        y=start_y-i*.5
        if y>=-13.6:
            x=1.65 if approach else 1.65-2.4*smooth((shift_start_y-y)/(shift_start_y-shift_end_y))
        else:x=-.75+2.4*smooth((-17.-y)/15.)
        points.append(dict(x=x,y=y,z=0.,yaw=-90.,pitch=0.,roll=0.,road_id=0,lane_id=0,s=i*.5,lane_width=3.3))
    for a,b in zip(points,points[1:]):a['yaw']=math.degrees(math.atan2(b['y']-a['y'],b['x']-a['x']))
    return points


def motorcycle_geometry(vehicle):
    """이 모델의 가상4바퀴 위치에서 실제1.39m 차축을 검증. 승용차 치수 사용 안 함."""
    tr=vehicle.get_transform();yaw=math.radians(tr.rotation.yaw);wheels=vehicle.get_physics_control().wheels
    if vehicle.attributes.get('number_of_wheels')!='2':raise RuntimeError('이륜차 속성 확인 실패')
    candidates=[]
    for scale in (1.,.01):
        local=[dict(x=(w.position.x*scale-tr.location.x)*math.cos(yaw)+(w.position.y*scale-tr.location.y)*math.sin(yaw),
                    y=-(w.position.x*scale-tr.location.x)*math.sin(yaw)+(w.position.y*scale-tr.location.y)*math.cos(yaw),angle=w.max_steer_angle) for w in wheels]
        front=[p for p in local if p['x']>0];rear=[p for p in local if p['x']<0]
        if not front or not rear:continue
        fx=sum(p['x'] for p in front)/len(front);rx=sum(p['x'] for p in rear)/len(rear)
        if not .8<fx-rx<2.1 or any(abs(p['y'])>.5 or abs(p['x'])>1.3 for p in local):continue
        if any(p['angle']<20 for p in front) or any(p['angle']>.1 for p in rear):continue
        candidates.append(dict(wheelbase_m=fx-rx,rear_x_m=rx,max_angle_deg=min(p['angle'] for p in front),raw_position_scale=scale,local_wheels=local))
    if len(candidates)!=1:raise RuntimeError('오토바이 차축 치수를 유일하게 확인하지 못함')
    return candidates[0]


def predicted_gap(ego,track,route,index,plan_speed,witness=None):
    """관측 이동과 자기 예정 경로의 시간별 점유 영역을 비교한다."""
    future=[];distance=0.;last=(ego['x'],ego['y'])
    for p in route[max(0,index-1):]:
        q=(p['x'],p['y']);distance+=math.dist(last,q);last=q
        if distance>plan_speed*4.5+1:break
        t=distance/plan_speed
        own=rectangle(p,(2.4,1.08),margin=.15)
        lo=[track['lo'][k]+track[('vx','vy')[k]]*t-.25 for k in range(2)]
        hi=[track['hi'][k]+track[('vx','vy')[k]]*t+.25 for k in range(2)]
        obj=[(lo[0],lo[1]),(hi[0],lo[1]),(hi[0],hi[1]),(lo[0],hi[1])]
        # 외접상자 거리는 다각형 거리의 하한: 이미 찾은 최솟값보다
        # 먼 쌍은 건너뛰어도 정확한 최소 거리/첫 witness는 변하지 않는다.
        best=min(future,default=1e9)
        dx=max(0.,min(x for x,y in own)-hi[0],lo[0]-max(x for x,y in own))
        dy=max(0.,min(y for x,y in own)-hi[1],lo[1]-max(y for x,y in own))
        if dx*dx+dy*dy>best*best+1e-12:continue
        gap=polygon_distance(own,obj);future.append(gap)
        if witness is not None and (not witness or gap<witness[0]['gap_m']):
            witness[:]=[dict(body=own,box=obj,arrival_s=t,gap_m=gap)]
        if gap==0.:return 0.
    return min(future,default=1e9)


def predicted_clear(ego,track,route,index,plan_speed,margin):
    """최소 거리>margin 여부만 검사. 하한으로 먼 쌍을 생략한다."""
    distance=0.;last=(ego['x'],ego['y'])
    for p in route[max(0,index-1):]:
        q=(p['x'],p['y']);distance+=math.dist(last,q);last=q
        if distance>plan_speed*4.5+1:break
        t=distance/plan_speed
        own=rectangle(p,(2.4,1.08),margin=.15)
        lo=[track['lo'][k]+track[('vx','vy')[k]]*t-.25 for k in range(2)]
        hi=[track['hi'][k]+track[('vx','vy')[k]]*t+.25 for k in range(2)]
        dx=max(0.,min(x for x,y in own)-hi[0],lo[0]-max(x for x,y in own))
        dy=max(0.,min(y for x,y in own)-hi[1],lo[1]-max(y for x,y in own))
        if margin>=0 and dx*dx+dy*dy>margin*margin+1e-12:continue
        obj=[(lo[0],lo[1]),(hi[0],lo[1]),(hi[0],hi[1]),(lo[0],hi[1])]
        if polygon_distance(own,obj)<=margin:return False
    return 1e9>margin


class TurnGuard:
    def __init__(self):
        self.blocked=False;self.passed=False;self.start_y={};self.clear_since=None
        self.threat_id=None;self.stop_at=None;self.resume_at=None;self.reason='회전 위험 관측 없음';self.evidence=None

    def update(self,now,ego,tracks,route,index,free_speed):
        threat=None
        for t in tracks:
            if t['hits']<3 or t['vy']>-.5:continue
            self.start_y.setdefault(t['id'],t['hi'][1])
            if t['observed'] and self.start_y[t['id']]-t['hi'][1]>5 and t['hi'][1]<-6:
                if self.blocked and t['id']==self.threat_id:self.passed=True
            if ego['x']<-6:continue
            witness=[]
            gap=predicted_gap(ego,t,route,index,max(ego['speed'],min(free_speed,1.5),.7),witness)
            if gap<.5:
                threat=t;self.evidence=witness[0] if witness else None
        if threat is not None and self.resume_at is None:
            if not self.blocked:self.stop_at=now
            self.threat_id=threat['id']
            self.blocked=True;self.clear_since=None;self.reason='뒤·옆 관측 물체와 회전 경로 겹침 예측'
        if self.blocked and self.passed and threat is None:
            if self.clear_since is None:self.clear_since=now
            if now-self.clear_since>=.8:
                self.blocked=False;self.resume_at=now;self.reason='관측된 통과와 위험 해소 확인 후 회전 재개'
        return dict(stop=self.blocked,reason=self.reason,threat_id=self.threat_id,passage_observed=self.passed)
