"""지정 출현 좌표 없이 자기 경로와 일반 LiDAR 후보의 미래 점유를 검사한다."""
import math
from yongam_routes import rectangle
from t_junction_fixture import polygon_distance


def supported_route(route,index):
    """현재 검증 범위인 12m 직선 구간인지 판단. 세계좌표/도로ID에 의존하지 않음."""
    if index>=len(route):return False
    origin=route[index];distance=0.;previous=origin
    for p in route[index:]:
        distance+=math.hypot(p['x']-previous['x'],p['y']-previous['y']);previous=p
        if p.get('parking') or p.get('parking_approach'):return False
        if abs((p['yaw']-origin['yaw']+180)%360-180)>2:return False
        if distance>=12:break
    return not origin.get('parking') and not origin.get('parking_approach')


def observed_free_box(ego,points,lo,hi):
    """예상 점유 내부를 지나 1m 이상 뒤에 도달한 서로 다른 실제 광선3개 요구.

    후보가 사라졌다는 사실만으로 빈 공간으로 처리하지 않는다. 물체 전체의
    비존재를 증명하는 완전한 점유격자는 아니며 제한 시험용 관측 근거다.
    """
    if 'z' not in ego:return False
    origin=(ego['x'],ego['y'],ego['z']+2.2);rays=set()
    for p in points:
        v=[p[k]-origin[k] for k in range(3)];distance=math.sqrt(sum(x*x for x in v))
        if distance<2:continue
        enter,leave=0.,1.
        for k in range(3):
            inset=(hi[k]-lo[k])*.2;a=lo[k]+inset;b=hi[k]-inset
            if abs(v[k])<1e-8:
                if not a<=origin[k]<=b:leave=-1;break
            else:
                x,y=sorted(((a-origin[k])/v[k],(b-origin[k])/v[k]));enter=max(enter,x);leave=min(leave,y)
        if 0<enter<=leave and leave<1-1/distance:
            rays.add(tuple(round(x/distance,3) for x in v))
            if len(rays)>=3:return True
    return False


class RouteObstacleGuard:
    def __init__(self):
        self.blocked=False;self.clear_since=None;self.last_ids=set();self.last_boxes={}

    def update(self,now,ego,tracks,route,index,free_speed,fresh=True,visibility_points=()):
        if not fresh:return dict(stop=True,ids=[],reason='라이다 갱신 지연으로 진행 보류')
        speed=max(ego['speed'],min(free_speed,3.))
        horizon=max(12.,ego['speed']*.4+ego['speed']**2/8+4.)
        # 관측이 끊긴 후보는 기존 정지를 유지할 수 있지만 새 위험을 만들지는 않는다.
        candidates=[t for t in tracks if t['hits']>=3 and t.get('age_s',0)<.8 and
                    (t.get('observed',True) or self.blocked and t['id'] in self.last_ids)]
        ids=set();distance=0.;previous=(ego['x'],ego['y']);first_conflict_m=None
        for p in route[index::2]:
            distance+=math.dist(previous,(p['x'],p['y']));previous=(p['x'],p['y'])
            if distance>horizon:break
            arrival=distance/max(speed,.7)
            if arrival>4:break
            body=rectangle(p,(2.4,1.08),margin=.2)
            for t in candidates:
                # 어느 쪽에서 출현했는지나 물체 종류를 요구하지 않는다.
                # 얇은 벽/노면의 반사점 범위 변화는 물체 이동으로 외삽하지 않는다.
                stable=t.get('velocity_confirmed',True) and min(t['hi'][k]-t['lo'][k] for k in (0,1))>.08 and t['hi'][2]-t['lo'][2]>.25
                moving=stable and math.hypot(t.get('vx',0),t.get('vy',0))>.4
                dt=min(arrival,2.5) if moving else 0.;padding=.35 if moving else .1
                lo=[t['lo'][k]+t.get(('vx','vy')[k],0)*dt-padding for k in (0,1)]
                hi=[t['hi'][k]+t.get(('vx','vy')[k],0)*dt+padding for k in (0,1)]
                box=[lo,(hi[0],lo[1]),hi,(lo[0],hi[1])]
                if polygon_distance(body,box)<(.25 if moving else .1):
                    ids.add(t['id'])
                    if first_conflict_m is None:
                        first_conflict_m = distance
        reason = '관측된 경로 점유 해소'
        if ids:
            reason = '관측 후보와 자기 경로의 미래 점유 겹침'
            self.blocked=True;self.last_ids=ids;self.clear_since=None
            for t in candidates:
                if t['id'] in ids and t.get('observed',True):self.last_boxes[t['id']]=(now,dict(t))
        elif self.blocked:
            observed={t['id'] for t in tracks if t.get('observed')}
            known=[self.last_boxes[i] for i in self.last_ids if i in self.last_boxes]
            ray_clear=bool(known) and len(known)==len(self.last_ids)
            if ray_clear:
                for seen,t in known:
                    dt=min(2.,max(0.,now-seen));lo=[t['lo'][k]+t.get(('vx','vy','vz')[k],0)*dt for k in range(3)];hi=[t['hi'][k]+t.get(('vx','vy','vz')[k],0)*dt for k in range(3)]
                    if not observed_free_box(ego,visibility_points,lo,hi):ray_clear=False;break
            if not self.last_ids.intersection(observed) and not ray_clear:
                self.clear_since=None
                reason = '이전 위험 후보가 LiDAR 관측에서 사라짐 · 통과 공간 관측 대기'
            elif self.clear_since is None:
                self.clear_since=now
                reason = '경로 해소 확인 중'
            elif now-self.clear_since>=.5:
                self.blocked=False;self.last_ids=set();self.last_boxes={}
            else:
                reason = '경로 해소 확인 중'
        return dict(stop=self.blocked,ids=sorted(ids or self.last_ids),reason=reason,
                    first_conflict_m=first_conflict_m)
