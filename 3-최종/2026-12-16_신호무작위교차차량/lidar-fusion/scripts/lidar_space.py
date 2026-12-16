"""지하층 전용. 차량 좌표계의 한 회전 분량 XYZ와 차체 치수만 입력받는다."""
import math
import numpy as np


def rot(yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return np.array([[c,s],[-s,c]])


def groups(values, step):
    v=np.sort(values)
    return [g for g in np.split(v,np.flatnonzero(np.diff(v)>step)+1) if len(g)>=6]


class Pillars:
    """평행한 기둥 열을 따라 진입하는 주차층. 첫 스캔에서 만든 지역 좌표계를 유지한다."""
    half=.314  # 사각 기둥 반폭(m). 설치 위치, 간격은 입력받지 않는다.

    def __init__(self):
        self.landmarks=[]
        self.pose=np.zeros(3)
        self.delta=np.zeros(3)
        self.row=None

    def discover(self,q):
        # 통로 양쪽에 마주 보는 기둥만 등록
        pairs=[]
        for side in (-1,1):
            y=side*q[:,1]
            mask=(y>2.55)&(y<4.35)&(q[:,0]>self.pose[0]+.8)&(q[:,0]<self.pose[0]+9)
            points=[]
            for g in groups(q[mask,0],.26):
                cut=q[mask&(q[:,0]>=g[0])&(q[:,0]<=g[-1])]
                if g[-1]-g[0]<.8 and len(cut)>10:
                    points.append((g[0]+self.half,side*(min(side*cut[:,1])+self.half)))
            pairs.append(points)
        for x,y in pairs[0]:
            for u,v in pairs[1]:
                if abs(x-u)<.32 and all(abs(x-a)>1 for a,b in self.landmarks):
                    if self.row is None:
                        self.row=(v-y)/2
                    self.landmarks.extend([((x+u)/2,-self.row),((x+u)/2,self.row)])

    def update(self,xyz,scan):
        high=xyz[(xyz[:,2]>.51)&(xyz[:,2]<1.33),:2]
        if not self.landmarks:
            self.discover(high)
        if not self.landmarks:
            return False
        old=self.pose
        guess=old+self.delta
        landmarks=np.array(self.landmarks)
        for _ in range(5):
            v=high@rot(guess[2])
            q=v+guess[:2]
            jac=[]
            res=[]
            matched=set()
            for i,center in enumerate(landmarks):
                diff=q-center
                ids=np.flatnonzero((np.abs(diff[:,0])<.61)&(np.abs(diff[:,1])<.61))
                if len(ids)<5:continue
                for k in (0,1):
                    if abs(guess[k]-center[k])<.45:continue
                    target=math.copysign(self.half,guess[k]-center[k])
                    err=target-diff[ids,k]
                    use=ids[(abs(err)<(.23 if _==0 else .06))&(abs(diff[ids,1-k])<.302)]
                    if len(use)<3:continue
                    residual=target-diff[use,k]
                    jac.append([1-k,k,(-1 if not k else 1)*np.median(v[use,1-k])])
                    res.append(np.median(residual))
                    matched.add(i)
            if len(matched)<2 or len(jac)<3:return False
            inc,_,rank,_sv=np.linalg.lstsq(jac,res,rcond=None)
            if rank<3:return False
            guess+=inc
            if np.linalg.norm(inc)<.0002:break
        if np.linalg.norm(guess-old)>.36 or np.median(np.abs(res))>.04:return False
        self.delta=.7*(guess-old)+.3*self.delta
        self.pose=guess
        if scan:self.discover(high@rot(guess[2])+guess[:2])
        return True


class Space:
    def __init__(self,geo,length,width,offset,dt):
        self.nav=Pillars()
        self.rear=-geo['rear_x_m']
        self.wheelbase=geo['wheelbase_m']
        self.lock=math.radians(geo['max_angle_deg'])
        self.length,self.width,self.offset,self.dt=length,width,offset,dt
        self.phase='scan'
        self.target=None
        self.events={}
        self.v=self.steer=0.
        self.still=self.missing=self.blocked=self.lost=0
        self.candidate=[]
        self.gap=self.radius=None

    def search(self,obs,ground):
        x,y,yaw=self.nav.pose
        row=self.nav.row
        band=obs[(obs[:,1]>row+.36)&(obs[:,1]<row+self.length+.15)]
        spans=groups(band[:,0],.24)
        for a,b in zip(spans,spans[1:]):
            lo,hi=a[-1],b[0]
            mid=(hi+lo)/2
            if not (self.width+.55<hi-lo<4.25 and abs(mid-x)<1.45):continue
            # 기둥이나 작은 장애물이 겹치는 후보 제외
            if np.any((abs(obs[:,0]-mid)<self.width/2+.15)&(obs[:,1]>row-.45)&(obs[:,1]<row+self.length+.16)):continue
            rel=(ground-[mid,row])/[self.width,self.length+.12]+[.5,0]
            rel=rel[((rel>=0)&(rel<1)).all(1)]
            if len(np.unique((rel*3).astype(int),axis=0))<9:continue
            return float(mid),float(hi-lo)
        return None

    def plan(self,obs):
        # 후진 시작 위치와 조향을 바꾸며 차체 네 면과 장애물 사이 최소 여유를 비교
        x,y,yaw=self.nav.pose
        obstacles=obs[(np.abs(obs[:,0]-self.target)<12)&(obs[:,1]>-5)]
        obstacles=np.unique(np.round(obstacles/.06),axis=0)*.06
        options=[]
        for radius in np.arange(3.85,5.36,.15):
            if self.wheelbase/math.tan(self.lock)>radius:continue
            th=np.linspace(0,np.pi/2,44)
            s,c=np.sin(th),np.cos(th)
            u=self.target+radius*(1-s)
            v=y+radius*(1-c)
            a=obstacles[:,0,None]-u
            b=obstacles[:,1,None]-v
            dx=np.abs(a*c-b*s-self.rear-self.offset)-self.length/2
            dy=np.abs(a*s+b*c)-self.width/2
            margin=float(np.maximum(dx,dy).min())
            if margin>.075:options.append((margin-.045*abs(radius-4.45),float(radius),margin))
        if not options:return False
        _,self.radius,self.clearance=max(options)
        self.start_y=y
        self.stop=self.target+self.radius+self.rear
        return True

    def step(self,raw,now):
        # 반환값 조향, 가속, 제동, 후진
        rev=self.phase in ('reverse','settle','parked')
        brake=(0.,0.,.88,rev)
        if self.phase in ('parked','no-space','lost'):return brake
        xyz=np.frombuffer(raw,dtype='<f4').reshape(-1,4)[:,:3] if raw is not None and len(raw)%16==0 else np.empty((0,3))
        xyz=xyz[np.isfinite(xyz).all(1)]
        scan=self.phase in ('scan','approach')
        if len(xyz)<500 or not self.nav.update(xyz,scan):
            self.missing+=1
            self.nav.delta*=.45
            if self.missing>=8:self.phase='lost'
            return brake
        self.missing=0
        x,y,yaw=self.nav.pose
        self.v=float(np.linalg.norm(self.nav.delta[:2])/self.dt)
        h=xyz[:,2]
        obj=xyz[(h>-1.58)&(h<.3)]
        obj=obj[(abs(obj[:,0])>self.length/2+.04)|(abs(obj[:,1])>self.width/2+.04)]
        near=(abs(obj[:,1])<self.width/2+.07)&(abs(obj[:,0])<self.length/2+.4+self.v**2/8)
        danger=near&((obj[:,0]<0) if rev else (obj[:,0]>0))
        self.blocked=5 if danger.sum()>=3 else max(self.blocked-1,0)
        if self.blocked:return brake
        if self.target is not None and self.phase in ('approach','shift','reverse'):
            # 선택 후 들어온 장애물도 점검한다. 가려진 곳을 빈 곳으로 재판정하지 않는다.
            obs=obj[:,:2]@rot(yaw)+[x,y]
            inside=(np.abs(obs[:,0]-self.target)<self.width/2+.10)&(obs[:,1]>self.nav.row-.2)&(obs[:,1]<self.nav.row+self.length+.16)
            if inside.sum()>=3:
                self.blocked=5
                self.still=0
                return brake
        if self.phase=='scan':
            obs=obj[:,:2]@rot(yaw)+[x,y]
            floor=xyz[(h<-1.68)&(h>-1.91),:2]@rot(yaw)+[x,y]
            cand=self.search(obs,floor)
            if not cand or (self.candidate and abs(cand[0]-self.candidate[-1])>.16):
                self.candidate=[]
            if cand:
                self.candidate.append(cand[0])
                if len(self.candidate)>=4:
                    self.target=float(np.median(self.candidate))
                    self.gap=cand[1]
                    if self.plan(obs):
                        self.phase='approach'
                        self.events['selected_s']=now
                    else:self.target=None
            if x>19 and self.target is None:
                self.phase='no-space'
                return brake
        if self.phase in ('scan','approach'):
            dist=self.stop-x if self.target is not None else 20-x
            if dist>.052:
                err=min(1.9,max(.36,dist*.95))-self.v
                return float(np.clip(-.42*y-1.45*yaw,-.28,.28)),min(.36,max(0,err*.43)),min(.55,max(0,-err*.5)),False
            self.phase='shift'
        if self.phase=='shift':
            self.still=self.still+1 if self.v<.05 else 0
            if self.still*self.dt<.5:return brake
            self.phase='reverse'
            self.events['reverse_s']=now
        if self.phase=='settle':
            if self.v<.035:
                self.phase='parked'
                self.events['parked_s']=now
            return brake
        # 차 앞면이 기둥 열 안으로 들어오도록 정렬
        remain=self.nav.row+self.length/2+.062+self.offset-y
        if remain<=self.v*self.dt*.55+.005:
            self.phase='settle'
            return 0.,0.,.9,True
        rx=x-self.rear*math.cos(yaw)-self.target
        ry=y-self.rear*math.sin(yaw)-self.start_y
        r=self.radius
        theta=min(math.pi/2,max(0.,math.atan2(r-rx,r-ry)))
        look=1.52
        ahead=theta+look/r
        if ahead<math.pi/2:
            tx,ty=r*(1-math.sin(ahead)),r*(1-math.cos(ahead))
        else:tx,ty=0.,max(ry,r-(math.pi/2-theta)*r)+look
        dx,dy=tx-rx,ty-ry
        angle=math.atan2(2*self.wheelbase*(dy*math.cos(yaw)-dx*math.sin(yaw)),dx*dx+dy*dy)
        self.steer+=max(-2*self.dt,min(2*self.dt,max(-1.,min(1.,angle/self.lock))-self.steer))
        err=min(1.45,max(.55,remain*1.35))-self.v
        return self.steer,min(.36,max(0.,err*.46)),min(.4,max(0.,-err*.5)),True
