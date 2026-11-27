"""카메라(RGB) 영상으로 차선을 찾아 A 조향을 정하는 선택 기능 (설정 키 camera_lane).

numpy·OpenCV 없이 파이썬 기본 기능만 쓴다. 영상 전체가 아니라 바닥이 보이는 가로줄 몇 개만 훑는다.

1) 가로줄마다 노란 중앙선·흰 점선 색 픽셀 덩어리를 찾는다 (색 기준).
2) 그 픽셀을 카메라 위치·각도로 바닥(평면)에 투영해 차 기준 좌표(앞 x, 오른쪽 y, m)로 바꾼다.
3) 노란선 점들에 직선 y=a+bx 를 맞추고 차로 반폭(1.65 m)만큼 오른쪽을 차로 중심으로 본다.
   흰 점선이 보이면 왼쪽으로 반폭만큼을 같이 평균한다.
4) 차로 중심선 위 앞쪽 목표점으로 Pure Pursuit 조향 (지도 경로 추종과 같은 공식).

차선을 못 찾거나 맞춤이 나쁘면 None 을 돌려주고, 실행 코드는 그 프레임에 지도 경로 조향을 쓴다(기록에 남김).
이 파일은 CARLA 없이 계산만 한다. 변환 행렬은 CARLA Transform.get_matrix 와 같은 식.
"""
import math
import struct
import zlib

# 색 기준 (2026-11-11 실제 CARLA 카메라 영상 측정: 도로 약 (216,210,205) 밝은 회색, 노란 중앙선 약 (255,255,215) 옅은 노랑,
# 흰 점선 약 (254,254,254)). 도로가 밝아서 "밝으면 흰색" 기준은 도로를 흰선으로 잘못 봄 → 같은 줄 도로 밝기보다 확실히 밝은 것만 흰선.
def is_yellow(r,g,b):
    """노랑: 빨강·초록이 비슷하고 파랑보다 확실히 큼 (옅은 노랑도 포함, 주황·벽돌·회색 제외)."""
    return r>=150 and g>=150 and abs(r-g)<=40 and (r+g)/2-b>=25


def is_white(r,g,b,road_level=200.):
    """흰색: 채도가 낮고, 같은 줄 도로 밝기보다 25 이상 밝으며 230 이상."""
    m=min(r,g,b)
    return m>=max(230.,road_level+25.) and max(r,g,b)-m<=25


def row_level(raw,width,row,step=8):
    """그 줄의 대표 밝기(중앙값) = 대부분 도로 밝기."""
    base=row*width*4;vals=sorted((raw[base+4*u]+raw[base+4*u+1]+raw[base+4*u+2])/3 for u in range(0,width,step))
    return vals[len(vals)//2]


def matrix(p):
    """dict(x,y,z,pitch,yaw,roll) → 3x4 (CARLA get_matrix 와 같은 식, 열0=앞, 열1=오른쪽, 열2=위)."""
    cy,sy=math.cos(math.radians(p['yaw'])),math.sin(math.radians(p['yaw']))
    cr,sr=math.cos(math.radians(p['roll'])),math.sin(math.radians(p['roll']))
    cp,sp=math.cos(math.radians(p['pitch'])),math.sin(math.radians(p['pitch']))
    return [[cp*cy,cy*sp*sr-sy*cr,-cy*sp*cr-sy*sr,p['x']],
            [cp*sy,sy*sp*sr+cy*cr,-sy*sp*cr+cy*sr,p['y']],
            [sp,-cp*sr,cp*cr,p['z']]]


def focal(width,fov_deg):
    return width/(2*math.tan(math.radians(fov_deg)/2))


def ground_point(cam,u,v,width,height,fov_deg,ground_z):
    """픽셀 (u,v) 를 지나는 빛줄기가 높이 ground_z 바닥과 만나는 월드 좌표. 위로 향하면 None."""
    f=focal(width,fov_deg);m=matrix(cam)
    fwd,right,up=1.,(u-width/2)/f,-(v-height/2)/f
    d=[m[i][0]*fwd+m[i][1]*right+m[i][2]*up for i in range(3)]
    if d[2]>=-1e-6:return None
    t=(ground_z-m[2][3])/d[2]
    if t<=0:return None
    return (m[0][3]+t*d[0],m[1][3]+t*d[1])


def to_vehicle(veh,x,y):
    """월드 (x,y) → 차 기준 (앞, 오른쪽)."""
    m=matrix(veh);dx,dy=x-veh['x'],y-veh['y']
    return (dx*m[0][0]+dy*m[1][0],dx*m[0][1]+dy*m[1][1])


def row_for_distance(distance,mount,width,height,fov_deg):
    """평지에서 카메라 앞 distance m 바닥이 찍히는 영상 줄 번호 (줄 고르기용)."""
    f=focal(width,fov_deg);beta=math.atan2(mount['z'],max(.5,distance-mount['x']))   # distance 는 차 중심 기준
    return int(round(height/2+f*math.tan(beta+math.radians(mount['pitch']))))


def runs(raw,width,row,test):
    """BGRA 바이트에서 한 줄의 색 덩어리 (시작 u, 끝 u)."""
    out=[];start=None;base=row*width*4
    for u in range(width):
        i=base+4*u
        hit=test(raw[i+2],raw[i+1],raw[i])
        if hit and start is None:start=u
        elif not hit and start is not None:out.append((start,u-1));start=None
    if start is not None:out.append((start,width-1))
    return out


def runs2(raw,width,row):
    """한 줄을 한 번만 훑어 노란·흰 덩어리를 같이 찾음 (속도용). 흰색은 그 줄 도로 밝기 기준."""
    ys,ws=[],[];sy=sw=None;base=row*width*4
    white_min=max(230.,row_level(raw,width,row)+25.)
    for u in range(width):
        i=base+4*u;b,g,r=raw[i],raw[i+1],raw[i+2]
        y=r>=150 and g>=150 and abs(r-g)<=40 and (r+g)/2-b>=25
        m=min(r,g,b);w=not y and m>=white_min and max(r,g,b)-m<=25
        if y and sy is None:sy=u
        elif not y and sy is not None:ys.append((sy,u-1));sy=None
        if w and sw is None:sw=u
        elif not w and sw is not None:ws.append((sw,u-1));sw=None
    if sy is not None:ys.append((sy,width-1))
    if sw is not None:ws.append((sw,width-1))
    return ys,ws


def merge_close(points,within=.45):
    """같은 줄에서 옆으로 within m 안의 점들을 평균 한 점으로 (이중선·굵은 선)."""
    out=[]
    for x,y in sorted(points,key=lambda p:p[1]):
        if out and y-out[-1][2]<=within:
            g=out[-1];g[0].append(x);g[1].append(y);g[2]=y
        else:out.append([[x],[y],y])
    return [(sum(g[0])/len(g[0]),sum(g[1])/len(g[1])) for g in out]


def fit_line(points):
    """y=a+bx 최소제곱. (a, b, 잔차 RMS)."""
    n=len(points);mx=sum(p[0] for p in points)/n;my=sum(p[1] for p in points)/n
    sxx=sum((p[0]-mx)**2 for p in points)
    b=0. if sxx<1e-9 else sum((p[0]-mx)*(p[1]-my) for p in points)/sxx
    a=my-b*mx
    rms=math.sqrt(sum((p[1]-a-b*p[0])**2 for p in points)/n)
    return a,b,rms


def robust_fit(points,reject_m=.3):
    a,b,rms=fit_line(points)
    kept=[p for p in points if abs(p[1]-a-b*p[0])<=reject_m]
    if 3<=len(kept)<len(points):a,b,rms=fit_line(kept)
    return a,b,rms,kept


class CameraLaneKeeper:
    def __init__(self,cfg,wheelbase,rear_x,max_angle_deg,steer_limit=.7,steer_rate=.5):
        self.cfg=cfg;self.w,self.h=cfg['image']
        self.fov=cfg.get('fov',90.);self.mount=cfg['mount']
        self.half=cfg.get('half_lane_m',1.65);self.look=cfg.get('lookahead_m',5.)
        self.rows=sorted({row_for_distance(d,self.mount,self.w,self.h,self.fov) for d in cfg.get('rows_m',[4,5,6,7,8,9,10,11,12,13,14])})
        self.rows=[r for r in self.rows if 0<=r<self.h]
        self.wheelbase,self.rear_x,self.max_angle=wheelbase,rear_x,math.radians(max_angle_deg)
        self.steer_limit,self.steer_rate=steer_limit,steer_rate
        self.gate=cfg.get('gate_m',.55);self.max_rms=cfg.get('max_rms_m',.15)

    def detect(self,raw,cam,veh,ground_z):
        """영상 → 차 기준 노란선·흰선 점 목록."""
        yellow,white=[],[]
        for row in self.rows:
            ry,rw=runs2(raw,self.w,row)
            for found,bucket,side in ((ry,yellow,-1),(rw,white,1)):
                row_pts=[]
                for a,b in found:
                    if b-a>self.w//8:continue                      # 너무 넓은 덩어리(차체·건물)는 선이 아님
                    g=ground_point(cam,(a+b+1)/2,row+.5,self.w,self.h,self.fov,ground_z)
                    if g is None:continue
                    x,y=to_vehicle(veh,*g)
                    if 2.<=x<=18. and abs(y-side*self.half)<=1.2:row_pts.append((x,y))
                for x,y in merge_close(row_pts):                   # 노란 이중선 두 줄 → 가운데 한 점 (먼저 합친 뒤 허용폭 검사)
                    if abs(y-side*self.half)<=self.gate+.06*max(0.,x-8.):bucket.append((x,y))   # 멀수록 틀어짐 허용(약 3.4°)
        return self.follow(yellow,-self.half),self.follow(white,self.half)

    def follow(self,pts,nominal):
        """가까운 점(8 m 이내)으로 먼저 선을 잡고, 그 선에서 0.3 m 안의 먼 점만 이어 붙임.
        가까운 점이 2개 미만(점선 빈틈 등)이면 기본 허용폭(±gate_m) 안 점만 씀.
        멀리 있는 흰 정차 차량 같은 방해물이 넓어진 허용폭에 들어와도 걸러진다."""
        near=[p for p in pts if p[0]<=8.]
        if len(near)<2 or max(p[0] for p in near)-min(p[0] for p in near)<1.:
            return [p for p in pts if abs(p[1]-nominal)<=self.gate]
        a,b,_=fit_line(near)
        return [p for p in pts if abs(p[1]-a-b*p[0])<=.3]

    def lane_center(self,yellow,white):
        """차로 중심선 (a,b) 와 근거. 노란선(왼쪽)+반폭, 흰 점선(오른쪽)−반폭을 점 수로 가중 평균."""
        fits=[]
        for pts,shift,name in ((yellow,self.half,'yellow'),(white,-self.half,'white')):
            if len(pts)<3:continue
            a,b,rms,kept=robust_fit(pts)
            if len(kept)<3:continue  # 이상점 제거 후 유효 점이 없으면 해당 차선은 미검출
            span=max(p[0] for p in kept)-min(p[0] for p in kept)
            if rms<=self.max_rms and span>=2.:fits.append((a+shift,b,len(kept),name,rms))
        if not fits:return None
        if len(fits)==2 and abs(fits[0][0]-fits[1][0])>self.cfg.get('agree_m',.35):
            fits=[fits[0]]                                   # 두 선이 말하는 차로 중심이 어긋나면 이어진 노란 중앙선을 믿음
        if len(fits)==1 and fits[0][3]=='white' and fits[0][2]<self.cfg.get('white_only_min_points',5):return None   # 흰 점선만으로는 점이 충분할 때만
        n=sum(f[2] for f in fits)
        return (sum(f[0]*f[2] for f in fits)/n,sum(f[1]*f[2] for f in fits)/n,[f[3] for f in fits],max(f[4] for f in fits))

    def steer(self,center,last_steer,dt):
        a,b=center[0],center[1]
        x_t=self.look;y_t=a+b*x_t;dx=x_t-self.rear_x
        angle=math.atan2(2*self.wheelbase*y_t,dx*dx+y_t*y_t)
        wanted=max(-self.steer_limit,min(self.steer_limit,angle/self.max_angle))
        return max(last_steer-self.steer_rate*dt,min(last_steer+self.steer_rate*dt,wanted))

    def update(self,raw,cam,veh,ground_z,last_steer,dt):
        """(조향 또는 None, 정보). None 이면 이 프레임은 지도 경로 조향을 쓴다."""
        yellow,white=self.detect(raw,cam,veh,ground_z)
        center=self.lane_center(yellow,white)
        self.last=(yellow,white,center)                      # 확인 영상(annotate)용
        info=dict(yellow_points=len(yellow),white_points=len(white))
        if center is None:return None,info
        a,b,used,rms=center
        info.update(lane_center_offset_m=a,heading_error_deg=math.degrees(math.atan(b)),used=used,fit_rms_m=rms)
        return self.steer(center,last_steer,dt),info


# ---------------------------------------------------------------------------
# 확인 영상: 카메라가 무엇을 차선으로 봤는지 영상 위에 표시해 PNG 로 저장 (numpy·PIL 없이)
# 빨강 네모 = 노란 중앙선으로 찾은 점, 파랑 네모 = 흰 점선으로 찾은 점,
# 초록 점선 = 추정한 차로 중심선, 분홍 큰 네모 = 조향 목표점(5 m 앞), 회색 점선 = 훑은 가로줄
# ---------------------------------------------------------------------------
def project(cam,veh,x_v,y_v,ground_z,width,height,fov_deg):
    """차 기준 바닥 점 (앞 x, 오른쪽 y) → 영상 픽셀 (u,v). 카메라 뒤면 None."""
    mv=matrix(veh);wx=veh['x']+x_v*mv[0][0]+y_v*mv[0][1];wy=veh['y']+x_v*mv[1][0]+y_v*mv[1][1]
    mc=matrix(cam);d=(wx-cam['x'],wy-cam['y'],ground_z-cam['z'])
    fwd=sum(d[i]*mc[i][0] for i in range(3));right=sum(d[i]*mc[i][1] for i in range(3));up=sum(d[i]*mc[i][2] for i in range(3))
    if fwd<=.1:return None
    f=focal(width,fov_deg)
    return (width/2+f*right/fwd,height/2-f*up/fwd)


def annotate(raw,keeper,cam,veh,ground_z,show_detection=True):
    """BGRA 원본 + 마지막 인식 결과 → RGB 바이트. show_detection=False 면 원본 색만 변환."""
    w,h=keeper.w,keeper.h;rgb=bytearray(w*h*3)
    rgb[0::3]=raw[2::4];rgb[1::3]=raw[1::4];rgb[2::3]=raw[0::4]
    if not show_detection:return bytes(rgb)
    def put(u,v,color,r=0):
        u,v=int(round(u)),int(round(v))
        for yy in range(v-r,v+r+1):
            for xx in range(u-r,u+r+1):
                if 0<=xx<w and 0<=yy<h:i=3*(yy*w+xx);rgb[i:i+3]=bytes(color)
    for row in keeper.rows:
        for u in range(0,w,6):put(u,row,(150,150,150))
    yellow,white,center=getattr(keeper,'last',([],[],None))
    for pts,color in ((yellow,(255,0,0)),(white,(0,90,255))):
        for x,y in pts:
            q=project(cam,veh,x,y,ground_z,w,h,keeper.fov)
            if q:put(q[0],q[1],color,2)
    if center is not None:
        a,b=center[0],center[1]
        for i in range(41):
            x=4.+.25*i;q=project(cam,veh,x,a+b*x,ground_z,w,h,keeper.fov)
            if q and i%2==0:put(q[0],q[1],(0,220,0),1)
        q=project(cam,veh,keeper.look,a+b*keeper.look,ground_z,w,h,keeper.fov)
        if q:put(q[0],q[1],(255,0,200),4)
    return bytes(rgb)


def write_png(path,width,height,rgb):
    """표준 라이브러리만으로 RGB PNG 저장."""
    def chunk(kind,data):
        return struct.pack('>I',len(data))+kind+data+struct.pack('>I',zlib.crc32(kind+data)&0xffffffff)
    stride=width*3
    body=b''.join(b'\x00'+rgb[r*stride:(r+1)*stride] for r in range(height))
    with open(path,'wb') as f:
        f.write(b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',width,height,8,2,0,0,0))+chunk(b'IDAT',zlib.compress(body,1))+chunk(b'IEND',b''))


def write_viewer(path,frames):
    """확인 영상 넘겨 보기 HTML (같은 폴더의 PNG 를 순서대로). frames: [dict(file, sim_s, text)]"""
    import json as _json
    items=_json.dumps(frames,ensure_ascii=False)
    html='''<!doctype html><html lang="ko"><head><meta charset="utf-8"><title>카메라 차선 확인</title>
<style>body{background:#111;color:#eee;font-family:sans-serif;margin:16px}img{width:100%;max-width:960px;image-rendering:pixelated;border:1px solid #444}
.bar{margin:8px 0}button{font-size:16px;margin-right:6px}.legend span{margin-right:14px}</style></head><body>
<h2>카메라 차선 확인</h2>
<div class="legend"><span style="color:#f33">■ 노란 중앙선 점</span><span style="color:#36f">■ 흰 점선 점</span><span style="color:#0d0">● 추정 차로 중심</span><span style="color:#f0c">■ 조향 목표점</span><span style="color:#999">· 훑은 가로줄</span></div>
<div class="bar"><button id="p">◀ 이전</button><button id="n">다음 ▶</button><button id="a">▶ 자동재생</button>
<input id="s" type="range" min="0" value="0" style="width:60%"></div><div id="t"></div><img id="i"></body>
<script>const F=__ITEMS__;let k=0,timer=null;const s=document.getElementById('s');s.max=Math.max(0,F.length-1);
function show(j){if(!F.length)return;k=(j+F.length)%F.length;s.value=k;document.getElementById('i').src=F[k].file;
document.getElementById('t').textContent=(k+1)+'/'+F.length+'  ·  '+F[k].sim_s.toFixed(2)+' 초  ·  '+F[k].text}
document.getElementById('p').onclick=()=>show(k-1);document.getElementById('n').onclick=()=>show(k+1);s.oninput=()=>show(+s.value);
document.getElementById('a').onclick=()=>{if(timer){clearInterval(timer);timer=null}else timer=setInterval(()=>show(k+1),300)};
document.onkeydown=e=>{if(e.key==='ArrowLeft')show(k-1);if(e.key==='ArrowRight')show(k+1)};show(0)</script></html>'''
    with open(path,'w',encoding='utf-8') as f:f.write(html.replace('__ITEMS__',items))


KOREAN_FONTS=('notosanscjkkr','notosanskr','notosanscjk','nanumgothic','nanumbarungothic','unbatang','baekmukgulim')


class LiveView:
    """주행 중 실시간 확인 창. pygame 이 있고 화면이 있으면 창, 아니면 브라우저용 파일(자동 새로고침)로 대신한다.

    window 모드: 작은 창에 카메라 영상 + 인식 표시 + 글자. 창을 닫아도 주행은 계속된다.
    browser 모드: 결과 폴더의 camera-live.html 을 브라우저로 열면 0.3 초마다 새 영상으로 바뀐다.
    """
    def __init__(self,out_dir,width,height,scale=1.5,force_browser=False,browser_every_s=.2):
        self.out=out_dir;self.w,self.h=width,height;self.mode=None;self.reason='';self.last_file=None;self.every=browser_every_s
        self.size=(int(width*scale),int(height*scale));self.korean=False
        if not force_browser:
            try:
                import os
                if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):raise RuntimeError('화면(DISPLAY) 없음')
                import pygame
                pygame.init();pygame.display.set_caption('카메라 차선 인식 (자율차 A) - 창을 닫아도 주행은 계속')
                self.screen=pygame.display.set_mode((self.size[0],self.size[1]+66));self.pg=pygame
                path=None
                for name in KOREAN_FONTS:
                    path=pygame.font.match_font(name)
                    if path:break
                self.korean=bool(path);self.font=pygame.font.Font(path,16) if path else pygame.font.Font(None,20)
                self.mode='window'
            except Exception as e:
                self.reason=repr(e)
        if self.mode is None:
            self.mode='browser';self._write_html()
        self.started=self.mode

    def _write_html(self):
        html='''<!doctype html><html lang="ko"><head><meta charset="utf-8"><title>카메라 차선 인식 (실시간)</title>
<style>body{background:#111;color:#eee;font-family:sans-serif;margin:12px}img{width:100%;max-width:960px;border:1px solid #444}
.l span{margin-right:12px}</style></head><body><h3>카메라 차선 인식 (실시간, 0.3 초마다 새로고침)</h3>
<div class="l"><span style="color:#f33">■ 노란 중앙선</span><span style="color:#36f">■ 흰 점선</span><span style="color:#0d0">● 추정 차로 중심</span><span style="color:#f0c">■ 조향 목표점</span></div>
<pre id="t">주행 시작을 기다리는 중…</pre><img id="i"></body><script>
setInterval(()=>{const t=Date.now();document.getElementById('i').src='camera-live.png?'+t;
const s=document.createElement('script');s.src='camera-live.js?'+t;s.onload=()=>{document.getElementById('t').textContent=(window.LIVE||{}).text||'';s.remove()};
s.onerror=()=>s.remove();document.body.appendChild(s)},300)</script></html>'''
        with open(self.out+'/camera-live.html','w',encoding='utf-8') as f:f.write(html)

    def show(self,rgb,lines,now):
        if self.mode=='window':
            pg=self.pg
            for e in pg.event.get():
                if e.type==pg.QUIT:pg.display.quit();self.mode='closed';return
            img=pg.image.frombuffer(rgb,(self.w,self.h),'RGB')
            self.screen.fill((17,17,17));self.screen.blit(pg.transform.scale(img,self.size),(0,66))
            for i,line in enumerate(lines[:3]):
                self.screen.blit(self.font.render(line if self.korean else line.encode('ascii','ignore').decode(),True,(240,240,240)),(8,4+20*i))
            pg.display.flip()
        elif self.mode=='browser':
            if self.last_file is not None and now-self.last_file<self.every:return
            import os,json as _json
            write_png(self.out+'/camera-live.tmp.png',self.w,self.h,rgb);os.replace(self.out+'/camera-live.tmp.png',self.out+'/camera-live.png')
            with open(self.out+'/camera-live.js','w',encoding='utf-8') as f:f.write('window.LIVE='+_json.dumps(dict(text='\n'.join(lines)),ensure_ascii=False))
            self.last_file=now

    def close(self):
        if self.mode=='window':
            try:self.pg.display.quit()
            except Exception:pass
        self.mode='closed'


def steering_observation_allowed(info,cfg):
    """인식 결과가 옆 차로이거나 회전 잔여각이 크면 지도 조향을 이어간다."""
    return ('lane_center_offset_m' in info
            and abs(info['lane_center_offset_m'])<=cfg.get('max_steering_offset_m',float('inf'))
            and abs(info.get('heading_error_deg',0.))<=cfg.get('max_steering_heading_deg',float('inf')))
