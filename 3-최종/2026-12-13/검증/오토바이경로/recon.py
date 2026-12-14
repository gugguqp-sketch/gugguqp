import json, math, csv, sys
from pathlib import Path
R = Path(__file__).resolve().parents[2] / "lidar-fusion" / "results"  # 로컬 전체 기록(telemetry.jsonl, truck_motion.csv) 필요
EGO = (2.3957, 1.0817)    # tesla model3 반길이·반폭 (CARLA 0.9.15 bounding box)
MOTO_HW = 0.40            # kawasaki ninja 반폭 (가정, 아래에서 기록 간격과 대조)
def ss(u): u=min(1,max(0,u)); return u*u*(3-2*u)
def ssd(u): return 6*u*(1-u) if 0<u<1 else 0
def box(cx,cy,yaw,hl,hw):
    c,s=math.cos(math.radians(yaw)),math.sin(math.radians(yaw))
    return [(cx+c*dx-s*dy, cy+s*dx+c*dy) for dx,dy in ((hl,hw),(hl,-hw),(-hl,-hw),(-hl,hw))]
def segd(p,a,b):
    ax,ay=a;bx,by=b;px,py=p;dx,dy=bx-ax,by-ay;L=dx*dx+dy*dy
    u=0 if L==0 else max(0,min(1,((px-ax)*dx+(py-ay)*dy)/L)); return math.hypot(px-ax-u*dx,py-ay-u*dy)
def cross(a,b,c,d):
    o=lambda p,q,r:(q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
    return o(a,b,c)*o(a,b,d)<0 and o(c,d,a)*o(c,d,b)<0
def pdist(P,Q):
    E1=list(zip(P,P[1:]+P[:1]));E2=list(zip(Q,Q[1:]+Q[:1]))
    if any(cross(a,b,c,d) for a,b in E1 for c,d in E2): return 0.0
    return min(min(segd(p,a,b) for p in P for a,b in E2),min(segd(q,a,b) for q in Q for a,b in E1))
def run(folder):
    f=R/folder; d=json.load(open(f/'summary.json')); tb=d['truck_bike']
    o0,o1=tb['pullout_y']; i0,i1=tb['return_y']; off=tb['pass_offset_m']; lane=-1.65
    half_len=tb['moto_start_front_y']-tb['wait_center_y'] if tb.get('close_start') else 1.024
    def lat(y):
        if y<=o0 or y>=i1: return 0.
        if y<o1: return off*ss((y-o0)/(o1-o0))
        if y<=i0: return off
        return off*(1-ss((y-i0)/(i1-i0)))
    def slope(y):
        if o0<y<o1: return off*ssd((y-o0)/(o1-o0))/(o1-o0)
        if i0<y<i1: return -off*ssd((y-i0)/(i1-i0))/(i1-i0)
        return 0.
    ego={}
    for l in open(f/'telemetry.jsonl'):
        t=json.loads(l)
        if 'ego' in t and t.get('sim_s') is not None:
            ego[round(t['sim_s'],2)]=(t['ego']['x'],t['ego']['y'],t['ego']['yaw'],(t.get('evaluation') or {}).get('current_gap_m'))
    rows=[]
    for r in csv.DictReader(open(f/'truck_motion.csv')):
        s=round(float(r['sim_s']),2); yc=float(r['bike_rear_y'])+half_len; bx=lane+lat(yc)
        byaw=math.degrees(math.atan2(1.,slope(yc)))
        e=ego.get(s)
        if not e: continue
        g=pdist(box(e[0],e[1],e[2],*EGO),box(bx,yc,byaw,half_len,MOTO_HW))
        rows.append(dict(sim_s=s,bike_x=round(bx,3),bike_y=round(yc,3),bike_yaw=round(byaw,2),ego_x=round(e[0],3),ego_y=round(e[1],3),ego_yaw=round(e[2],2),
                         gap_bike_m=round(g,3),gap_recorded_m=None if e[3] is None else round(e[3],3),truck_x=float(r['truck_x']),truck_y=float(r['truck_y'])))
    return d,tb,rows,half_len
if __name__=='__main__':
    for folder in sys.argv[1:]:
        d,tb,rows,hl=run(folder); m=min(rows,key=lambda r:r['gap_bike_m'])
        late=[r for r in rows if r['gap_recorded_m'] is not None and r['gap_recorded_m']<3]
        err=[abs(r['gap_bike_m']-r['gap_recorded_m']) for r in late]
        print(folder[-11:],'half_len',round(hl,3),'min_bike_gap',m['gap_bike_m'],'@',m['sim_s'],'bike',(m['bike_x'],m['bike_y']),'ego',(m['ego_x'],m['ego_y'],m['ego_yaw']),
              'summary_min',round(d['min_body_gap_m'],3),'| 기록 간격<3m 프레임',len(late),'차이 최대',round(max(err),3) if err else None)
