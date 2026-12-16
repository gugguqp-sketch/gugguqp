"""연속 시연용 점군과 관측 근거. 교차 이동 추정은 출발 보류에도 별도로 사용한다."""
from collections import deque
from struct import iter_unpack
from statistics import median

from yongam_deck_parking import BAYS


class TrafficFlow:
    """마트 앞 교차로의 차로별 점군 이동을 비교한다. 신호 색·차량 ID는 입력받지 않는다."""
    def __init__(self, stop):
        self.x, self.y = stop.x, stop.y
        self.history = {k: deque(maxlen=6) for k in ('cross','lead')}
        self.seen_stop = None

    def update(self, now, points):
        cross, lead = [], []
        for x,y,z in points:
            if .32 < z < 1.95:
                if -19 < x-self.x < -13 and abs(y) < 12:
                    cross.append((y,x))
                if -15 < x-self.x < 5 and abs(y-self.y)<1.3:
                    lead.append((-x,y))
        result = dict(estimate='unknown', motion=None)
        for key, cloud in [('cross',cross),('lead',lead)]:
            hist = self.history[key]
            if hist and now-hist[-1][0]>.26:
                hist.clear()
            if len(cloud)<9:
                continue
            a,b = zip(*cloud)
            if not .8 < max(a)-min(a) < 6.2 or max(b)-min(b)>3.2:
                continue
            hist.append((now,median(a),median(b)))
            if len(hist)<3 or now-hist[0][0]<.25:
                continue
            speed = (hist[-1][1]-hist[0][1])/(now-hist[0][0])
            if key=='cross' and 1.5 < abs(speed) < 20 and abs(median(a)-self.y)<7:
                # 앞차가 좌회전해서 통로를 완전히 벗어나며 멀어지는 경우를 분리한다.
                # 횡단 차량은 전후 위치가 거의 일정하고, 진입 중이면 항상 보류한다.
                along = (hist[-1][2]-hist[0][2])/(now-hist[0][0])
                clear = min(a)>self.y+1.5 if speed>0 else max(a)<self.y-1.5
                turning_away = clear and along < -1.5
                if not turning_away:
                    result.update(estimate='red',motion=[median(b),median(a),round(speed,1)])
            if key=='lead':
                if abs(speed)<.35:
                    self.seen_stop=now
                if (self.seen_stop is not None and now-self.seen_stop<2 and speed>1.5
                        and result['estimate']=='unknown' and not any(abs(y-self.y)<7 for y,_ in cross)):
                    result.update(estimate='green',motion=[-median(a),median(b),round(speed,1)])
        return result


def returns(packet, ground):
    if packet is None:
        return []
    if hasattr(packet, 'snow_world'):
        loc = packet.transform.location
        return [(round(x,2),round(y,2),round(z-ground,2)) for x,y,z in packet.snow_world
                if .14 < z-ground < 2.6 and (x-loc.x)**2+(y-loc.y)**2 < 40**2]
    (a,b,c,d),(e,f,g,h),(i,j,k,l),_ = packet.transform.get_matrix()
    l -= ground
    output = []
    for x,y,z,_ in iter_unpack('<ffff',packet.raw_data):
        height = i*x+j*y+k*z+l
        if .14 < height < 2.6 and x*x+y*y < 40**2:
            output.append((round(a*x+b*y+c*z+d,2),round(e*x+f*y+g*z+h,2),round(height,2)))
    return output


class Journey:
    def __init__(self, monitor, start, stop, gate, route):
        self.monitor, self.start = monitor, start
        self.flow = TrafficFlow(stop)
        self.scans = deque(maxlen=2)
        self.route = [dict(x=x,y=y) for x,y in route]
        self.stop = [stop.x,stop.y]
        self.gate = [gate.x, gate.y]
        self.last_mode = None
        self.score = dict(samples=0, unknown=0, correct=0, false_green=0)
        self.cross = None   # 12/16 보완(MARKET_CROSS_TRACK=1): 교차 차량 추적 결과 표시용. 제어 판단에는 쓰지 않는다.

    def send(self, row, packet, parking, idx, control, reference, *, snow=None):
        mode = snow.stats['mode'] if snow else None
        if mode != self.last_mode:
            self.scans.clear()
            self.last_mode = mode
        now = row['time_s']
        self.scans.append(returns(packet,row['ego_z']))
        cloud = [p for scan in self.scans for p in scan] if packet is not None else []
        stage = ('deck' if row['parking_phase'] else 'ramp' if row['turn_completed'] else
                 'gate' if row['signal_gap_m']<=0 else 'signal')
        info = dict(stage=stage, outdoor_snow=bool(snow), stop=self.stop, gate=self.gate)
        if self.cross is not None and stage in ('signal','gate') and not self.cross.cleared:
            info.update(self.cross.display(now))
            # 표시 점은 600개로 간추려지므로, 인식한 교차 차량의 점은 간추리지 않고 함께 보낸다.
            extra_points = self.cross.points_display
            if extra_points:
                keep = max(1, 600 - len(extra_points))
                cloud = cloud[::max(1, -(-len(cloud)//keep))] + list(extra_points)
        if stage=='signal':
            flow = self.flow.update(now,cloud)
            if self.cross is not None:
                flow = dict(self.cross.current)
            info.update(flow, cross_hold=row.get('signal_cross_hold',False), permitted=row['signal_permitted'],
                        lane_source=row.get('lane_source','map'),lane_shift_m=row.get('lane_shift_m',0.),
                        color=row['signal_color'], green=row['signal_green_samples'],
                        gap=row['signal_gap_m'], panel=row['signal_points'])
            # 정답은 추론이 끝난 후 평가에만 사용한다.
            if row['signal_gap_m']<=30:
                self.score['samples']+=1
                if flow['estimate']=='unknown':
                    self.score['unknown']+=1
                elif flow['estimate']==reference:
                    self.score['correct']+=1
                elif flow['estimate']=='green':
                    self.score['false_green']+=1
            message = '녹색 확인 · 출발' if row['signal_permitted'] else '정지선 앞 대기' if row['speed_m_s']<.1 else '마트 신호 접근'
            if info['cross_hold'] and info['color']=='green':
                message='녹색이지만 교차 차량 통과 대기'
        elif stage=='gate':
            info.update(gap=row['gate_gap_m'], hits=row['gate_blocking_points'],
                        groups=row['gate_ray_groups'], clear='lidar_clear_s' in row['gate_events'])
            message = ('입구 통과' if info['gap']<0 else '통과 공간 확인' if info['clear']
                       else '차단봉 앞 대기' if row['speed_m_s']<.1 else '차단봉 접근')
            if self.cross is not None and not self.cross.cleared and self.cross.hold(now):
                message = '교차 차량 통과 대기(교차로 진입 전 양보)'
        elif stage=='ramp':
            info.update(grade=row['road_grade_pct'], height=row['ego_z'])
            message = '지하 주차층으로 이동'
        else:
            p=parking
            def point(s,t):
                pos=p.base.location+p.f*(s-60)+p.r*t
                return [round(pos.x,3),round(pos.y,3)]
            bays=[]
            if hasattr(p,'model'):
                a=p.model
                info.update(sensor_parking=True,gap=a.gap,radius=a.radius,pillars=len(a.nav.landmarks))
                if p.bay is not None:
                    half=a.width/2+.15
                    bays.append(dict(id='P',status='selected',cells=9,center=point(p.bay,5.94),
                        corners=[point(p.bay+dx,y) for dx,y in ((-half,3.48),(half,3.48),(half,8.4),(-half,8.4))]))
            for n,b in enumerate(() if hasattr(p,'model') else BAYS,2):
                status=('selected' if p.bay==b else 'blocked' if p.hits[b]>=3 else
                        'free' if p.clear(b) else 'unknown')
                bays.append(dict(id=n,status=status,cells=len(p.seen[b]),center=point(b,5.94),
                                 corners=[point(b+dx,y) for dx,y in ((-1.37,3.48),(1.37,3.48),(1.37,8.4),(-1.37,8.4))]))
            info.update(bays=bays,phase=p.phase,error=p.error,blocked=bool(p.blocked or p.missing),
                        size=[p.box.extent.x,p.box.extent.y,p.box.location.x])
            message={'scan':'빈칸 탐색','approach':'빈칸 선택','shift':'후진 준비','reverse':'후진 주차',
                     'settle':'정차 중','parked':'주차 위치 확인','no-space':'주차 가능한 틈 없음','lost':'기둥 추적 중단 · 정지'}[p.phase]
            if p.phase=='reverse' and info['blocked']:
                message='후방 확인 대기'
        speed=row['speed_m_s']
        state=dict(sim_s=round(self.start+now,3),frame=row['frame'],x=row['ego_x'],y=row['ego_y'],
                   yaw=row['yaw_deg'],z=row['ego_z'],speed_m_s=speed,brake=row['brake'],
                   throttle=control.throttle,steer=row['steer'],state=message,sensor_reason=message,
                   target_speed_m_s=row['target_m_s'] if stage!='deck' else None)
        self.monitor.publish(state,cloud,[],self.route if stage!='deck' else [],idx,
              decision=dict(kind=stage,mode=message,active=False), evaluation=snow.monitor_fields() if snow else {},
              extra=dict(journey=info,sources=dict(points='합성 눈 적용 LiDAR' if snow else '기본 LiDAR',signal='교통 흐름 추정과 상향 LiDAR·RGB 판독 분리',
                           camera='신호 색상',ego='자기 차량 위치',bays='LiDAR 기둥과 차량 사이 공간' if info.get('sensor_parking') else '지도 주차선과 LiDAR 반사점')))
