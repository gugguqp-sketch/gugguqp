"""서쪽 출구의 일반 라이다 반사점→물체 후보 추적→목표 속도.

상대 actor/ID/정답 위치/시나리오 트리거를 받지 않는다. 평탄한 지정 도로용이며
물체 종류 분류나 범용 자율주행 인식기는 아니다. 각 측정 자세로 이동 보정한다.
"""
import math
import struct
from lidar_tracking import Tracker,merge_fragments
from lidar_display_box import fit_box


def world_points(transform,raw,roi=(-116.,-8.,-6.6,0.),ground_z=0.,height_band=(.3,2.3), with_strength=False,
                 *, mount_yaw_deg=0):
    matrix=transform.get_matrix();points=[]
    yaw = math.radians(mount_yaw_deg)
    c, s = math.cos(yaw), math.sin(yaw)
    for x,y,z,intensity in struct.iter_unpack('<ffff',raw):
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z) and math.isfinite(intensity)):
            continue
        if mount_yaw_deg:
            car_x, car_y = x*c-y*s, x*s+y*c
        else:
            car_x, car_y = x, y
        if abs(car_x) < 2.65 and abs(car_y) < 1.3:
            continue
        wx=matrix[0][0]*x+matrix[0][1]*y+matrix[0][2]*z+matrix[0][3]
        wy=matrix[1][0]*x+matrix[1][1]*y+matrix[1][2]*z+matrix[1][3]
        wz=matrix[2][0]*x+matrix[2][1]*y+matrix[2][2]*z+matrix[2][3]
        if roi[0]<wx<roi[1] and roi[2]<wy<roi[3] and ground_z+height_band[0]<wz<ground_z+height_band[1]:
            points.append((wx,wy,wz,intensity,math.hypot(x,y,z)) if with_strength else (wx,wy,wz))
    return points


def world_points_array(transform, raw, roi, ground_z=0., height_band=(.3, 2.3), with_strength=False, *, as_array=False):
    """선택된 NumPy 환경에서 점군 좌표 변환을 묶어 계산한다."""
    import numpy as np

    values = np.frombuffer(raw, dtype='<f4').reshape(-1, 4).astype(np.float64)
    mask = np.isfinite(values).all(axis=1) & ~((np.abs(values[:, 0]) < 2.65) & (np.abs(values[:, 1]) < 1.3))
    x, y, z, intensity = values[mask].T
    matrix = transform.get_matrix()
    wx, wy, wz = [row[0]*x + row[1]*y + row[2]*z + row[3] for row in matrix[:3]]
    valid = ((roi[0] < wx) & (wx < roi[1]) & (roi[2] < wy) & (wy < roi[3])
             & (ground_z + height_band[0] < wz) & (wz < ground_z + height_band[1]))
    if with_strength and as_array:
        return np.column_stack((wx[valid], wy[valid], wz[valid], intensity[valid],
                                np.hypot(np.hypot(x[valid], y[valid]), z[valid])))
    if with_strength:
        return list(zip(wx[valid].tolist(), wy[valid].tolist(), wz[valid].tolist(), intensity[valid].tolist(),
                        np.hypot(np.hypot(x[valid], y[valid]), z[valid]).tolist()))
    return list(zip(wx[valid].tolist(), wy[valid].tolist(), wz[valid].tolist()))


def groups(points,cell=.45,max_y_extent=4.5,point_support=False,display_tracking=False):
    neighbors = ((-1,0),(1,0),(0,-1),(0,1)) if point_support else (
        (dx, dy) for dx in (-1,0,1) for dy in (-1,0,1))
    neighbors = tuple(neighbors)
    buckets={}
    for p in points:buckets.setdefault((math.floor(p[0]/cell),math.floor(p[1]/cell)),[]).append(p)
    if point_support:
        buckets = {key: values for key, values in buckets.items() if len(values) >= 2}
    remaining=set(buckets);detections=[]
    for key in sorted(buckets):
        if key not in remaining:
            continue
        remaining.remove(key);pending=[key];pts=[];occupied=[]
        while pending:
            k=pending.pop();cluster=buckets[k];pts.extend(cluster)
            if point_support:
                count = len(cluster)
                floor_z = min(p[2] for p in cluster)
                occupied.append((sum(p[0] for p in cluster)/count, sum(p[1] for p in cluster)/count,
                                 count, max(p[2] for p in cluster)-floor_z, floor_z))
            for dx, dy in neighbors:
                n=(k[0]+dx,k[1]+dy)
                if n in remaining:remaining.remove(n);pending.append(n)
        if len(pts)<4:continue
        lo=[min(p[k] for p in pts) for k in range(3)];hi=[max(p[k] for p in pts) for k in range(3)]
        if hi[0]-lo[0]>7 or hi[1]-lo[1]>max_y_extent:continue
        detection = dict(centroid_m=[(lo[k]+hi[k])/2 for k in range(3)], bounds_min_m=lo,
                         bounds_max_m=hi, point_count=len(pts), nearest_return_m=0.)
        if point_support:
            detection['support_cells'] = occupied
        if display_tracking:
            detection['display_points'] = pts
        detections.append(detection)
    return detections


def shared_edge_velocity(low_m_s, high_m_s):
    """양쪽에서 같은 방향의 이동이 관측된 만큼만 외삽한다."""
    if low_m_s * high_m_s <= 0:
        return 0.
    return math.copysign(min(abs(low_m_s), abs(high_m_s)), low_m_s)


class WestLidar:
    def __init__(self,roi=(-116.,-8.,-6.6,0.),max_velocity=5.,merge_gap=None,phase_delay_s=0.,max_group_y_m=4.5,bootstrap_association=False,require_edge_motion=False,point_support=False,display_tracking=False,display_vehicle_points=False,
                 update_interval=.099, scan_window=.15, support_cell=.38):
        self.roi=roi;self.max_velocity=max_velocity;self.merge_gap=merge_gap
        self.tracker=Tracker(expiry=1.,gate=1.5);self.window=[];self.history={};self.bounds={}
        self.tracks=[];self.latest=None;self.last_update=-1.;self.frames=0
        self.phase_delay_s=phase_delay_s;self.first_update_after=None
        self.max_group_y_m=max_group_y_m
        self.bootstrap_association=bootstrap_association
        self.require_edge_motion=require_edge_motion
        self.point_support=point_support
        self.support_by_id={}
        self.display_tracking = display_tracking
        self.display_by_id = {}
        self.display_vehicle_points = display_vehicle_points
        self.update_interval = update_interval
        self.scan_window = scan_window
        self.support_cell = support_cell

    def ingest(self,timestamp,transform,raw):
        return self.ingest_points(timestamp,world_points(transform,raw,self.roi))

    def ingest_points(self,timestamp,points):
        points=[p for p in points if self.roi[0]<p[0]<self.roi[1] and self.roi[2]<p[1]<self.roi[3]]
        self.window.append((timestamp,points))
        self.window=[p for p in self.window if timestamp-p[0]<=self.scan_window]
        self.latest=timestamp;self.frames+=1
        if self.first_update_after is None:self.first_update_after=timestamp+self.phase_delay_s
        if timestamp+1e-6<self.first_update_after:return False
        if timestamp-self.last_update<self.update_interval:return False
        self.last_update=timestamp
        scan_points = ([(*p, stamp) for stamp, pts in self.window for p in pts] if self.display_tracking else
                       [p for _, pts in self.window for p in pts])
        detections=groups(scan_points, max_y_extent=self.max_group_y_m,
                          cell=self.support_cell if self.point_support else .45, point_support=self.point_support,
                          display_tracking=self.display_tracking)
        if self.merge_gap is not None:detections=merge_fragments(detections,max_gap=self.merge_gap,max_extent=6.)
        tracks=self.tracker.update(timestamp,detections)
        by_center = {}
        for detection in detections:
            # 방금 관측한 추적 후보의 중심은 검출 중심과 같다.
            by_center.setdefault(tuple(detection['centroid_m'][:2]), detection)
        result=[]
        for t in tracks:
            i=t['id']
            if t['observed']:
                d = by_center[tuple(t['xy'])]
                self.bounds[i]=(d['bounds_min_m'],d['bounds_max_m'])
                if self.point_support:
                    self.support_by_id[i] = d['support_cells']
                lo, hi = self.bounds[i]
                h=self.history.setdefault(i,[])
                h.append((timestamp,*t['xy'],*lo[:2],*hi[:2]))
                self.history[i]=h=[p for p in h if timestamp-p[0]<=.8]
                confirmed_velocity=len(h)>3 and h[-1][0]-h[0][0]>.25
                if confirmed_velocity:
                    mt=sum(p[0] for p in h)/len(h);den=sum((p[0]-mt)**2 for p in h)
                    def slope(k):
                        return sum((p[0]-mt)*p[k] for p in h)/den
                    if self.require_edge_motion:
                        estimate = [shared_edge_velocity(slope(k+3), slope(k+5)) for k in range(2)]
                    else:
                        estimate = [slope(k+1) for k in range(2)]
                    velocity = [max(-self.max_velocity, min(self.max_velocity, v)) for v in estimate]
                else:velocity=[0.,0.]
                # 초기 연결에만 Tracker의 약한 속도 추정을 유지한다. 제어기로
                # 내보내는 속도는 여전히4회 관측 회귀가 확인되기 전에는0이다.
                association_velocity=velocity if confirmed_velocity or not self.bootstrap_association else [max(-self.max_velocity,min(self.max_velocity,v)) for v in t['velocity']]
                t['velocity']=velocity
                self.tracker.tracks[i]['velocity']=association_velocity
                if self.display_tracking:
                    render_velocity = [0., 0.]
                    if len(h) >= 2:
                        old, latest = h[max(0, len(h)-3)], h[-1]
                        elapsed = latest[0] - old[0]
                        render_velocity = [shared_edge_velocity((latest[k+3]-old[k+3])/elapsed,
                                                                (latest[k+5]-old[k+5])/elapsed) for k in (0,1)]
                        render_velocity = [max(-self.max_velocity, min(self.max_velocity, v)) for v in render_velocity]
                    display_points = d['display_points']
                    measured = max(p[3] for p in display_points)
                    if math.hypot(*render_velocity) < .35:
                        recent = [p for p in display_points if measured - p[3] < .071]
                        if len(recent) >= 6:
                            display_points = recent
                    self.display_by_id[i] = fit_box(display_points, measured, render_velocity)
            lo,hi=self.bounds[i];dt=t['age_s'];h=self.history.get(i,[])
            confirmed_velocity=len(h)>3 and h[-1][0]-h[0][0]>.25
            vx,vy=t['velocity'] if confirmed_velocity or not self.bootstrap_association else (0.,0.)
            result.append(dict(id=i,lo=[lo[0]+vx*dt,lo[1]+vy*dt,lo[2]],hi=[hi[0]+vx*dt,hi[1]+vy*dt,hi[2]],
                               vx=vx,vy=vy,hits=t['hits'],age_s=dt,observed=t['observed'],velocity_confirmed=confirmed_velocity))
            if self.display_tracking:
                result[-1]['display_box'] = self.display_by_id[i]
                if t['observed'] and self.display_vehicle_points:
                    result[-1]['display_points'] = display_points
            if self.point_support:
                result[-1]['support_cells'] = [(x + vx*dt, y + vy*dt, count, height, floor_z)
                                               for x, y, count, height, floor_z in self.support_by_id[i]]
        self.tracks=result
        active={t['id'] for t in tracks};self.history={i:h for i,h in self.history.items() if i in active};self.bounds={i:b for i,b in self.bounds.items() if i in active}
        self.support_by_id = {i: cells for i, cells in self.support_by_id.items() if i in active}
        self.display_by_id = {i: value for i, value in self.display_by_id.items() if i in active}
        return True


def speed_decision(ego,tracks,free_speed,half_length=2.4,half_width=1.08):
    """자기 상태와 관측 후보만 입력. 서쪽 진행 회랑의 간격/속도/옆 움직임 판단."""
    front=ego['x']-half_length;speed=ego['speed'];best=free_speed;reason='관측 회랑 여유';selected=None
    for t in tracks:
        if t['hits']<3:continue
        gap=front-t['hi'][0]
        if not -half_length<gap<35:continue
        # 측정 소실 시에도 추적을 잠시 유지. 횡방향 이동과 관측 불확실성 반영.
        lateral_hi=max(t['hi'][1],t['hi'][1]+t['vy']*1.5)+.30
        lateral_lo=min(t['lo'][1],t['lo'][1]+t['vy']*1.5)-.30
        corridor=(-1.65-half_width-.15,-1.65+half_width+.15)
        if lateral_hi<corridor[0] or lateral_lo>corridor[1]:continue
        lead=max(0.,-t['vx']);candidate=max(0.,lead+.65*(gap-3.-1.3*speed))
        if gap<2.:candidate=0.
        if candidate<best:
            best=candidate;reason='관측 물체와 간격 조절';selected=dict(track_id=t['id'],gap_m=gap,west_speed_m_s=lead,lateral_speed_m_s=t['vy'],age_s=t['age_s'])
    return dict(target_m_s=best,reason=reason,leader=selected)
