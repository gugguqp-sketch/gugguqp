"""고정 센서 좌표계의 물체 후보를 시간에 따라 연결한다. 정답 정보 입력 없음."""
import math


def merge_fragments(detections, max_gap=2., max_extent=6.):
    """작은 인접 반사점 묶음을 합친다. 가까운 별개 물체의 병합 가능성은 남는다."""
    groups=[]
    for d in detections:
        if any(d['bounds_max_m'][k]-d['bounds_min_m'][k]>max_extent for k in (0,1)):
            continue
        groups.append(dict(d))
    changed=True
    while changed:
        changed=False
        for i in range(len(groups)):
            for j in range(i+1,len(groups)):
                a,b=groups[i],groups[j]
                gap=math.hypot(*[max(0,a['bounds_min_m'][k]-b['bounds_max_m'][k],
                                    b['bounds_min_m'][k]-a['bounds_max_m'][k]) for k in (0,1)])
                lo=[min(a['bounds_min_m'][k],b['bounds_min_m'][k]) for k in range(3)]
                hi=[max(a['bounds_max_m'][k],b['bounds_max_m'][k]) for k in range(3)]
                if gap>max_gap or any(hi[k]-lo[k]>max_extent for k in (0,1)):continue
                count=a['point_count']+b['point_count']
                groups[i]=dict(point_count=count,bounds_min_m=lo,bounds_max_m=hi,
                    centroid_m=[(a['centroid_m'][k]*a['point_count']+b['centroid_m'][k]*b['point_count'])/count for k in range(3)],
                    nearest_return_m=min(a['nearest_return_m'],b['nearest_return_m']))
                if 'display_points' in a and 'display_points' in b:
                    groups[i]['display_points'] = [*a['display_points'], *b['display_points']]
                if 'support_cells' in a or 'support_cells' in b:
                    groups[i]['support_cells'] = [*a.get('support_cells', ()), *b.get('support_cells', ())]
                groups.pop(j);changed=True;break
            if changed:break
    return groups


class Tracker:
    def __init__(self, expiry=.8, gate=1.5, along_gate_speed=None, along_axis=1):
        # 12/14 F4 비교용: along_gate_speed(m/s)를 주면 도로 방향(along_axis, 기본 y)으로만 허용 거리를
        # max(gate, along_gate_speed*경과시간)까지 넓힌다(옆 방향은 gate 그대로). None(기본)이면 12/13과 똑같이 동작한다.
        self.expiry, self.gate = expiry, gate
        self.along_gate_speed, self.along_axis = along_gate_speed, along_axis
        self.tracks = {}
        self.next_id = 1
        self.time = None

    def update(self, timestamp, detections):
        if self.time is not None and timestamp <= self.time:
            raise ValueError('관측 시각은 증가해야 함')
        self.time = timestamp
        self.tracks = {i:t for i,t in self.tracks.items()
                       if timestamp-t['seen'] <= self.expiry}
        cell_size = max(self.gate, .001)
        nearby = {}
        for j, detection in enumerate(detections):
            x, y = detection['centroid_m'][:2]
            cell = math.floor(x / cell_size), math.floor(y / cell_size)
            nearby.setdefault(cell, []).append((j, (x, y)))
        edges=[]
        for i,t in self.tracks.items():
            dt=timestamp-t['seen']
            predicted=[t['xy'][k]+t['velocity'][k]*dt for k in range(2)]
            if self.along_gate_speed is not None:
                a=self.along_axis;c=1-a
                along_gate=max(self.gate,self.along_gate_speed*max(dt,0.))
                for j,d in enumerate(detections):
                    xy=d['centroid_m'][:2]
                    da,dc=abs(xy[a]-predicted[a]),abs(xy[c]-predicted[c])
                    if da<=along_gate and dc<=self.gate:
                        edges.append((math.hypot(da/along_gate,dc/self.gate)*self.gate,i,j))
                continue
            cx, cy = (math.floor(coord / cell_size) for coord in predicted)
            for x in range(cx - 1, cx + 2):
                for y in range(cy - 1, cy + 2):
                    for j, xy in nearby.get((x, y), ()):
                        distance = math.dist(predicted, xy)
                        if distance <= self.gate:
                            edges.append((distance, i, j))
        used_tracks=set();used_detections=set()
        for _,i,j in sorted(edges):
            if i in used_tracks or j in used_detections:continue
            t=self.tracks[i];xy=detections[j]['centroid_m'][:2]
            dt=timestamp-t['seen']
            measured=[(xy[k]-t['xy'][k])/dt for k in range(2)]
            t['velocity']=[.7*t['velocity'][k]+.3*measured[k] for k in range(2)]
            t.update(xy=list(xy),seen=timestamp,hits=t['hits']+1)
            used_tracks.add(i);used_detections.add(j)
        for j,d in enumerate(detections):
            if j not in used_detections:
                self.tracks[self.next_id]=dict(xy=list(d['centroid_m'][:2]),
                    velocity=[0.,0.],seen=timestamp,hits=1)
                self.next_id+=1
        return [dict(id=i,**t,age_s=timestamp-t['seen'],
                     observed=timestamp==t['seen'],confirmed=t['hits']>=3)
                for i,t in sorted(self.tracks.items())]
