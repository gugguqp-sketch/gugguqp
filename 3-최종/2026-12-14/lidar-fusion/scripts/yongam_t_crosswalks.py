"""T자 세 접근로의 횡단보도와 정지선. 기존 보도 사이를 잇는 시각 표시."""
import math
import carla
from build_yongam_t_lane_map import CROSSWALKS


def paint_crosswalks(world):
    from pathlib import Path
    import sys
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'maps/yongam-v1'))
    from load_map import parse_roads
    raw=getattr(world,'raw',world);m=raw.get_map();roads,_=parse_roads(m.to_opendrive());rows=[];calls=0
    def location(r,s,t):
        x,y=r.xy(s,t);wp=m.get_waypoint(carla.Location(x=x,y=-y),True,carla.LaneType.Driving)
        return carla.Location(x=x,y=-y,z=wp.transform.location.z+.04)
    def stripe(r,s0,s1,t0,t1,color):
        nonlocal calls
        count=max(1,math.ceil((t1-t0)/.04))
        for i in range(count):
            t=t0+(t1-t0)*(i+.5)/count
            raw.debug.draw_line(location(r,s0,t),location(r,s1,t),.045,color,0,True);calls+=1
    for spec in CROSSWALKS:
        rid,s,span=spec['road'],spec['s'],spec['span'];r=roads[rid];half=span/2;ends=[]
        for side in (-1,1):
            p=location(r,s,side*(half+.25))
            wp=m.get_waypoint(p,False,carla.LaneType.Sidewalk)
            if wp is None:raise RuntimeError('T자 횡단보도 끝이 실제 보도와 연결되지 않음')
            ends.append(dict(x=p.x,y=p.y,sidewalk_road=wp.road_id,sidewalk_lane=wp.lane_id))
            stripe(r,s-.5,s+.5,side*half+.35 if side>0 else -half-.95,side*half+.95 if side>0 else -half-.35,carla.Color(1,1,0))
        n=math.floor(span)
        for i in range(n):
            center=-half+(span-(n-1))/2+i
            stripe(r,s-spec['width']/2,s+spec['width']/2,center-.25,center+.25,carla.Color(1,1,1))
        # 맞은편 접근 방향의 정지선도 횡단보도 앞에 놓는다.
        if rid==8:stripe(r,156.5,156.9,-3.3,-.25,carla.Color(1,1,1))
        if rid==5:stripe(r,7.2,7.6,.25,3.3,carla.Color(1,1,1))
        rows.append(dict(spec,endpoints=ends,stripes=n))
    return dict(crosswalks=rows,line_calls=calls,width_m=3.,stripe_width_m=.5,visual_only=True,
                map_metadata='OpenDRIVE crosswalk objects 91011/91012/91013')
