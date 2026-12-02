"""주차 사각형 없이 차도와 갓길을 나누는 연속 흰 실선 표시."""
import carla


def run():
    c=carla.Client('localhost',2000);c.set_timeout(10);w=c.get_world();m=w.get_map()
    if w.get_settings().synchronous_mode or any(a.type_id.startswith(('vehicle.','walker.','sensor.')) for a in w.get_actors()):raise RuntimeError('다른 시험 실행 중')
    for i in range(100):
        pts=[]
        for ss in (45+i*.5,45+(i+1)*.5):
            t=m.get_waypoint_xodr(8,1,ss).transform;r=t.get_right_vector()
            pts.append(carla.Location(x=t.location.x+r.x*1.65,y=t.location.y+r.y*1.65,z=t.location.z+.035))
        w.debug.draw_line(*pts,.065,carla.Color(1,1,1),0,True)
    print('갓길 흰 실선 50m 적용. 주차 사각형 없음.')


if __name__=='__main__':run()
