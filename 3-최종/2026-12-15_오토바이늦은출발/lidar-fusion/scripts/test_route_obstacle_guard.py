"""출현 좌표·객체 ID를 하드코딩하지 않는지 회전/이동된 동일 관측으로 확인."""
import math
import unittest
from route_obstacle_guard import CrosswalkApproach,RouteObstacleGuard,observed_free_box,supported_route


class Tests(unittest.TestCase):
    def test_curve_and_parking_handoff_uses_geometry_not_map_position(self):
        straight=[dict(x=100+i,y=-50,yaw=180) for i in range(20)]
        self.assertTrue(supported_route(straight,0))
        curved=[dict(p,yaw=180+i*2) for i,p in enumerate(straight)]
        self.assertFalse(supported_route(curved,0))
        preview=[dict(p) for p in straight];preview[8]['parking_approach']=True
        self.assertFalse(supported_route(preview,0))
        straight[0]['parking_approach']=True
        self.assertFalse(supported_route(straight,0))

    def test_only_rays_through_box_to_background_support_clearance(self):
        ego=dict(x=0,y=0,z=0)
        lo=[5,-1,.5];hi=[6,1,1.5]
        self.assertFalse(observed_free_box(ego,[],lo,hi))
        self.assertFalse(observed_free_box(ego,[(4,0,1.2)]*10,lo,hi))
        self.assertFalse(observed_free_box(ego,[(10,0,-.2)]*10,lo,hi))
        self.assertTrue(observed_free_box(ego,[(10,y,-.2) for y in (-.3,0,.3)],lo,hi))

    def test_thin_wall_return_does_not_become_crossing_vehicle(self):
        r=[dict(x=i*.25,y=0,yaw=0) for i in range(81)]
        t=dict(id=3,lo=[10,12,0],hi=[10.00001,14,1.8],vx=0,vy=-5,hits=4,observed=True,age_s=0,velocity_confirmed=True)
        self.assertFalse(RouteObstacleGuard().update(0,dict(x=0,y=0,speed=4),[t],r,0,4)['stop'])

    def test_current_path_occupancy_still_stops_without_velocity_confirmation(self):
        r=[dict(x=i*.25,y=0,yaw=0) for i in range(81)]
        t=dict(id=3,lo=[6,-.3,0],hi=[7,.3,1.5],vx=0,vy=0,hits=3,observed=True,age_s=0,velocity_confirmed=False)
        self.assertTrue(RouteObstacleGuard().update(0,dict(x=0,y=0,speed=4),[t],r,0,4)['stop'])

    def test_translated_and_rotated_crossing_observation_stops(self):
        for angle,offset in [(0,(0,0)),(90,(100,-70)),(-45,(-20,40))]:
            a=math.radians(angle)
            def xy(x,y):return (offset[0]+x*math.cos(a)-y*math.sin(a),offset[1]+x*math.sin(a)+y*math.cos(a))
            route=[dict(zip(('x','y'),xy(i*.25,0)),yaw=angle) for i in range(81)]
            corners=[xy(x,y) for x in (7.7,8.3) for y in (-3.3,-2.7)]
            t=dict(id=18,lo=[min(p[0] for p in corners),min(p[1] for p in corners),0],hi=[max(p[0] for p in corners),max(p[1] for p in corners),2],vx=-1.5*math.sin(a),vy=1.5*math.cos(a),hits=5,observed=True,age_s=0)
            e=dict(x=offset[0],y=offset[1],speed=4.)
            self.assertTrue(RouteObstacleGuard().update(0,e,[t],route,0,4.)['stop'])

    def test_no_candidate_does_not_request_stop(self):
        r=[dict(x=i,y=0,yaw=0) for i in range(20)]
        self.assertFalse(RouteObstacleGuard().update(0,dict(x=0,y=0,speed=4),[],r,0,4)['stop'])

    def test_sensor_loss_cannot_clear_existing_stop(self):
        g=RouteObstacleGuard();g.blocked=True;g.last_ids={3}
        r=[dict(x=i,y=0,yaw=0) for i in range(20)]
        self.assertTrue(g.update(1,dict(x=0,y=0,speed=0),[],r,0,4)['stop'])
        self.assertTrue(g.update(5,dict(x=0,y=0,speed=0),[],r,0,4,fresh=False)['stop'])

    def test_waits_for_imminent_crosswalk_entry_even_when_current_lane_is_clear(self):
        route=[dict(x=-7+i*.5,y=0,yaw=0) for i in range(36)]
        ego=dict(x=-6,y=0,z=0,speed=0)
        crossing=CrosswalkApproach(dict(x=0,y=0,yaw=0),3.3)
        person=dict(id=11,lo=[-.2,3.15,.62],hi=[.2,3.75,1.8],vx=0,vy=0,
                    hits=5,observed=True,age_s=0,support_cells=[(0,3.4,5,.9,.65)])
        plain=RouteObstacleGuard(point_support=True)
        guard=RouteObstacleGuard(point_support=True,crosswalk=crossing)
        self.assertFalse(plain.update(0,ego,[person],route,0,3.)['stop'])
        sidewalk = guard.update(0,ego,[person],route,0,3.)
        self.assertFalse(sidewalk['stop'])
        self.assertTrue(sidewalk['crosswalk_caution'])
        self.assertEqual(guard.update(.1,ego,[dict(person,vy=-3.2)],route,0,3.)['ids'],[11])
        self.assertTrue(guard.update(1,ego,[],route,0,3.)['stop'])
        self.assertTrue(guard.update(1.1,ego,[person],route,0,3.)['stop'])
        clear=dict(person,lo=[-.2,4.55,.62],hi=[.2,4.9,1.8],support_cells=[(0,4.7,5,.9,.65)])
        self.assertTrue(guard.update(2,ego,[clear],route,0,3.)['stop'])
        self.assertFalse(guard.update(2.6,ego,[clear],route,0,3.)['stop'])

    def test_sidewalk_motion_farther_than_braking_window_does_not_force_stop(self):
        route=[dict(x=-7+i*.5,y=0,yaw=0) for i in range(36)]
        ego=dict(x=-6,y=0,z=0,speed=2.)
        crossing=CrosswalkApproach(dict(x=0,y=0,yaw=0),3.3)
        person=dict(id=9,lo=[-.2,3.1,.62],hi=[.2,3.7,1.8],vx=0,vy=-1.2,
                    hits=4,observed=True,age_s=0,support_cells=[(0,3.4,5,.9,.65),(0,3.5,5,.9,.65)])
        self.assertTrue(RouteObstacleGuard(point_support=True).update(0,ego,[person],route,0,3.)['stop'])
        result=RouteObstacleGuard(point_support=True,crosswalk=crossing).update(0,ego,[person],route,0,3.)
        self.assertFalse(result['stop'])
        self.assertTrue(result['crosswalk_caution'])

    def test_crosswalk_watch_skips_short_return_and_crosswalk_behind_car(self):
        guard=RouteObstacleGuard(point_support=True,crosswalk=CrosswalkApproach(dict(x=0,y=0,yaw=0),3.3))
        route=[dict(x=-7+i*.5,y=0,yaw=0) for i in range(36)]
        post=dict(id=9,lo=[-.2,3.15,.62],hi=[.2,3.75,.9],vx=0,vy=0,
                  hits=6,observed=True,age_s=0,support_cells=[(0,3.4,8,.25,.65)])
        self.assertFalse(guard.update(0,dict(x=-6,y=0,z=0,speed=0),[post],route,0,3.)['stop'])
        person=dict(post,hi=[.2,3.75,1.8])
        self.assertFalse(guard.update(1,dict(x=3,y=0,z=0,speed=1),[person],route,20,3.)['stop'])

    def test_west_release_accepts_observed_replacement_at_same_departure(self):
        route = [dict(x=i*.25, y=0., yaw=0.) for i in range(81)]
        ego = dict(x=0., y=0., z=0., yaw=0., speed=0.)
        def pedestrian(track_id, lateral, hits=6):
            return dict(id=track_id, lo=[6.,lateral-.2,.55], hi=[6.4,lateral+.2,1.72],
                        vx=0., vy=2., observed=True, age_s=0., hits=hits,
                        support_cells=[(6.15,lateral,7,1.,.6)])
        g = RouteObstacleGuard(point_support=True)
        def step(now, tracks):
            return g.update(now,ego,tracks,route,0,4.,straight_history={})
        self.assertTrue(step(0., [pedestrian(1,0.)])['stop'])
        self.assertTrue(step(.1, [pedestrian(1,2.55)])['stop'])
        self.assertTrue(step(.3, [pedestrian(2,2.95)])['stop'])
        self.assertFalse(step(.65, [pedestrian(2,3.1)])['stop'])
        self.assertTrue(step(.7, [pedestrian(2,.9)])['stop'])

        g = RouteObstacleGuard(point_support=True)
        self.assertTrue(step(0., [pedestrian(1,0.)])['stop'])
        self.assertTrue(step(.1, [pedestrian(1,2.55)])['stop'])
        self.assertTrue(step(.3, [pedestrian(2,6.)])['stop'])
        self.assertTrue(step(.65, [pedestrian(2,6.)])['stop'])

    def test_far_lateral_jump_requires_recent_motion_but_crossing_still_brakes(self):
        route = [dict(x=i*.25,y=0.,yaw=0.) for i in range(81)]
        ego = dict(x=0.,y=0.,z=0.,yaw=0.,speed=2.)
        t = dict(id=18,lo=[5.8,4.1,.55],hi=[6.4,4.5,1.7],vx=0.,vy=-6.,hits=7,
                 observed=True,age_s=0.,support_cells=[(6.,4.3,6,1.,.6)])
        def snapshots(ys):
            return {18:[(i*.1,6.,y,5.8,y-.2,6.4,y+.2) for i,y in enumerate(ys)]}
        for history, expected in [(snapshots([5.3,4.3,4.3]),False), (snapshots([5.5,4.9,4.3]),True)]:
            d=RouteObstacleGuard(point_support=True).update(
                .2,ego,[t],route,0,4.,straight_history=history)
            self.assertEqual(d['stop'],expected)
        distant = dict(t, lo=[5.8,7.8,.55], hi=[6.4,8.2,1.7],
                       support_cells=[(6.,8.,6,1.,.6)])
        self.assertFalse(RouteObstacleGuard(point_support=True).update(
            .2,ego,[distant],route,0,4.,straight_history=snapshots([9.2,8.6,8.]))['stop'])

    def test_retreat_then_brief_occlusion_keeps_observed_departure(self):
        route = [dict(x=i*.25, y=0., yaw=0.) for i in range(81)]
        ego = dict(x=0., y=0., z=0., yaw=0., speed=0.)
        person = dict(id=1, lo=[6.,-1.67,.58], hi=[6.3,-1.44,1.69],
                      vx=0., vy=-2.35, observed=True, age_s=0., hits=21,
                      support_cells=[(6.15,-1.55,7,1.,.6)])
        replacement = dict(person, id=2, lo=[6.,-2.51,.66], hi=[6.2,-2.26,1.68],
                           vy=0., hits=2, support_cells=[(6.1,-2.4,7,1.,.6)])
        guard = RouteObstacleGuard(point_support=True)

        def step(now, tracks):
            return guard.update(now, ego, tracks, route, 0, 4., straight_history={})

        self.assertTrue(step(0., [person])['stop'])
        self.assertTrue(step(.1, [replacement])['stop'])
        self.assertTrue(step(.3, [])['stop'])
        self.assertFalse(step(.6, [])['stop'])
        self.assertTrue(step(.7, [dict(person, lo=[6.,-.2,.58], hi=[6.3,.2,1.69],
                                       support_cells=[(6.15,0.,7,1.,.6)])])['stop'])

if __name__=='__main__':unittest.main()
