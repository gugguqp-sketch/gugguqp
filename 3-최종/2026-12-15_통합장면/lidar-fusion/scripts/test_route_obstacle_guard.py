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

    def test_split_track_exit_and_return(self):
        # 밴 앞에서 방향을 바꿔 마지막 속도가 0에 가까웠던 기록
        ego = dict(x=-27., y=-1.65, z=0., yaw=180., speed=0.)
        route = [dict(x=-27.-i*.25, y=-1.65, yaw=180.) for i in range(81)]
        samples = [(23.05,-38.,.01,-38.24,-.312,-37.743,.332),
                   (23.15,-38.07,.545,-38.24,.113,-37.894,.978),
                   (23.25,-38.15,.866,-38.225,.754,-38.072,.978)]
        old = dict(id=772, lo=[-37.944,-.557,.596], hi=[-37.306,-.113,1.493],
                   vx=0.,vy=0.,observed=True,age_s=0.,hits=4,
                   support_cells=[(-37.6,-.335,7,1.,.6)])
        new = dict(old,id=769,lo=[-38.225,.754,.561],hi=[-38.072,.978,1.81],
                   support_cells=[(-38.15,.866,7,1.,.6)])
        for name, tracks, history, release in [
                ('exit', [new], samples, True),
                ('missing', [], samples, False),
                ('short', [new], samples[1:], False),
                ('ambiguous', [new, dict(new,id=790)], samples, False),
                ('reversal', [new], [samples[0], (23.15,-38.,1.,-38.2,.8,-37.8,1.2), samples[2]], False)]:
            with self.subTest(name=name):
                guard = RouteObstacleGuard(point_support=True)
                guard.blocked = True
                guard.last_ids = {772}
                guard.last_boxes = {772:(22.95,old)}
                def step(now, obs):
                    return guard.update(now,ego,obs,route,0,4.,
                                        straight_history={769:history,790:history})
                self.assertTrue(step(23.25,tracks)['stop'])
                self.assertEqual(step(23.8,[])['stop'], not release)
                back = dict(old,lo=[-37.9,-1.8,.6],hi=[-37.3,-1.5,1.5],
                            support_cells=[(-37.6,-1.65,7,1.,.6)])
                self.assertTrue(step(23.9,[back])['stop'])

    def test_repeated_id_changes_during_diagonal_exit(self):
        # 수동 2회차의 마지막 차도 진입 직후, 225 → 240 → 241
        ego = dict(x=-23.33, y=-1.65, z=0., yaw=180., speed=0.)
        route = [dict(x=-23.33-i*.25, y=-1.65, yaw=180.) for i in range(81)]
        def box(i, x, y, a, b, observed):
            return dict(id=i,lo=[x,y,.7],hi=[a,b,1.6],hits=2,age_s=0.,
                        observed=observed,vx=0.,vy=0.,support_cells=[(x,y,7,1.,.6)])
        old = box(225,-36.291,-.706,-36.199,-.461,False)
        mid = box(240,-35.998,-.069,-35.614,.216,False)
        end = box(241,-35.684,.807,-35.385,2.022,True)
        history = {240:[(7.95,-35.806,.073,-35.998,-.069,-35.614,.216),
                        (8.05,-35.806,.073,-35.998,-.069,-35.614,.216)],
                   241:[(8.05,-35.535,1.074,-35.684,.807,-35.385,1.342),
                        (8.15,-35.535,1.415,-35.684,.807,-35.385,2.022)]}
        guard = RouteObstacleGuard(point_support=True)
        guard.blocked = True
        guard.last_ids = {225}
        guard.last_boxes = {225:(7.95,old)}
        self.assertTrue(guard.update(8.15,ego,[old,mid,end],route,0,4.,
                                     straight_history=history)['stop'])
        self.assertFalse(guard.update(8.7,ego,[],route,0,4.,straight_history={})['stop'])

    def test_same_id_retreat_behind_van_requires_outward_scans(self):
        route = [dict(x=i*.25,y=0.,yaw=0.) for i in range(81)]
        ego = dict(x=0.,y=0.,z=0.,yaw=0.,speed=0.)
        person = dict(id=1,lo=[6.,-.2,.55],hi=[6.4,.2,1.7],hits=6,observed=True,
                      vx=0.,vy=0.,support_cells=[(6.2,0.,7,1.,.6)])
        outside = dict(person,lo=[6.,2.3,.55],hi=[6.4,2.7,1.7],vy=2.6,
                       support_cells=[(6.2,2.5,7,1.,.6)])
        for positions, release in [([1.1,1.8,2.5],True),([2.7,2.6,2.5],False)]:
            guard = RouteObstacleGuard(point_support=True)
            history = {1:[(.1*i,6.2,y,6.,y-.2,6.4,y+.2) for i,y in enumerate(positions)]}
            def step(now, tracks):
                return guard.update(now,ego,tracks,route,0,4.,straight_history=history)
            self.assertTrue(step(0.,[person])['stop'])
            self.assertTrue(step(.2,[outside])['stop'])
            self.assertTrue(step(.3,[])['stop'])
            self.assertEqual(step(.75,[])['stop'],not release)
            self.assertTrue(step(.8,[person])['stop'])

    def test_inspection_continues_when_clear_rays_flicker_but_stops_on_reentry(self):
        route = [dict(x=i*.25,y=0.,yaw=0.) for i in range(81)]
        ego = dict(x=0.,y=0.,z=0.,yaw=0.,speed=.6)
        person = dict(id=1,lo=[5.,-.4,.5],hi=[6.,.4,1.5],hits=6,observed=True,
                      vx=0.,vy=0.,support_cells=[(5.5,0.,7,1.,.6)])
        near = [(x,y,0.) for x in (3.,4.) for y in (-.5,.5)]
        clear = near+[(10.,y,-.2) for y in (-.3,0.,.3)]
        guard = RouteObstacleGuard(point_support=True)
        def step(now, tracks, points):
            return guard.update(now,ego,tracks,route,0,4.,straight_history={},visibility_points=points)
        self.assertTrue(step(0.,[person],[])['stop'])
        for t, points in [(.5,near),(.6,clear),(.7,near),(.8,clear)]:
            self.assertEqual(step(t,[],points)['inspection_m_s'],.9)
        self.assertEqual(step(.9,[],[])['inspection_m_s'],0.)
        self.assertEqual(step(1.,[],near)['inspection_m_s'],.9)
        brake = step(1.1,[person],clear)
        self.assertTrue(brake['stop'])
        self.assertEqual(brake['inspection_m_s'],0.)

if __name__=='__main__':unittest.main()
