import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from lidar_display_box import PARKED_VAN_HOLD_S, fit_vehicle
from yongam_route_preview import (PARKED_DRAW_S, PEDESTRIAN_DRAW_S, PEDESTRIAN_HOLD_S, POST_DRAW_S,
                                  POST_HOLD_S, RoutePreview)


class RoutePreviewTest(unittest.TestCase):
    def setUp(self):
        self.draw_box = Mock()
        self.preview = RoutePreview(SimpleNamespace(debug=SimpleNamespace(draw_box=self.draw_box)))
        self.ego = dict(x=0., y=0., z=0.)
        self.post = dict(id=1, observed=True, hits=8, vx=0., vy=0.,
                         lo=[2., 3., .4], hi=[2.2, 3.2, 1.],
                         display_box=dict(center=[2.1, 3.1, .7], extent=[.1, .1, .3],
                                          yaw=0., measured_s=10., velocity=[0., 0.]))
        self.person = dict(id=2, observed=True, hits=8, vx=3., vy=0.,
                           lo=[2., 3., .4], hi=[2.5, 3.5, 1.9],
                           display_box=dict(center=[2.25, 3.25, 1.15], extent=[.25, .25, .75],
                                            yaw=0., measured_s=10., velocity=[3., 0.]))

    def draw(self, timestamp, tracks, focus=(), *, compact=True):
        self.draw_box.reset_mock()
        self.preview.draw_boxes(tracks, focus, self.ego, True, 3, compact, timestamp)
        return self.draw_box.call_args.args if self.draw_box.called else None

    def test_post_remains_visible_through_missed_observations_then_clears(self):
        first = self.draw(10., [self.post])
        held = self.draw(10.4, [dict(self.post, observed=False)])
        self.assertEqual(first[0].location, held[0].location)
        self.assertEqual(first[4], POST_DRAW_S)
        self.assertGreater(POST_DRAW_S, 1 / 15)
        self.assertIsNone(self.draw(10. + POST_HOLD_S + .1, []))

    def test_post_refresh_smooths_new_observed_position(self):
        self.draw(10., [self.post])
        moved = dict(self.post['display_box'], center=[2.3, 3.1, .7], measured_s=10.1)
        args = self.draw(10.1, [dict(self.post, id=2, display_box=moved)])
        self.assertEqual(self.draw_box.call_count, 1)
        self.assertAlmostEqual(args[0].location.x, 2.15, places=5)

    def test_moving_or_risk_track_uses_current_observation(self):
        self.draw(10., [self.post])
        risk = self.draw(10.1, [self.post], focus=(1,))
        self.assertEqual(risk[3].r, 1)
        self.assertLess(risk[4], POST_DRAW_S)
        self.assertIsNone(self.draw(10.2, [], focus=(1,)))
        moving = self.draw(10.3, [dict(self.post, vx=2.)])
        self.assertLess(moving[4], POST_DRAW_S)
        self.assertIsNone(self.draw(10.4, []))

    def test_pedestrian_box_moves_with_short_observation_gap(self):
        first = self.draw(10., [self.person])
        coast = self.draw(10.1, [dict(self.person, observed=False)])
        self.assertEqual(first[4], PEDESTRIAN_DRAW_S)
        self.assertGreater(PEDESTRIAN_DRAW_S, 1 / 15)
        self.assertAlmostEqual(coast[0].location.x - first[0].location.x, .3, places=5)
        self.assertIsNone(self.draw(10. + PEDESTRIAN_HOLD_S + .01, []))

    def test_pedestrian_id_change_and_hazard_do_not_leave_duplicate_blue_box(self):
        self.draw(10., [self.person])
        fit = dict(self.person['display_box'], center=[2.57, 3.25, 1.15], measured_s=10.1)
        reassigned = dict(self.person, id=3, display_box=fit)
        self.draw(10.1, [dict(self.person, observed=False), reassigned])
        self.assertEqual(self.draw_box.call_count, 1)
        risk = self.draw(10.2, [reassigned], focus=(3,))
        self.assertEqual(self.draw_box.call_count, 1)
        self.assertEqual(risk[3].r, 1)
        self.assertIsNone(self.draw(10.22, [dict(reassigned, observed=False)]))

    def test_pedestrian_risk_box_coasts_only_while_risk_is_current(self):
        first = self.draw(10., [self.person], focus=(2,))
        coast = self.draw(10.1, [dict(self.person, observed=False)], focus=(2,))
        self.assertEqual(first[4], PEDESTRIAN_DRAW_S)
        self.assertEqual(coast[3].r, 1)
        self.assertAlmostEqual(coast[0].location.x - first[0].location.x, .3, places=5)
        self.assertIsNone(self.draw(10. + PEDESTRIAN_HOLD_S + .01, [], focus=(2,)))


    def test_daytime_lane_demo_keeps_post_and_vehicle_visible(self):
        self.preview.stabilize_traffic = True
        fit = dict(center=[0., 10., .7], extent=[.9, 1.8, .6],
                   yaw=90., measured_s=10., velocity=[0., 5.])
        vehicle = dict(self.person, id=8, vx=0., vy=5., display_box=fit)
        self.draw(10., [self.post, vehicle], focus=(8,), compact=False)
        self.assertEqual(self.draw_box.call_count, 2)
        self.draw(10.2, [], focus=(8,), compact=False)
        red, blue = [call.args for call in self.draw_box.call_args_list]
        self.assertEqual(red[3].r, 1)
        self.assertAlmostEqual(red[0].location.y, 11., places=5)
        exported = self.preview.vehicle_overlays(10.2)
        self.assertAlmostEqual(red[0].location.y, exported[8]['center'][1], places=5)
        self.assertEqual(self.preview.vehicle_overlays(10.24), {})
        self.assertGreater(red[4], 1 / 15)
        self.assertEqual(blue[3].r, 0)
        self.assertEqual(blue[4], POST_DRAW_S)
        self.draw(10.21, [], compact=False)
        self.assertEqual(self.draw_box.call_count, 2)
        self.assertTrue(all(call.args[3].r == 0 for call in self.draw_box.call_args_list))
        self.draw(10.24, [], compact=False)
        self.assertEqual(self.draw_box.call_count, 1)


    def test_vehicle_fit_follows_motion_and_extends_front_return_away_from_sensor(self):
        points = [(x, 10. + i*.07, z, 10.) for x in (-.8, 0., .8)
                  for i in range(4) for z in (.4, 1.3)]
        fit = fit_vehicle(dict(vx=0., vy=-4., display_points=points,
                               display_box=dict(measured_s=10.)), self.ego)
        self.assertAlmostEqual(fit['yaw'], -90.)
        self.assertAlmostEqual(fit['center'][0], 0., places=5)
        self.assertGreater(fit['center'][1], 11.5)
        self.assertAlmostEqual(fit['extent'][0], 2.2, places=5)
        self.assertGreater(fit['extent'][1], .85)

    def test_parked_van_holds_through_a_gap_and_reuses_fit_when_id_changes(self):
        self.preview.stabilize_traffic = True
        self.preview.fit_full_vehicles = True
        self.preview.road_axis = lambda x, y: (0., x, 3.)
        points = [(x, y, z, 10.) for x in (-1.6, -.8, 0., .8, 1.6)
                  for y in (2.4, 3.6) for z in (.7, 2.2)]
        fit = dict(center=[0., 3., 1.4], extent=[1.6, .6, .75], yaw=0.,
                   measured_s=10., velocity=(0., 0.))
        van = dict(id=8, observed=True, hits=8, vx=0., vy=0., display_box=fit, display_points=points)
        original = self.draw(10., [van])
        held = self.draw(10.8, [])
        self.assertEqual(held[0].location, original[0].location)
        self.assertEqual(held[4], PARKED_DRAW_S)
        self.assertGreater(held[4], .10)
        moved = [(x + .25, y, z, 10.9) for x, y, z, _ in points]
        new_van = dict(van, id=9, display_points=moved, display_box=dict(fit, measured_s=10.9))
        new_box = self.draw(10.9, [new_van])
        self.assertEqual(self.draw_box.call_count, 1)
        self.assertAlmostEqual(new_box[0].location.x - original[0].location.x, .25*.25, places=4)
        self.assertIsNone(self.draw(10.9 + PARKED_VAN_HOLD_S + .1, []))


if __name__ == '__main__':
    unittest.main()
