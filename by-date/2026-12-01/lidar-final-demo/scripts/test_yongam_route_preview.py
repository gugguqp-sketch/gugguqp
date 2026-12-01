import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from yongam_route_preview import (PEDESTRIAN_DRAW_S, PEDESTRIAN_HOLD_S, POST_DRAW_S,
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

    def draw(self, timestamp, tracks, focus=()):
        self.draw_box.reset_mock()
        self.preview.draw_boxes(tracks, focus, self.ego, True, 3, True, timestamp)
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


if __name__ == '__main__':
    unittest.main()
