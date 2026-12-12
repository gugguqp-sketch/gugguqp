import unittest

from yongam_north_occlusion import NorthOcclusion


class TurnPassageTest(unittest.TestCase):
    window = {'y_min': -3., 'y_max': 6.}

    @staticmethod
    def track(track_id, y, observed=True):
        return dict(id=track_id, hits=5, observed=observed, velocity_confirmed=True,
                    age_s=0., vy=8., lo=(-2., y, .6), hi=(-1.4, y + .8, 1.2))

    def test_manual_turn_requires_observed_motion_for_extra_slowdown(self):
        sight = NorthOcclusion(((0., 10.),))
        sight.samples = [(.1, ['blocked'])]
        self.assertTrue(sight.blocked_approach(.1))
        for i in range(1, 6):
            sight.watch_crossing(i / 10., self.window, [dict(self.track(1, -4.), vy=0.)])
            self.assertFalse(sight.needs_caution(.6, require_motion=True))
        self.assertTrue(sight.needs_caution(.6, require_motion=False))
        sight.watch_crossing(.6, self.window, [self.track(2, -3.)])
        self.assertTrue(sight.needs_caution(.6, require_motion=True))
        sight.watch_crossing(.65, self.window, [])
        self.assertTrue(sight.needs_caution(.65, require_motion=True))
        self.assertFalse(sight.needs_caution(.83, require_motion=True))
        sight.watch_crossing(.85, self.window, [self.track(2, -1.)])
        sight.watch_crossing(.95, self.window, [self.track(2, 8.)])
        self.assertFalse(sight.needs_caution(.95, require_motion=True))

    def test_slow_while_hidden_or_temporarily_lost(self):
        sight = NorthOcclusion(())
        self.assertEqual(sight.crossing_limit(3.5, 0.), .9)
        sight.watch_crossing(.1, self.window, [self.track(1, 1.)])
        sight.watch_crossing(.2, self.window, [self.track(1, 8., observed=False)])
        self.assertFalse(sight.passage_confirmed)
        self.assertEqual(sight.crossing_limit(3.5, 0.), .9)

    def test_passage_recovers_speed_and_new_approach_restores_limit(self):
        sight = NorthOcclusion(())
        sight.watch_crossing(.1, self.window, [self.track(1, 8.)])
        self.assertFalse(sight.passage_confirmed)
        sight.watch_crossing(.2, self.window, [self.track(1, 1.)])
        sight.watch_crossing(.3, self.window, [self.track(1, 8.)])
        self.assertTrue(sight.passage_confirmed)
        sight.watch_crossing(.4, self.window, [self.track(1, 9.), self.track(2, -5.)])
        self.assertFalse(sight.passage_confirmed)
        self.assertEqual(sight.crossing_limit(3.5, 0.), .9)

    def test_second_approach_prevents_acceleration(self):
        sight = NorthOcclusion(())
        sight.watch_crossing(.1, self.window, [self.track(1, 1.), self.track(2, -5.)])
        sight.watch_crossing(.2, self.window, [self.track(1, 8.), self.track(2, 1.)])
        self.assertFalse(sight.passage_confirmed)
        sight.watch_crossing(.3, self.window, [self.track(2, 8.)])
        self.assertTrue(sight.passage_confirmed)

    def test_link_measured_positions_through_changed_track_ids(self):
        sight = NorthOcclusion(())
        for step, y in enumerate((4.4, 6.0, 7.6)):
            track = dict(self.track(step, y), hits=1, velocity_confirmed=False, vy=0.)
            sight.watch_crossing(step * .1, self.window, [track])
            self.assertEqual(sight.passage_confirmed, step == 2)

    def test_stationary_detections_across_edge_are_not_passage(self):
        sight = NorthOcclusion(())
        for step in range(5):
            tracks = [dict(self.track(i, y), hits=1, velocity_confirmed=False, vy=0.)
                      for i, y in enumerate((3., 6.9, 9.))]
            sight.watch_crossing(step * .1, self.window, tracks)
        self.assertFalse(sight.passage_confirmed)

    def test_lost_occlusion_sample_does_not_toggle_back_to_full_speed(self):
        sight = NorthOcclusion(((0., -30.), (1., -30.)))
        sight.samples = [(1., ['blocked', None])]
        self.assertTrue(sight.blocked_approach(1.))
        self.assertTrue(sight.blocked_approach(1.3))
        sight.samples = [(1.4, ['clear', 'clear'])]
        self.assertFalse(sight.blocked_approach(1.4))

    def test_planned_slowdown_starts_sooner_and_light_brake_ramps_up(self):
        sight = NorthOcclusion(())
        self.assertLess(sight.crossing_limit(3.5, 5.), sight.crossing_safety_limit(3.5, 5.))
        self.assertEqual(sight.crossing_limit(3.5, 0.), .9)
        first = sight.approach_brake(3., 1., 0., .05)
        self.assertAlmostEqual(first, .0165)
        self.assertAlmostEqual(sight.approach_brake(3., 1., first, .05), 2 * first)
        self.assertEqual(sight.approach_brake(3., 1., .12, .05), .12)
        self.assertEqual(sight.approach_brake(2., .9, .12, .05), 0.)


if __name__ == '__main__':
    unittest.main()
