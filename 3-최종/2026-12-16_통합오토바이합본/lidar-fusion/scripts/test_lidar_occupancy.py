import unittest

from lidar_occupancy import OccupancyGrid, crossed_cells


class LidarOccupancyTest(unittest.TestCase):
    def test_hit_leaves_space_behind_it_unobserved(self):
        grid = OccupancyGrid(resolution=1.)
        grid.observe(1., (.5, .5, .5), [(3.5, .5, .5)])
        hits, passed = grid.states(1.)
        self.assertIn((3, 0, 0), hits)
        self.assertIn((2, 0, 0), passed)
        self.assertNotIn((4, 0, 0), hits | passed)

    def test_fresh_surface_takes_precedence_over_other_rays(self):
        grid = OccupancyGrid(resolution=1.)
        grid.observe(1., (.5, .5, .5), [(2.5, .5, .5), (4.5, .5, .5)], ray_stride=1)
        hits, passed = grid.states(1.1)
        self.assertIn((2, 0, 0), hits)
        self.assertNotIn((2, 0, 0), passed)
        hits, passed = grid.states(1.31)
        self.assertFalse(hits)
        self.assertFalse(passed)

    def test_diagonal_crossings_do_not_report_corner_only_cells(self):
        cells = list(crossed_cells((.5, .5, .5), (-2.5, -2.5, -2.5), 1.))
        self.assertEqual(cells, [(0, 0, 0), (-1, -1, -1), (-2, -2, -2)])
