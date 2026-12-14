import unittest

import numpy as np

from eston_robot.base import Velocity
from eston_robot.observed_step import clearance, command_clearance, fine_forward_grid, mark_observed, nearly_straight, proposals, straight_new_clearance


class ObservedStepTests(unittest.TestCase):
    def test_observed_segment_reduces_distance(self):
        grid = np.zeros((80, 80), dtype=np.int8)
        steps = proposals(grid, (-2., -2.), .05, (0., 0., 0.), (1.5, -.3))
        self.assertTrue(steps)
        self.assertEqual((steps[0]["unknown"], steps[0]["occupied"]), (0, 0))
        self.assertGreater(steps[0]["progress_m"], .30)

    def test_new_unknown_or_occupied_cells_are_not_authorized(self):
        grid = np.zeros((80, 80), dtype=np.int8)
        grid[:, 51:] = -1
        grid[40, 50] = 100
        sample = clearance(grid, (-2., -2.), .05, (0., 0., 0.), [(0., 0., 0.), (.2, 0., 0.)])
        self.assertGreater(sample["unknown"], 0)
        self.assertGreater(sample["occupied"], 0)

    def test_scan_fan_fills_only_contiguous_observations_of_unknown(self):
        grid = np.full((80, 80), -1, dtype=np.int8)
        grid[40, 52] = 100
        angles = np.radians(np.arange(-45, 45.1, .5))
        distances = np.full_like(angles, 2.)
        distances[np.abs(angles) < .055] = np.nan
        result = mark_observed(grid, (-2., -2.), .05,
                               [((0., 0., 0.), angles, distances)], (0., 0.))
        self.assertEqual(result[40, 51], -1)
        self.assertEqual(result[40, 52], 100)
        self.assertEqual(result[45, 52], 0)

    def test_short_command_does_not_authorize_unknown_or_hit(self):
        grid = np.zeros((80, 80), dtype=np.int8)
        args = ((-2., -2.), .05, (0., 0., 0.), Velocity(x=.05))
        self.assertEqual(command_clearance(grid, *args)["unknown"], 0)
        grid[40, 50] = -1
        self.assertGreater(command_clearance(grid, *args)["unknown"], 0)
        grid[40, 50] = 100
        self.assertGreater(command_clearance(grid, *args)["occupied"], 0)


    def test_forward_strip_counts_new_space_and_still_checks_existing_obstacles(self):
        grid = np.zeros((80, 80), dtype=np.int8)
        # Side cells behind the front edge are not newly crossed on a straight shift.
        grid[45,39] = -1
        args = ((-2., -2.), .05, (0., 0., 0.), .12)
        self.assertEqual(straight_new_clearance(grid,*args), {"unknown":0,"occupied":0})
        grid[40,49] = -1
        self.assertGreater(straight_new_clearance(grid,*args)["unknown"], 0)
        grid[44,40] = 100
        self.assertGreater(straight_new_clearance(grid,*args)["occupied"], 0)

    def test_fine_forward_coverage_requires_rays_for_actual_sweep(self):
        grid = np.zeros((80, 80), dtype=np.int8)
        grid[40, 49] = -1
        origin = (-2., -2.)
        pose, distance = (.031, 0., 0.), .036
        angles = np.radians(np.arange(-20, 20.1, .5))
        ranges = np.full_like(angles, .59)
        rays = [((0., 0., 0.), angles, ranges)]
        cells = {}
        coarse = mark_observed(grid, origin, .05, rays, pose[:2])
        check = straight_new_clearance(coarse, origin, .05, pose, distance,
                                       padding=.065, diagnostics=cells)
        self.assertEqual(check, {"unknown": 1, "occupied": 0})
        self.assertEqual(cells["unknown"][0]["base_xy"], [.444, .025])
        self.assertTrue(cells["unknown"][0]["body"])

        fine = fine_forward_grid(coarse, origin, .05, rays, pose[:2])
        self.assertEqual(straight_new_clearance(*fine, pose, distance, padding=.065),
                         {"unknown": 0, "occupied": 0})

        ranges[(angles > .035) & (angles < .09)] = np.nan
        fine = fine_forward_grid(coarse, origin, .05, rays, pose[:2])
        self.assertGreater(straight_new_clearance(*fine, pose, distance, padding=.065)["unknown"], 0)

        grid[40, 49] = 100
        fine = fine_forward_grid(grid, origin, .05, rays, pose[:2])
        self.assertGreater(straight_new_clearance(*fine, pose, distance, padding=.065)["occupied"], 0)

    def test_nearly_straight_rejects_sustained_turn_and_large_spike(self):
        self.assertTrue(nearly_straight(.024, [.004, .006, .024]))
        self.assertFalse(nearly_straight(.024, [.019, .023, .024]))
        self.assertFalse(nearly_straight(.045, [.004, .006, .045]))
        self.assertFalse(nearly_straight(.024, [.024]))
