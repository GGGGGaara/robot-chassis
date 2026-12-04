"""Unit coverage for visibility and observation history without ROS."""
import unittest

from tracer_bringup.frontier import Grid, ObservationHistory, observation_goals, ray_interior


def grid_with(value):
    return Grid(40,30,.10,(-2.,-1.5),tuple(value(x,y) for y in range(30) for x in range(40)))


class FrontierTests(unittest.TestCase):
    def test_sight_cannot_pass_diagonally_between_occupied_cells(self):
        self.assertEqual(set(ray_interior(2,2)),{(1,0),(0,1),(1,1),(2,1),(1,2)})
        self.assertEqual(set(ray_interior(-2,-2)),{(-1,0),(0,-1),(-1,-1),(-2,-1),(-1,-2)})
        self.assertEqual(ray_interior(0,-3),((0,-1),(0,-2)))

    def test_unknown_behind_wall_is_not_an_observation_goal(self):
        def without_wall(x,_y):
            return 0 if x<30 else -1

        def with_wall(x,y):
            return 100 if x==29 else without_wall(x,y)

        pose=(0.,0.,0.)
        target=(1.5,0.,0.)
        self.assertTrue(observation_goals(grid_with(without_wall),pose,target,.45))
        self.assertEqual(observation_goals(grid_with(with_wall),pose,target,.45),[])

    def test_history_counts_new_cells_outside_footprint_only_once(self):
        history=ObservationHistory()
        robot=(.05,.05)
        history.update(grid_with(lambda _x,_y:-1),robot,.2)
        # Known cells under the body can come from the planner-only seed.
        initial=grid_with(lambda x,y:0 if (x,y)==(20,15) else -1)
        self.assertEqual(history.update(initial,robot,.2,attempted=True),0)
        self.assertEqual(history.empty_attempts,1)
        observed=grid_with(lambda x,y:100 if (x,y)==(30,15) else initial.at(x,y))
        self.assertEqual(history.update(observed,robot,.2,attempted=True),1)
        self.assertEqual(history.empty_attempts,0)
        history.update(initial,robot,.2)
        self.assertEqual(history.update(observed,robot,.2,attempted=True),0)
        self.assertEqual(history.empty_attempts,1)
        self.assertEqual(history.update(observed,(.85,.05),.2,attempted=True),0)
        self.assertEqual(history.empty_attempts,2)

    def test_history_rejects_map_geometry_change(self):
        history=ObservationHistory()
        grid=grid_with(lambda _x,_y:-1)
        history.update(grid,(0.,0.),.2)
        shifted=Grid(grid.width,grid.height,grid.resolution,(-1.,-1.),grid.data)
        with self.assertRaisesRegex(ValueError,'exploration_map_geometry_changed'):
            history.update(shifted,(0.,0.),.2)
