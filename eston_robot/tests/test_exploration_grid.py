import unittest

import numpy as np

from eston_robot.exploration_grid import BeamHistory, project_cells


class ExplorationGridTests(unittest.TestCase):
    def test_world_alignment_and_unknown_outside_source(self):
        source = np.array([[0, 100], [-1, 0]], dtype=np.int8)
        output = project_cells(source, (-1., -1.), 1., side=4)
        self.assertEqual(output[1:3, 1:3].tolist(), source.tolist())
        self.assertTrue(np.all(output[0, :] == -1))

    def test_partial_unknown_never_becomes_free_and_obstacle_wins(self):
        source = np.array([[-1, 100], [0, 0]], dtype=np.int8)
        output = project_cells(source, (-1.5, -1.5), 1., side=4)
        self.assertEqual(output[0, 0], -1)
        self.assertEqual(output[1, 1], 100)

class BeamHistoryTests(unittest.TestCase):
    def test_keeps_brief_aligned_evidence_and_expires_without_both_sensors(self):
        history = BeamHistory()
        history.set_alignment((0.,0.,0.))
        history.add("laser_front", .10, "front earlier")
        history.add("laser_front", .28, "front recent")
        history.add("laser_rear", .27, "rear recent")
        self.assertEqual(set(history.current(.41)), {"front earlier","front recent","rear recent"})
        self.assertEqual(history.current(.55), [])

    def test_map_correction_clears_previous_fans(self):
        history = BeamHistory()
        history.set_alignment((0.,0.,0.))
        history.add("laser_front", .10, "front")
        history.add("laser_rear", .11, "rear")
        self.assertEqual(set(history.current(.15)), {"front","rear"})
        history.set_alignment((.04,0.,0.))
        self.assertEqual(history.current(.16), [])
