import unittest
import numpy as np

from eston_robot.box_monitor import LAYERS, Monitor, crop, scene_changed


class MonitorTests(unittest.TestCase):
    def setUp(self):
        self.m = Monitor()
        self.empty = np.zeros((80, 80), dtype=np.int8)
        self.box = self.empty.copy()
        self.box[self.m.roi] = 100

    def baseline(self):
        for i in range(10):
            self.m.scan(i, 0)
            for k in LAYERS:
                self.m.grid(k, i+1, i+1, self.empty)
        self.assertIsNotNone(self.m.baseline)

    def test_crop_aligns_expanded_grids(self):
        padded = np.pad(self.box, ((2, 3), (5, 1)), constant_values=-1)
        np.testing.assert_array_equal(crop(padded, (-2.25, -2.10), .05), self.box)
        self.assertEqual(int(self.m.roi.sum()), 36)

    def test_preexisting_box_cannot_arm(self):
        for i in range(20):
            self.m.scan(i, 0)
            for k in LAYERS:
                self.m.grid(k, i+1, i+1, self.box)
        self.assertIsNone(self.m.baseline)

    def test_two_independent_receipt_times_during_echo_confirmation(self):
        self.baseline()
        self.m.scan(100, 8)
        self.m.grid("live", 101, 11, self.box)
        self.m.scan(102, 8)
        self.m.scan(103, 8)
        self.m.grid("slam", 104, 11, self.box)
        for k in LAYERS:
            self.m.grid(k, 109, 12, self.box)
        report = self.m.report(115)
        self.assertEqual(report["echo_ns"], 100)
        self.assertEqual(report["maps"]["live"]["first_ns"], 101)
        self.assertEqual(report["maps"]["slam"]["first_ns"], 104)
        self.assertEqual(report["maps"]["slam"]["new_occupied"], 36)

    def test_transient_and_repeated_map_not_confirmation(self):
        self.baseline()
        self.m.scan(20, 5)
        self.m.grid("live", 21, 11, self.box)
        self.m.scan(22, 0)
        for i in range(3):
            self.m.scan(30+i, 4)
        self.m.grid("live", 40, 12, self.box)
        self.m.grid("live", 42, 12, self.box)
        self.m.grid("live", 43, 13, self.empty)
        maps = self.m.report(50)["maps"]
        self.assertEqual(maps["live"]["state"], "not_observed")
        self.assertIsNone(maps["live"]["delay_ms"])
        self.assertEqual(maps["slam"]["state"], "no_fresh_map")
        with self.assertRaises(ValueError):
            self.m.grid("live", 51, 11, self.box)

    def test_scattered_noise_does_not_release_idle_filter(self):
        reference = np.ones(12)
        current = reference.copy()
        current[::3] = .5
        self.assertFalse(scene_changed(reference, current))
        current[-2:] = .4
        self.assertTrue(scene_changed(reference, current))

    def test_prior_occupancy_is_not_echo_response(self):
        self.baseline()
        self.m.grid("live", 80, 11, self.box)
        for i in range(3):
            self.m.scan(100+i, 6)
        for i in range(2):
            self.m.grid("live", 110+i, 12+i, self.box)
        result = self.m.report(120)["maps"]["live"]
        self.assertEqual(result["pre_echo_occupied"], 36)
        self.assertIsNone(result["delay_ms"])

    def test_two_updates_can_arrive_before_third_scan(self):
        self.baseline()
        self.m.scan(100, 5)
        self.m.grid("slam", 101, 11, self.box)
        self.m.scan(102, 4)
        self.m.grid("slam", 103, 12, self.box)
        self.m.scan(104, 5)
        result = self.m.report(105)
        self.assertEqual(result["maps"]["slam"]["first_ns"], 101)
        self.assertEqual(result["echo_frames"], 3)

    def test_can_wait_past_old_session_timeout(self):
        self.baseline()
        for i in range(3):
            self.m.scan(600_000_000_000+i, 6)
        self.assertEqual(self.m.echo, 600_000_000_000)
