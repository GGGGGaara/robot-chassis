import math
import unittest

from eston_robot.slam_input import SessionOdometry, merged_ranges, scans_from_status


class SlamInputTests(unittest.TestCase):
    def test_front_and_rear_both_contribute_to_scan(self):
        def laser(name, x, yaw):
            return {
                "device_info": {"device_name": name},
                "install_info": {"x": x, "y": 0., "z": .2, "yaw": yaw, "upside": True},
                "header": {"data_nsec": "100000"},
                "beams": [{"valid": True, "dist": 1.}, {"valid": False, "dist": 3.}],
            }
        scans = scans_from_status({"lasers": [laser("laser", .35, 0.), laser("laser1", -.35, 180.)]})
        result = merged_ranges(scans)
        self.assertAlmostEqual(result[360], 1.35)
        self.assertAlmostEqual(result[0], 1.35)
        self.assertEqual(sum(map(math.isfinite, result)), 2)

    def test_odometry_ignores_old_map_pose_and_command_velocity(self):
        odom = SessionOdometry()
        sample = {"time": 1000, "vx": .1, "vy": 0., "w": 0., "r_vx": 9.,
                  "x": 100., "y": 200., "angle": 1., "is_stop": False}
        self.assertEqual(odom.update(sample, 1_000_000_000)[0], (0., 0., 0.))
        self.assertAlmostEqual(odom.update(sample, 1_200_000_000)[0][0], .02)
        with self.assertRaisesRegex(RuntimeError, "feedback gap"):
            odom.update(sample, 2_000_000_000)
