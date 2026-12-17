"""ROS message replay only. No nodes, network or chassis."""
import unittest
from unittest.mock import Mock

import numpy as np


class ExplorationOverlay(unittest.TestCase):
    def test_conservative_hits(self):
        from eston_robot.exploration_grid import overlay_hits
        grid = np.array([[0, -1, 0, 100, 0]], dtype=np.int8)
        fan = ((.01,.01,0.), np.zeros(4), np.array([.1, np.nan, .9, 5.]))
        overlay_hits(grid, (0.,0.), .05, [fan])
        self.assertEqual(grid.tolist(), [[0,-1,100,100,0]])

    def test_ros_exploration_requires_both_fresh_scans(self):
        try:
            import rclpy
        except ImportError:
            self.skipTest("requires ROS 2")
        from geometry_msgs.msg import TransformStamped
        from sensor_msgs.msg import LaserScan
        from eston_robot.nav_health import NavigationHealth
        from eston_robot.exploration_grid import BeamHistory
        h = Mock(rolling=False, scans={}, beam_history=BeamHistory())
        h.scan_stamp = NavigationHealth.scan_stamp
        h.get_clock.return_value.now.return_value.nanoseconds = 10000000000
        h.tf.lookup_transform.return_value = TransformStamped()
        h.recent.return_value = True

        def merge():
            return NavigationHealth.merge_live_observations(
                h, np.zeros((10,10),np.int8), (0.,0.), .05, None)

        for name in ("laser_front","laser_rear"):
            scan = LaserScan(range_min=.05, range_max=4., ranges=[.23]*10)
            scan.header.stamp.sec = 10
            h.scans[name] = [scan]
            if name == "laser_front":
                self.assertIsNone(merge())
        self.assertEqual(merge()[0,4],100)
        h.get_clock.return_value.now.return_value.nanoseconds += 500000000
        self.assertIsNone(merge())
        h.recent.return_value = False
        self.assertIsNone(merge())
