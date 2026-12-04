"""Capture-time alignment without a ROS graph, CAN device or velocity publisher."""
from collections import deque
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from nav_msgs.msg import OccupancyGrid, Odometry
from velocity_gate import Gate


def stamped(message, seconds):
    message.header.stamp.sec = int(seconds)
    message.header.stamp.nanosec = round((seconds-int(seconds))*1e9)
    return message


class LiveAlignment(unittest.TestCase):
    def setUp(self):
        self.gate = SimpleNamespace(live_grid=None, live_pose=None,
                                    live_odom_stamps=deque(maxlen=128),
                                    core=SimpleNamespace(config={}))
        self.gate.live_alignment = lambda stamp: Gate.live_alignment(self.gate, stamp)
        self.wall = patch('velocity_gate.time.time', return_value=100.)
        self.mono = patch('velocity_gate.time.monotonic', return_value=50.)
        self.wall.start(); self.mono.start()
        self.addCleanup(self.wall.stop); self.addCleanup(self.mono.stop)
        grid = stamped(OccupancyGrid(), 99.70)
        grid.header.frame_id = 'odom'
        grid.info.resolution = .1
        grid.info.width = grid.info.height = 1
        grid.info.origin.orientation.w = 1.
        grid.data = [0]
        Gate.live_map(self.gate, grid)

    def odom(self, stamp, frame='odom'):
        msg = stamped(Odometry(), stamp)
        msg.header.frame_id = frame
        msg.child_frame_id = 'base_link'
        msg.pose.pose.orientation.w = 1.
        msg.pose.pose.position.x = stamp
        Gate.live_odom(self.gate, msg)

    def permission(self):
        return Gate.live_permission(self.gate, .03, 0.)

    def test_fresh_older_grid_uses_capture_history_and_latest_pose(self):
        for stamp in (99.69, 99.71, 99.99): self.odom(stamp)
        with patch('velocity_gate.swept_permission', return_value='live_obstacle') as swept:
            self.assertEqual(self.permission(), 'live_obstacle')
        self.assertEqual(swept.call_args.args[3], [99.99, 0., 0.])

    def test_nearby_latest_pose_without_capture_bracket_is_rejected(self):
        self.odom(99.80)
        self.assertEqual(self.permission(), 'live_pose_misaligned')

    def test_bracket_with_excessive_gap_is_rejected(self):
        for stamp in (99.66, 99.99): self.odom(stamp)
        self.assertEqual(self.permission(), 'live_pose_misaligned')

    def test_exact_capture_sample_is_accepted(self):
        for stamp in (99.70, 99.99): self.odom(stamp)
        with patch('velocity_gate.swept_permission', return_value='ok'):
            self.assertEqual(self.permission(), 'ok')

    def test_stale_grid_still_rejected(self):
        for stamp in (99.69, 99.71, 99.99): self.odom(stamp)
        with patch('velocity_gate.time.time', return_value=100.06):
            self.assertEqual(self.permission(), 'live_grid_stale')

    def test_old_pose_header_cannot_be_refreshed_by_recent_receipt(self):
        self.odom(99.69); self.odom(99.71)
        with patch('velocity_gate.time.time', return_value=100.10):
            self.assertEqual(self.permission(), 'live_pose_stale')

    def test_invalid_frame_clears_history(self):
        self.odom(99.69); self.odom(99.71)
        self.odom(99.99, frame='map')
        self.assertIsNone(self.gate.live_pose)
        self.assertFalse(self.gate.live_odom_stamps)

    def test_backward_clock_clears_history(self):
        self.odom(99.99); self.odom(99.70)
        self.assertIsNone(self.gate.live_pose)
        self.assertFalse(self.gate.live_odom_stamps)

    def test_grid_and_pose_receipt_watchdogs_remain_active(self):
        self.odom(99.70); self.odom(99.99)
        with patch('velocity_gate.time.monotonic', return_value=50.36):
            self.assertEqual(self.permission(), 'live_grid_stale')
        self.gate.live_pose = (self.gate.live_pose[0], 99.99, 49.6)
        self.assertEqual(self.permission(), 'live_pose_stale')


if __name__ == '__main__': unittest.main()
