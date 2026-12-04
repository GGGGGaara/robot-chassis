"""Capture-time cloud/TF alignment without a fixed delay; no ROS graph or CAN."""
from collections import deque
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from builtin_interfaces.msg import Time
from common import settings, mount_matrix
from dimos_ros_bridge import Bridge


def cloud(stamp):
    points=np.tile([2.,0.,.1],(250,1))
    msg=Bridge.ros_cloud(points,'mid360_link',stamp)
    return SimpleNamespace(header=SimpleNamespace(frame_id='mid360_link',
        stamp=SimpleNamespace(sec=msg.header.stamp.sec,nsec=msg.header.stamp.nanosec)),
        fields=msg.fields,data=msg.data,height=msg.height,width=msg.width,
        is_bigendian=msg.is_bigendian,point_step=msg.point_step,row_step=msg.row_step)


class BridgeTiming(unittest.TestCase):
    def setUp(self):
        config=settings();mount=mount_matrix(config);self.events=[]
        self.bridge=SimpleNamespace(config=config,mount=mount,lock=threading.Lock(),
            poses=deque([(123.,mount.copy(),39.99),(123.1,mount.copy(),39.99)]),
            fix=(np.eye(4),39.99),pending=deque(),last_pose=0.,previous=None,
            cloud_ok=False,last_cloud=0.,tf_msg=Bridge.tf_msg,ros_cloud=Bridge.ros_cloud,
            get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:Time())),
            get_logger=lambda:Mock(),Cloud=SimpleNamespace(lcm_decode=lambda value:value))
        self.bridge.tf=Mock()
        self.bridge.tf.sendTransform.side_effect=lambda _:self.events.append('tf')
        for name in ('odom','points','sensor_points','raw_points','loc','perception'):
            publisher=Mock()
            publisher.publish.side_effect=lambda _,name=name:self.events.append(name)
            setattr(self.bridge,name,publisher)

    def tick(self,wall=123.12,monotonic=40.):
        with patch('dimos_ros_bridge.time.time',return_value=wall), patch('dimos_ros_bridge.time.monotonic',return_value=monotonic):
            Bridge.tick(self.bridge)

    def test_aligned_cloud_is_published_immediately_with_original_stamp(self):
        message=cloud(123.05)
        self.bridge.pending.append((message,39.999))
        self.tick()
        self.bridge.raw_points.publish.assert_called_once()
        output=self.bridge.raw_points.publish.call_args.args[0]
        self.assertEqual(output.header.stamp.sec,message.header.stamp.sec)
        self.assertEqual(output.header.stamp.nanosec,message.header.stamp.nsec)
        self.assertLess(self.events.index('tf'),self.events.index('raw_points'))
        self.assertEqual(len(self.bridge.pending),0)

    def test_cloud_waits_for_bracketing_odometry(self):
        self.bridge.poses.pop()
        self.bridge.pending.append((cloud(123.05),39.99))
        self.tick()
        self.bridge.raw_points.publish.assert_not_called()
        self.assertEqual(len(self.bridge.pending),1)
        self.bridge.poses.append((123.1,self.bridge.mount.copy(),40.01))
        self.tick(monotonic=40.02)
        self.bridge.raw_points.publish.assert_called_once()

    def test_newer_unmatched_cloud_does_not_starve_older_aligned_cloud(self):
        self.bridge.pending.extend([(cloud(123.02),39.98),(cloud(123.2),39.99)])
        self.tick(wall=123.21)
        self.bridge.raw_points.publish.assert_called_once()
        self.assertEqual(len(self.bridge.pending),1)
        self.assertEqual(self.bridge.pending[0][0].header.stamp.nsec,cloud(123.2).header.stamp.nsec)

    def test_stale_or_future_cloud_never_gets_a_new_stamp(self):
        self.bridge.poses.append((123.3,self.bridge.mount.copy(),39.99))
        for stamp in (122.,123.2):
            self.bridge.pending=deque([(cloud(stamp),39.99)])
            self.tick(wall=123.12)
        self.bridge.raw_points.publish.assert_not_called()

    def test_new_site_uses_fresh_lio_without_reference_alignment(self):
        self.bridge.session_localization=True
        self.bridge.fix=None
        self.bridge.pending.append((cloud(123.05),39.999))
        self.tick()
        self.assertTrue(self.bridge.loc.publish.call_args.args[0].data)
        self.assertTrue(self.bridge.perception.publish.call_args.args[0].data)
        transforms=self.bridge.tf.sendTransform.call_args.args[0]
        self.assertEqual([(v.header.frame_id,v.child_frame_id) for v in transforms],[('odom','base_link')])
        self.tick(wall=123.5,monotonic=40.5)
        self.assertFalse(self.bridge.loc.publish.call_args.args[0].data)
        self.assertFalse(self.bridge.perception.publish.call_args.args[0].data)


if __name__=='__main__':
    unittest.main()
