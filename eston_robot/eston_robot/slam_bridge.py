"""Publish status-only SRC inputs to a new ROS 2 mapping session."""
import argparse
from array import array
import ipaddress
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from .robokit import query_status
from .slam_input import SessionOdometry, merged_ranges, scan_ranges, scans_from_status


FRAMES = {"laser": "eston_laser_front", "laser1": "eston_laser_rear"}
BASE = "eston_base"
ODOM = "eston_odom"


def transform(stamp, parent, child, x, y, z, yaw):
    msg = TransformStamped()
    msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, parent, child
    msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = x, y, z
    msg.transform.rotation.z, msg.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return msg


def laser_scan(stamp, frame, ranges, start):
    msg = LaserScan()
    msg.header.stamp, msg.header.frame_id = stamp, frame
    msg.angle_min = math.radians(start)
    msg.angle_increment = math.radians(.5)
    msg.angle_max = msg.angle_min + (len(ranges) - 1) * msg.angle_increment
    msg.range_min, msg.range_max = .05, 21.
    msg.ranges = array("f", ranges)
    return msg


class Bridge(Node):
    def __init__(self):
        super().__init__("eston_slam_bridge")
        self.integrator = SessionOdometry()
        self.odom = self.create_publisher(Odometry, "/eston/odom", 10)
        self.lasers = {
            name: self.create_publisher(LaserScan, f"/eston/{frame.removeprefix('eston_')}/scan",
                                        qos_profile_sensor_data)
            for name, frame in FRAMES.items()
        }
        self.combined = self.create_publisher(LaserScan, "/eston/scan", qos_profile_sensor_data)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.mounts = None
        self.scan_times = None

    def publish_status(self, status, *, publish_merged=True):
        if status.get("ret_code") != 0:
            raise ValueError("SRC status request failed")
        scans = scans_from_status(status)
        scan_times = tuple(scans[name][-1] for name in FRAMES)
        if self.scan_times and any(current <= previous for current, previous in zip(scan_times, self.scan_times)):
            raise ValueError("duplicate or out-of-order laser scan")
        mounts = {name: scan[:4] for name, scan in scans.items()}
        if self.mounts is not None and mounts != self.mounts:
            raise RuntimeError("laser mounts changed during mapping")
        (x, y, yaw), velocity = self.integrator.update(status, min(scan_times))
        self.scan_times = scan_times
        stamp = self.get_clock().now().to_msg()
        if self.mounts is None:
            self.static_tf.sendTransform([transform(stamp, BASE, FRAMES[name], *mount)
                                          for name, mount in mounts.items()])
            self.mounts = mounts
        odom_tf = transform(stamp, ODOM, BASE, x, y, 0., yaw)
        self.tf.sendTransform(odom_tf)
        odom = Odometry()
        odom.header, odom.child_frame_id = odom_tf.header, BASE
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation = odom_tf.transform.rotation
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = velocity.x, velocity.y
        odom.twist.twist.angular.z = velocity.yaw
        self.odom.publish(odom)
        for name, scan in scans.items():
            self.lasers[name].publish(laser_scan(stamp, FRAMES[name], scan_ranges(scan[4], -95., 381), -95.))
        if publish_merged:
            self.combined.publish(laser_scan(stamp, BASE, merged_ranges(scans), -180.))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--host", type=ipaddress.IPv4Address)
    source.add_argument("--replay", type=Path)
    parser.add_argument("--bind", type=ipaddress.IPv4Address)
    args = parser.parse_args()
    records = iter(json.loads(args.replay.read_text(encoding="utf-8"))) if args.replay else None
    rclpy.init()
    node = Bridge()
    try:
        while rclpy.ok():
            try:
                sample = next(records) if records is not None else query_status(
                    str(args.host), str(args.bind) if args.bind else None,
                    timeout=.45, queries=["summary"])["summary"]
                node.publish_status(sample)
            except StopIteration:
                break
            except (OSError, ValueError, KeyError, TypeError) as error:
                node.get_logger().warning(str(error), throttle_duration_sec=2.)
            rclpy.spin_once(node, timeout_sec=0.)
            time.sleep(.14 if records is not None else .07)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
