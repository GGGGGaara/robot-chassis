"""Authorize only the observed short sweep of collision-filtered Nav2 commands."""
from collections import deque

import json
import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from .base import Velocity
from .observed_step import command_clearance, nearly_straight, straight_new_clearance


class RollingGuard(Node):
    def __init__(self):
        super().__init__("eston_rolling_guard", namespace="/eston")
        self.map = None
        self.forward_maps = deque(maxlen=2)
        self.wheels = None
        self.yaw_history = deque(maxlen=5)
        self.health = {}
        self.command = None
        self.command_time = 0.
        self.previous_reason = None
        self.detail = {}
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.output = self.create_publisher(Twist, "cmd_vel_collision_checked", 1)
        self.status = self.create_publisher(String, "navigation/rolling_guard_status", 1)
        self.create_subscription(Twist, "cmd_vel_obstacle_checked", self.on_command, 1)
        self.input_topic = self.resolve_topic_name("cmd_vel_obstacle_checked")
        self.create_subscription(Odometry, "tracer/wheel_odom", self.on_wheels, 5)
        self.create_subscription(OccupancyGrid, "map", self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(OccupancyGrid, "navigation/forward_coverage", self.on_forward_map, 1)
        for part in ("localization", "perception"):
            self.create_subscription(Bool, f"navigation/{part}_valid",
                                     lambda msg, key=part: self.on_health(key, msg), 1)
        self.create_timer(.04, self.tick)

    def on_command(self, msg):
        self.command = msg
        self.command_time = time.monotonic()

    def on_health(self, part, msg):
        self.health[part] = time.monotonic(), msg.data

    def on_wheels(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if self.wheels is not None and stamp <= self.wheels[0]:
            return
        twist = msg.twist.twist
        motion = Velocity(twist.linear.x, twist.linear.y, twist.angular.z)
        if (msg.header.frame_id == "wheel_odom" and msg.child_frame_id == "eston_base"
                and motion.finite() and math.hypot(motion.x,motion.y) <= .15 and abs(motion.yaw) <= .30):
            received = time.monotonic()
            self.wheels = stamp, received, motion
            self.yaw_history.append((received,motion.yaw))
        else:
            self.wheels = None
            self.yaw_history.clear()

    def on_map(self, msg):
        self.map = self.read_grid(msg, self.map, .05, 250000)

    def on_forward_map(self, msg):
        previous = self.forward_maps[-1] if self.forward_maps else None
        sample = self.read_grid(msg, previous, .01, 40000)
        if sample is None:
            self.forward_maps.clear()
        elif sample is not previous:
            self.forward_maps.append(sample)

    @staticmethod
    def read_grid(msg, previous, resolution, max_cells):
        info = msg.info
        q = info.origin.orientation
        origin = (info.origin.position.x, info.origin.position.y)
        if (msg.header.frame_id != "eston_map" or not abs(info.resolution - resolution) < .0001
                or not 0 < info.width * info.height <= max_cells
                or len(msg.data) != info.width * info.height
                or not all(map(math.isfinite, (*origin, q.x, q.y, q.z, q.w)))
                or abs(q.x)+abs(q.y)+abs(q.z)+abs(q.w-1.) > 1e-6):
            return None
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if previous is not None and stamp <= previous[0]:
            return previous
        grid = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        return stamp, time.monotonic(), grid, origin, info.resolution

    def check(self):
        self.detail = {}
        now = time.monotonic()
        msg = self.command
        if msg is None or now - self.command_time >= .18 or self.count_publishers(self.input_topic) != 1:
            return "command_unavailable"
        for part in ("localization", "perception"):
            stamp, valid = self.health.get(part, (0., False))
            if not valid or now-stamp >= .20:
                return f"{part}_invalid"
        motion = Velocity(msg.linear.x, msg.linear.y, msg.angular.z)
        if (not motion.finite() or motion.y != 0 or not 0 <= motion.x <= .055
                or abs(motion.yaw) > .17 or msg.linear.z or msg.angular.x or msg.angular.y):
            return "invalid_velocity"
        if motion.x == 0 and motion.yaw == 0:
            return "zero_command"
        if self.map is None:
            return "live_map_missing"
        stamp, receipt, grid, origin, resolution = self.map
        map_stamp = stamp
        if not 0 <= (self.get_clock().now().nanoseconds-stamp)*1e-9 < .50 or now-receipt >= .50:
            return "live_map_stale"
        try:
            pose = self.tf.lookup_transform("eston_map", "eston_base", Time())
        except TransformException:
            return "pose_missing"
        age = (self.get_clock().now().nanoseconds-Time.from_msg(pose.header.stamp).nanoseconds)*1e-9
        p, q = pose.transform.translation, pose.transform.rotation
        if (not 0 <= age < .25 or not all(map(math.isfinite, (p.x,p.y,q.z,q.w)))
                or abs(q.z*q.z+q.w*q.w-1.) > .01):
            return "pose_invalid"
        if self.wheels is None:
            return "wheel_feedback_missing"
        wheel_stamp, wheel_receipt, measured = self.wheels
        if not 0 <= (self.get_clock().now().nanoseconds-wheel_stamp)*1e-9 < .25 or now-wheel_receipt >= .25:
            return "wheel_feedback_stale"
        current_pose = (p.x,p.y,2*math.atan2(q.z,q.w))
        sweeps = [command_clearance(grid, origin, resolution, current_pose, velocity)
                  for velocity in (motion, measured)]
        self.detail = {"pose": current_pose, "map_age_s": round(now-receipt,3),
                       "map_stamp_ns": map_stamp, "wheel_stamp_ns": wheel_stamp,
                       "command": [motion.x,motion.y,motion.yaw],
                       "measured": [measured.x,measured.y,measured.yaw],
                       "command_sweep": sweeps[0], "measured_sweep": sweeps[1]}
        if any(sample["occupied"] for sample in sweeps):
            return "occupied_sweep"
        if any(sample["unknown"] for sample in sweeps):
            # An exactly straight command need not claim unobserved space swept
            # at the parked pose. Permit only with nearly straight wheel feedback.
            recent = [rate for receipt,rate in self.yaw_history if now-receipt < .23]
            if (motion.x <= 0 or motion.yaw != 0 or not nearly_straight(measured.yaw, recent)
                    or abs(measured.y) > .003 or measured.x < -.005):
                self.detail["check"] = "curved_or_measured_drift"
                return "unknown_sweep"
            distance = 1.2 * max(motion.x, measured.x)
            forward = straight_new_clearance(grid, origin, resolution, current_pose, distance, padding=.065)
            self.detail["forward_strip"] = forward
            if forward["occupied"]:
                return "occupied_sweep"
            if forward["unknown"]:
                cells = {}
                straight_new_clearance(grid, origin, resolution, current_pose, distance,
                                       padding=.065, diagnostics=cells)
                self.detail["forward_cells"] = cells
                fine = next((sample for sample in self.forward_maps
                             if sample[0] == map_stamp and now-sample[1] < .50), None)
                if fine is not None:
                    refined = straight_new_clearance(fine[2], fine[3], fine[4], current_pose,
                                                     distance, padding=.065)
                    self.detail["refined_forward_strip"] = refined
                    if refined["occupied"]:
                        return "occupied_sweep"
                    if not refined["unknown"]:
                        return "clear"
                self.detail["check"] = "forward_strip_unobserved"
                return "unknown_sweep"
        return "clear"

    def tick(self):
        reason = self.check()
        self.output.publish(self.command if reason == "clear" else Twist())
        if reason != self.previous_reason:
            details = json.dumps(self.detail, separators=(",", ":")) if self.detail else ""
            self.get_logger().info(f"{reason} {details}".rstrip())
            self.previous_reason = reason
        self.status.publish(String(data=reason))


def main():
    rclpy.init()
    node = RollingGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
