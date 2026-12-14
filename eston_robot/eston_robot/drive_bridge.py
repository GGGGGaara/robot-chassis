"""ROS 2 bridge between the collision-checked command stream and the Estun SRC."""
import argparse
import ipaddress
import json
import math
import signal
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from .base import BaseController, STOP, Velocity
from .src_drive import DriveSample, SrcDrive
from .wheel_check import WheelCheck


class DriveBridge(Node):
    def __init__(self, transport, *, motion, platform, base_frame="eston_base", **kwargs):
        super().__init__("eston_drive", **kwargs)
        self.base = BaseController(linear_limit=.055, lateral_limit=0., angular_limit=.17,
                                   command_timeout=.25, feedback_timeout=.30)
        self.transport = transport
        self.motion = motion
        self.platform = platform
        self.base_frame = base_frame
        self.check = WheelCheck()
        self.motor_stamps = None
        self.motor_speeds = None
        self.health = {}
        self.arm_at = None
        self.applied = None
        self.stop_pending = False
        self.preflight_requested = False
        self.reason = "initializing"
        self.last_protective_stop = None
        self.raw_wheels = None
        self.command_topic = self.resolve_topic_name("cmd_vel_collision_checked")
        self.create_subscription(Twist, self.command_topic, self.on_command,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE))
        for key in ("localization", "perception"):
            topic = self.resolve_topic_name(f"navigation/{key}_valid")
            self.create_subscription(Bool, topic,
                                     lambda msg, name=key: self.on_health(name, msg), 1)
        self.status_pub = self.create_publisher(String, "navigation/safety_status", 10)
        self.ready_pub = self.create_publisher(Bool, "tracer/ready", 10)
        self.odom_pub = self.create_publisher(Odometry, "tracer/wheel_odom", 10)
        self.output_pub = self.create_publisher(Twist, "tracer/cmd_vel", 1)
        self.create_service(SetBool, "navigation/arm", self.on_arm)
        self.timer = self.create_timer(.05, self.tick)

    def on_health(self, name, msg):
        self.health[name] = time.monotonic(), msg.data
        if not msg.data and self.base.enabled:
            self.request_stop(f"{name}_invalid")

    def interlock_reason(self, now):
        if not self.motion:
            return "motion_disabled"
        if sum(name == self.get_name() and ns == self.get_namespace()
               for name, ns in self.get_node_names_and_namespaces()) != 1:
            return "duplicate_drive_bridge"
        if self.count_publishers(self.command_topic) != 1:
            return "ambiguous_command_source"
        for name in ("localization", "perception"):
            stamp, valid = self.health.get(name, (0., False))
            if not valid or now - stamp >= .35:
                return f"{name}_not_ready"
        if not self.base.healthy(now):
            return "src_not_ready"
        return None

    def on_command(self, msg):
        if not self.base.enabled:
            return
        now = time.monotonic()
        reason = self.interlock_reason(now)
        if reason:
            self.request_stop(reason)
            return
        command = Velocity(msg.linear.x, msg.linear.y, msg.angular.z)
        if msg.linear.z or msg.angular.x or msg.angular.y or not self.base.set_command(command, now):
            self.request_stop("invalid_or_expired_command")

    def on_arm(self, request, response):
        if not request.data:
            if not self.motion:
                response.message = "motion_disabled"
                return response
            response.success = self.request_stop("disarmed")
            response.message = "stop_acknowledged" if response.success else self.reason
            return response
        now = time.monotonic()
        response.message = self.interlock_reason(now) or ""
        if response.message or self.stop_pending or not self.base.stop_confirmed(now) or not self.base.enable(now):
            response.message = response.message or "stop_unconfirmed_or_already_armed"
            return response
        self.arm_at = now
        self.reason = "armed"
        self.last_protective_stop = None
        response.success = True
        response.message = self.reason
        return response

    def request_stop(self, reason):
        if reason not in ("initial_stop", "disarmed", "shutdown"):
            now = time.monotonic()
            self.last_protective_stop = dict(
                reason=reason, wheel_check=self.check.last.verdict, wheels=self.raw_wheels,
                encoder_rates=self.check.last.rates,
                accepted_feedback_age_s=now-self.base.feedback.received_at if self.base.feedback else None,
                command_age_s=now-self.base.command_at if self.base.command_at is not None else None,
                health_age_s={name: now-stamp for name, (stamp, _) in self.health.items()})
        if self.base.enabled or reason not in ("initial_stop", "disarmed"):
            self.get_logger().info(f"Stopping SRC: {reason}")
        self.base.stop(time.monotonic())
        self.reason = reason
        self.stop_pending = True
        return self.send_stop()

    def send_stop(self):
        try:
            self.transport.stop()
        except (OSError, ValueError, RuntimeError) as error:
            self.applied = None
            self.reason = "src_stop_unacknowledged"
            self.get_logger().warning(str(error), throttle_duration_sec=2.)
            return False
        self.base.stop(time.monotonic())
        self.applied = STOP
        self.stop_pending = False
        self.publish_output(STOP)
        return True

    def observe(self):
        was_armed = self.base.enabled
        try:
            raw = self.transport.read()
            now = time.monotonic()
            sample = DriveSample.parse(raw, now)
            self.raw_wheels = dict(source_ns=sample.motor_stamps, speed=sample.motor_speeds)
            # Interlocks apply even if one motor report in the same reply is a duplicate.
            if not sample.feedback.ready or sample.feedback.estop or sample.feedback.fault:
                self.base.invalidate_stillness()
                if was_armed:
                    self.request_stop("src_interlock")
            if not sample.feedback.stationary():
                self.base.invalidate_stillness()
            check = self.check.update(raw, sample, straight=not self.base.command.yaw)
            if check.unsafe or check.hold:
                self.base.invalidate_stillness()
                if check.unsafe and self.base.enabled:
                    self.request_stop(check.verdict)
                return
            if self.motor_stamps is not None and any(
                new <= old for new, old in zip(sample.motor_stamps, self.motor_stamps)
            ):
                return
            if not self.base.update_feedback(sample.feedback, now):
                return
            self.motor_stamps = sample.motor_stamps
            self.motor_speeds = sample.motor_speeds
            self.publish_odometry(sample.feedback.velocity)
        except (OSError, ValueError, TypeError, KeyError, OverflowError) as error:
            self.base.invalidate_stillness()
            self.get_logger().warning(str(error), throttle_duration_sec=2.)
            if was_armed:
                self.request_stop("src_feedback_error")
        if was_armed and not self.base.enabled and self.reason == "armed":
            self.request_stop("src_feedback_gap")

    def tick(self):
        if self.stop_pending:
            self.send_stop()
        self.observe()
        now = time.monotonic()
        if (not self.preflight_requested and self.interlock_reason(now) is None
                and self.base.feedback.stationary()):
            self.preflight_requested = True
            self.request_stop("initial_stop")
        if self.base.enabled:
            reason = self.interlock_reason(now)
            if self.check.expired(now):
                reason = "wheel_recheck_timeout"
            if reason or (self.base.command_at is None and now - self.arm_at >= self.base.command_timeout):
                self.request_stop(reason or "initial_command_timeout")
            else:
                output = self.base.output(now)
                if not self.base.enabled:
                    self.request_stop("command_timeout")
                elif self.base.command_at is not None:
                    self.send_velocity(STOP if self.check.last.hold else output)
        self.publish_status()

    def send_velocity(self, command):
        try:
            self.transport.send(command)
        except (OSError, ValueError, RuntimeError) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=2.)
            self.request_stop("src_velocity_unacknowledged")
            return
        self.applied = command
        self.publish_output(command)

    def publish_status(self):
        now = time.monotonic()
        confirmed = self.motion and not self.stop_pending and self.base.stop_confirmed(now)
        # The task server treats zero output as stop evidence. Withhold those fields
        # until independently observed wheels and body have actually settled.
        command = self.applied if self.base.enabled or confirmed else None
        state = dict(mode="hardware" if self.motion else "preview", platform=self.platform,
                     armed=self.base.enabled, reason=self.reason, stop_confirmed=confirmed,
                     wheel_check=self.check.last.verdict, encoder_rates=self.check.last.rates)
        if self.last_protective_stop is not None:
            state["last_protective_stop"] = self.last_protective_stop
        if command is not None:
            state.update(linear=command.x, angular=command.yaw)
        if self.base.fresh(now):
            state["motor_feedback"] = dict(source_ns=self.motor_stamps, reported_speed=self.motor_speeds,
                                           stopped=self.base.feedback.wheels_stopped and not
                                           (self.check.last.unsafe or self.check.last.hold))
        self.status_pub.publish(String(data=json.dumps(state)))
        ready = self.interlock_reason(now) is None and (self.base.enabled or confirmed)
        self.ready_pub.publish(Bool(data=ready))

    def publish_output(self, command):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = command.x, command.y, command.yaw
        self.output_pub.publish(msg)

    def publish_odometry(self, velocity):
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "wheel_odom"
        msg.child_frame_id = self.base_frame
        x, y, yaw = self.base.pose
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        msg.twist.twist.linear.x, msg.twist.twist.linear.y = velocity.x, velocity.y
        msg.twist.twist.angular.z = velocity.yaw
        self.odom_pub.publish(msg)

    def close(self):
        try:
            if self.motion and (self.base.enabled or self.stop_pending):
                self.request_stop("shutdown")
        finally:
            self.transport.close()


def handle_sigterm(_signal, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True, type=ipaddress.IPv4Address)
    parser.add_argument("--bind", type=ipaddress.IPv4Address)
    parser.add_argument("--enable-motion", action="store_true")
    parser.add_argument("--base-frame", default="eston_base")
    args, ros_args = parser.parse_known_args()
    src = SrcDrive(str(args.host), str(args.bind) if args.bind else None, motion=args.enable_motion)
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = DriveBridge(src, motion=args.enable_motion, platform="physical", base_frame=args.base_frame)
    previous_handler = signal.signal(signal.SIGTERM, handle_sigterm)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.close()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
            signal.signal(signal.SIGTERM, previous_handler)


if __name__ == "__main__":
    main()
