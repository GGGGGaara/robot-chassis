"""Exercise the production ROS bridge and team action against recorded wheel samples."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
import uuid

from action_msgs.msg import GoalStatus
from classroom_interfaces.action import Navigate
from geometry_msgs.msg import TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster
from tracer_bringup.nav2_adapter import Nav2Adapter

from eston_robot.drive_bridge import DriveBridge


class WheelReplay:
    def __init__(self, records, *, freeze_after_motion=False, startup=False):
        self.still = [r for r in records if r["phase"] == "outbound_settle"
                      and r["is_stop"] and all(m["stop"] for m in r["motor_info"])]
        self.moving = [r for r in records if r["phase"] == "outbound" and r["vx"] > .025]
        # The recorded stage-1 launch exceeds the straight-line limit.
        # Keep it as a separate rejection case. Use a contiguous settled
        # section (no rescaling or sample filtering) for nominal arrivals.
        if not startup:
            self.moving = self.moving[4:]
        if min(len(self.still), len(self.moving)) < 5:
            raise ValueError("capture needs both stationary and moving samples")
        self.freeze_after_motion = freeze_after_motion
        self.records = self.still
        self.read_index = 0
        self.epoch = 0
        self.last = None
        self.freeze = False
        self.coast_frames = 0
        self.motion_commands = []
        self.stop_count = 0
        self.stationary_after_stop = 0
        self.output_seen = threading.Event()

    def change_segment(self, records):
        self.records = records
        self.read_index = 0
        self.epoch += 1_000_000_000_000

    def read(self):
        if self.freeze:
            return self.last
        if self.coast_frames:
            self.coast_frames -= 1
        elif self.read_index == len(self.records):
            self.change_segment(self.records)
        if self.records is self.moving and self.stop_count > 1 and not self.coast_frames:
            self.change_segment(self.still)
        row = self.records[self.read_index]
        self.read_index += 1
        raw = {key: row[key] for key in ("vx", "vy", "w", "is_stop")}
        raw["motor_info"] = deepcopy(row["motor_info"])
        for motor in raw["motor_info"]:
            stamp = int(motor["header"]["data_nsec"])
            motor["header"]["data_nsec"] = str(self.epoch + stamp)
        raw.update(ret_code=0, current_lock={"locked": False}, task_id="", manualBlock=True,
                   blocked=False, charging=False, emergency=False, driver_emc=False,
                   soft_emc=False, errors=[], fatals=[])
        if self.stop_count > 1 and raw["is_stop"]:
            self.stationary_after_stop += 1
            self.freeze = self.freeze_after_motion
        self.last = raw
        return raw

    def send(self, command):
        if command.x:
            if not self.motion_commands:
                self.change_segment(self.moving)
            self.motion_commands.append(command)
            self.output_seen.set()

    def stop(self):
        self.stop_count += 1
        if self.motion_commands:
            self.change_segment(self.moving)
            self.coast_frames = 4

    def close(self):
        pass


class FakeNav2(Node):
    def __init__(self, namespace, transport, arrive):
        super().__init__("fake_nav2", namespace=namespace)
        self.transport = transport
        self.arrive = arrive
        self.goal_finished = threading.Event()
        self.pose = 0.
        self.moving = False
        self.vel = self.create_publisher(Twist, "cmd_vel_collision_checked", 1)
        self.localized = self.create_publisher(Bool, "navigation/localization_valid", 1)
        self.perception = self.create_publisher(Bool, "navigation/perception_valid", 1)
        self.tf = TransformBroadcaster(self)
        self.create_timer(.04, self.publish)
        self.server = ActionServer(self, NavigateToPose, "navigate_to_pose", self.follow,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=ReentrantCallbackGroup())

    def publish(self):
        self.localized.publish(Bool(data=True))
        self.perception.publish(Bool(data=True))
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "eston_map"
        msg.child_frame_id = "eston_base"
        msg.transform.translation.x = self.pose
        msg.transform.rotation.w = 1.
        self.tf.sendTransform(msg)
        command = Twist()
        if self.moving:
            command.linear.x = .055
        self.vel.publish(command)

    def follow(self, goal):
        self.moving = True
        start = time.monotonic()
        try:
            while time.monotonic() - start < 8.:
                if goal.is_cancel_requested:
                    goal.canceled()
                    return NavigateToPose.Result()
                if self.arrive and self.transport.output_seen.is_set() and time.monotonic() - start > .6:
                    self.pose = goal.request.pose.pose.position.x
                    goal.succeed()
                    return NavigateToPose.Result()
                time.sleep(.02)
            goal.abort()
            return NavigateToPose.Result()
        finally:
            self.moving = False
            self.goal_finished.set()


def wait_until(condition, timeout=8.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(.02)
    raise AssertionError("ROS condition did not complete before deadline")


class NavigationTests(unittest.TestCase):
    def exercise(self, *, cancel=False, freeze=False, startup=False):
        namespace = "/eston_check_" + uuid.uuid4().hex[:8]
        replay = WheelReplay(self.records, freeze_after_motion=freeze, startup=startup)
        with tempfile.TemporaryDirectory() as folder:
            sha = "a" * 64
            destinations = Path(folder) / "targets.json"
            destinations.write_text(json.dumps(dict(frame_id="map", units="m", map_sha256=sha,
                                                    locations={"A": [.35, 0., 0.]})), encoding="utf-8")
            params = dict(enable_execution=True, backend_namespace=namespace, map_frame="eston_map",
                          base_frame="eston_base", reference_map_sha256=sha,
                          destinations_file=str(destinations), evidence_platform="bag",
                          report_directory=folder, stop_timeout_sec=2.0, mission_timeout_sec=10.)
            task = Nav2Adapter(namespace=namespace,
                               parameter_overrides=[Parameter(key, value=value) for key, value in params.items()])
            drive = DriveBridge(replay, motion=True, platform="bag", namespace=namespace)
            nav = FakeNav2(namespace, replay, arrive=not cancel)
            client_node = Node("eston_test_client", namespace=namespace)
            client = ActionClient(client_node, Navigate, "navigation/navigate")
            executor = MultiThreadedExecutor(num_threads=8)
            for node in (drive, nav, task, client_node):
                executor.add_node(node)
            spin = threading.Thread(target=executor.spin, daemon=True)
            spin.start()
            try:
                wait_until(lambda: client.server_is_ready() and task.readiness() is None)
                self.assertFalse(replay.motion_commands)
                request = Navigate.Goal(task_id=uuid.uuid4().hex, target_location="A")
                goal = client.send_goal_async(request)
                wait_until(goal.done)
                handle = goal.result()
                self.assertTrue(handle.accepted)
                result = handle.get_result_async()
                self.assertTrue(replay.output_seen.wait(5.), task.snapshot())
                if cancel:
                    cancellation = handle.cancel_goal_async()
                    wait_until(cancellation.done)
                    self.assertTrue(cancellation.result().goals_canceling)
                wait_until(result.done)
                outcome = result.result()
                receipt = task.snapshot()["result"]
                self.assertTrue(nav.goal_finished.is_set())
                self.assertGreaterEqual(replay.stop_count, 2)
                self.assertTrue(all(v.x <= .055 and v.y == 0 for v in replay.motion_commands))
                if startup:
                    self.assertEqual(outcome.status, GoalStatus.STATUS_ABORTED)
                    self.assertFalse(outcome.result.success)
                    self.assertTrue(receipt["stop_confirmed"], receipt)
                    event = drive.last_protective_stop
                    self.assertIn(event["reason"], ("unverified_spike", "overspeed"))
                    self.assertGreaterEqual(max(map(abs, event["wheels"]["speed"])), .070)
                elif freeze:
                    self.assertEqual(outcome.status, GoalStatus.STATUS_ABORTED)
                    self.assertFalse(outcome.result.success)
                    self.assertFalse(receipt["stop_confirmed"])
                    self.assertEqual(replay.stationary_after_stop, 1)
                    self.assertTrue(task.fault)
                else:
                    expected = GoalStatus.STATUS_CANCELED if cancel else GoalStatus.STATUS_SUCCEEDED
                    self.assertEqual(outcome.status, expected, receipt)
                    self.assertEqual(outcome.result.success, not cancel)
                    self.assertTrue(receipt["stop_confirmed"], receipt)
                    evidence = task.last_stop_evidence
                    self.assertGreaterEqual(len(evidence["wheel_samples"]), 3)
                    self.assertGreaterEqual(evidence["stable_duration_s"], .15)
                    self.assertGreaterEqual(replay.stationary_after_stop, 3)
                    if not cancel:
                        self.assertLessEqual(receipt["position_error_m"], .20)
                        self.assertLessEqual(receipt["yaw_error_rad"], .15)
            finally:
                executor.shutdown(timeout_sec=10)
                spin.join(10)
                drive.close()
                for node in (client_node, nav, drive, task):
                    node.destroy_node()

    def test_recorded_launch_above_limit_stops(self):
        self.exercise(startup=True)

    def test_arrive_and_confirm_independent_stop(self):
        self.exercise()

    def test_cancel_and_confirm_independent_stop(self):
        self.exercise(cancel=True)

    def test_duplicate_wheel_stamps_cannot_confirm_stop(self):
        self.exercise(freeze=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", required=True, type=Path)
    args = parser.parse_args()
    with args.capture.open(encoding="utf-8") as capture:
        NavigationTests.records = tuple(json.loads(line) for line in capture)
    rclpy.init(args=[])
    try:
        suite = unittest.defaultTestLoader.loadTestsFromTestCase(NavigationTests)
        return 0 if unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful() else 1
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
