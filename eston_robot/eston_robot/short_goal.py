"""Submit one relative target through the existing Navigate action."""
import argparse
import json
import math
from pathlib import Path
import time
import uuid

from action_msgs.msg import GoalStatus
from classroom_interfaces.action import Navigate
from rcl_interfaces.srv import SetParametersAtomically
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String


class ShortGoal(Node):
    def __init__(self):
        super().__init__("eston_short_goal")
        self.state = {}
        self.last_status = 0.
        self.pending = None
        self.goal_handle = None
        self.result = None
        self.create_subscription(String, "/classroom/navigation/status", self.update, 10)
        self.registration = self.create_client(
            SetParametersAtomically, "/classroom/navigation_task_server/set_parameters_atomically")
        self.action = ActionClient(self, Navigate, "/classroom/navigation/navigate")

    def update(self, msg):
        self.state = json.loads(msg.data)
        self.last_status = time.monotonic()

    def wait(self, condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if condition():
                return
            rclpy.spin_once(self, timeout_sec=.1)
        raise TimeoutError("timed out waiting for task service")

    def ready(self):
        return (time.monotonic() - self.last_status < .5
                and self.state.get("enabled") is True and self.state.get("active") is False
                and self.state.get("ready_reason") is None and self.state.get("pose_fresh") is True
                and self.registration.service_is_ready() and self.action.server_is_ready())

    def submit(self, x, y=0., *, timeout=50.):
        if not .05 <= math.hypot(x, y) <= 15.:
            raise ValueError("target displacement must be 0.05–15 m")
        self.wait(self.ready, 15.)
        token = uuid.uuid4().hex
        value = dict(task_id=token, frame="map", units="m", offset=[x, y],
                     map_sha256=self.state["map_sha256"])
        msg = Parameter("coordinate_request", value=json.dumps(value)).to_parameter_msg()
        request = self.registration.call_async(SetParametersAtomically.Request(parameters=[msg]))
        self.wait(request.done, 4.)
        if not request.result().result.successful:
            raise RuntimeError(request.result().result.reason)
        self.wait(lambda: self.state.get("coordinate_registration", {}).get("task_id") == token, 4.)
        target = self.state["coordinate_registration"]
        self.pending = self.action.send_goal_async(Navigate.Goal(task_id=token, target_location=target["name"]))
        self.wait(self.pending.done, 5.)
        self.goal_handle = self.pending.result()
        if not self.goal_handle.accepted:
            raise RuntimeError("navigation goal rejected")
        self.result = self.goal_handle.get_result_async()
        self.wait(self.result.done, timeout)
        self.wait(lambda: (self.state.get("result") or {}).get("task_id") == token, 3.)
        receipt = self.state["result"]
        if self.result.result().status == GoalStatus.STATUS_SUCCEEDED and not receipt["stop_confirmed"]:
            raise RuntimeError("task result has no independent stop evidence")
        return receipt

    def cancel(self):
        if self.pending is None:
            return
        self.wait(self.pending.done, 5.)
        handle = self.goal_handle or self.pending.result()
        if not handle.accepted or (self.result is not None and self.result.done()):
            return
        cancel = handle.cancel_goal_async()
        self.wait(cancel.done, 4.)
        result = self.result or handle.get_result_async()
        self.wait(result.done, 8.)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    target = parser.add_mutually_exclusive_group()
    target.add_argument("--distance", type=float, help="straight-ahead short test, default 0.40 m")
    target.add_argument("--x", type=float, help="forward offset in metres")
    parser.add_argument("--y", type=float, help="left offset in metres, requires --x")
    parser.add_argument("--timeout", type=float, default=50., help="client deadline in seconds")
    parser.add_argument("--receipt", type=Path)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()
    if args.x is None:
        if args.y is not None:
            parser.error("--y requires --x")
        x, y = (args.distance if args.distance is not None else .40), 0.
        if not .30 <= x <= .50:
            parser.error("use a 0.30–0.50 m straight-ahead target")
    else:
        x, y = args.x, args.y if args.y is not None else 0.
        if not .05 <= math.hypot(x, y) <= 15.:
            parser.error("target displacement must be 0.05–15 m")
    if not 5. <= args.timeout <= 3600.:
        parser.error("timeout must be 5–3600 seconds")
    if not args.execute:
        print(f"Preview: x={x:.2f} m forward, y={y:.2f} m left. No goal submitted.")
        return 0
    if args.receipt and (args.receipt.exists() or not args.receipt.parent.is_dir()):
        parser.error("receipt needs an existing parent and a new filename")
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = ShortGoal()
    try:
        receipt = node.submit(x, y, timeout=args.timeout)
        text = json.dumps(receipt, ensure_ascii=False, indent=2, allow_nan=False)
        if args.receipt:
            args.receipt.write_text(text + "\n", encoding="utf-8")
        print(text)
        return 0 if receipt["success"] else 1
    except (KeyboardInterrupt, TimeoutError):
        node.cancel()
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
