"""Real-time /clock publisher for isolated offline ROS tests on WSL."""
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock


def main():
    rclpy.init(args=[])
    node = Node("eston_test_clock")
    pub = node.create_publisher(Clock, "/clock", 1)
    node.create_timer(.005, lambda: pub.publish(Clock(clock=Time(
        nanoseconds=time.monotonic_ns()).to_msg())))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
