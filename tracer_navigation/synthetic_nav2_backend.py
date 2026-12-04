"""Offline test fixture only: namespaced fake sensors/Nav2, no CAN or velocity publisher."""
import argparse
import os
import re


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--prefix',required=True);parser.add_argument('--frame',required=True)
    args=parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='43' or not re.fullmatch('/fake_[0-9a-f]+',args.prefix):
        raise SystemExit('Synthetic backend requires domain 43 and a unique /fake_<hex> namespace')
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from test_persistent_task2 import FakeBackend
    rclpy.init();node=FakeBackend(args.prefix,args.frame);executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
    try:executor.spin()
    except KeyboardInterrupt:pass
    finally:
        node.closed=True;executor.shutdown(timeout_sec=3.);node.server.destroy();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
