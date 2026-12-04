"""ROS domain 43 only: slow file validation must preserve sensing and stop priority."""
import os
import time
import unittest
from unittest.mock import patch

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import SetBool
from velocity_gate import Gate


class ArmValidation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if os.environ.get('ROS_DOMAIN_ID') != '43':
            raise unittest.SkipTest('Requires isolated ROS domain 43')
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        if rclpy.ok():
            rclpy.shutdown()

    def setUp(self):
        self.gate = Gate()  # Output stays /nav_cmd_preview throughout the test.
        self.gate.drive = True
        self.gate.live_enabled = False
        self.gate.core.config['mount']['verified'] = True
        self.refresh_cloud = True
        self.sensor_ticks = 0
        self.gate.create_timer(.02, self.sensor)
        self.client_node = Node('arm_validation_client')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.gate)
        self.executor.add_node(self.client_node)
        self.arm = self.client_node.create_client(SetBool, '/navigation/arm')
        self.estop = self.client_node.create_client(SetBool, '/navigation/estop')
        self.assertTrue(self.arm.wait_for_service(timeout_sec=2))
        self.spin(.15)

    def tearDown(self):
        self.gate.core.armed = False
        self.executor.shutdown()
        self.gate.destroy_node()
        self.client_node.destroy_node()

    def sensor(self):
        self.sensor_ticks += 1
        now = time.monotonic()
        for key in ('pose', 'cloud', 'feedback'):
            self.gate.health(key, True)
        self.gate.ages['command'] = now
        if self.refresh_cloud:
            self.gate.actual_cloud_time = now

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=.01)

    def result(self, future, seconds=3):
        self.executor.spin_until_future_complete(future, timeout_sec=seconds)
        self.assertTrue(future.done())
        return future.result()

    @staticmethod
    def validate(_):
        time.sleep(.8)
        return None

    def test_sensors_and_zero_output_continue_during_slow_validation(self):
        before = self.sensor_ticks
        with patch('velocity_gate.acceptance_error', side_effect=self.validate):
            response = self.result(self.arm.call_async(SetBool.Request(data=True)))
        self.assertTrue(response.success, response.message)
        self.assertGreater(self.sensor_ticks - before, 20)
        self.assertGreater(self.gate.counter, 20)
        self.assertLess(time.monotonic() - self.gate.actual_cloud_time, .25)
        self.assertEqual(self.gate.core.last, (0., 0.))
        self.assertEqual(self.client_node.count_publishers('/tracer/cmd_vel'), 0)

    def test_disarm_cancels_pending_arm_without_waiting_for_disk(self):
        with patch('velocity_gate.acceptance_error', side_effect=self.validate):
            pending = self.arm.call_async(SetBool.Request(data=True))
            self.spin(.2)
            self.assertTrue(self.gate.validation_pending)
            response = self.result(self.arm.call_async(SetBool.Request(data=False)), .3)
            self.assertTrue(response.success)
            self.assertFalse(pending.done())
            self.assertFalse(self.result(pending).success)
        self.assertFalse(self.gate.core.armed)

    def test_estop_cancels_pending_arm(self):
        with patch('velocity_gate.acceptance_error', side_effect=self.validate):
            pending = self.arm.call_async(SetBool.Request(data=True))
            self.spin(.2)
            self.assertTrue(self.gate.validation_pending)
            self.assertTrue(self.result(self.estop.call_async(SetBool.Request(data=True)), .3).success)
            self.assertFalse(self.result(pending).success)
        self.assertTrue(self.gate.core.estop)
        self.assertFalse(self.gate.core.armed)

    def test_real_sensor_loss_still_refuses_arm(self):
        self.refresh_cloud = False
        with patch('velocity_gate.acceptance_error', side_effect=self.validate):
            response = self.result(self.arm.call_async(SetBool.Request(data=True)))
        self.assertFalse(response.success)
        self.assertEqual(response.message, 'Actual pointcloud stale')
        self.assertFalse(self.gate.core.armed)


if __name__ == '__main__':
    unittest.main()
