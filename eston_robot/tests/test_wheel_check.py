import unittest
from unittest.mock import Mock

from eston_robot.base import STOP, Velocity
from eston_robot.keyboard_teleop import Intent, Teleop
from eston_robot.src_drive import DriveSample
from eston_robot.wheel_check import WheelCheck
from test_keyboard_teleop import status


class WheelTests(unittest.TestCase):
    def setUp(self):
        self.guard = WheelCheck()
        self.tick = 0
        self.distance = 0.

    def data(self, speed=.035, left=None, actual=None, *, obstacle=None):
        self.tick += 1
        self.distance += (speed if actual is None else actual)*.05
        left = speed if left is None else left
        raw = status(self.tick*50_000_000, velocity=Velocity(x=(left+speed)/2), obstacle=obstacle)
        raw["is_stop"] = speed == 0
        for m,v in zip(raw["motor_info"], (left,speed)):
            m.update(speed=v, position=self.distance, stop=speed == 0)
        return raw

    def sample(self, **args):
        raw = self.data(**args)
        return self.guard.update(raw, DriveSample.parse(raw, self.tick*.05))

    def warm(self, speed=.035):
        for _ in range(7):
            self.assertFalse(self.sample(speed=speed).unsafe)

    def test_normal_then_isolated(self):
        self.warm()
        self.assertTrue(self.sample(left=.155).hold)
        self.assertEqual(self.sample().verdict, "isolated_spike")
        self.assertTrue(self.sample(left=.155).unsafe)

    def test_stationary_spike_not_stop_evidence(self):
        self.warm(0.)
        self.assertTrue(self.sample(speed=0., left=-.979).hold)
        self.assertEqual(self.sample(speed=0.).verdict, "isolated_spike")

    def test_repeated_abnormal_and_timeout(self):
        self.warm()
        self.assertTrue(self.sample(left=.155).hold)
        self.assertTrue(self.guard.expired(self.tick*.05+.151))
        self.assertTrue(self.sample(left=.155).unsafe)

    def test_real_motion_and_overspeed(self):
        self.warm()
        self.assertEqual(self.sample(speed=.12).verdict, "overspeed")
        self.assertEqual(self.sample(speed=0., actual=.02).verdict, "encoder_motion")

    def test_missing_encoder_and_clock_rollback(self):
        self.warm()
        raw = self.data(left=.155)
        del raw["motor_info"][0]["position"]
        self.assertTrue(self.guard.update(raw, DriveSample.parse(raw, self.tick*.05)).unsafe)
        self.tick -= 3
        self.assertEqual(self.sample().verdict, "clock_regression")

    def drive(self, **kw):
        raw = self.data(**kw)
        t = self.tick*.05
        self.remote.ingest(raw, t)
        self.remote.tick(Intent(True, "w", t), t)

    def moving(self):
        self.remote = Teleop(Mock(), execute=True)
        for _ in range(6):
            self.drive(speed=0.)
        for _ in range(8):
            self.drive()
        self.remote.transport.stop.assert_called_once()
        self.remote.transport.send.assert_called_with(Velocity(x=.035))

    def test_hold_outputs_zero_then_fresh_command(self):
        self.moving()
        self.drive(left=.155)
        self.remote.transport.send.assert_called_with(STOP)
        self.assertFalse(self.remote.base.stop_confirmed(self.tick*.05))
        self.drive()
        self.remote.transport.stop.assert_called_once()
        self.remote.transport.send.assert_called_with(Velocity(x=.035))

    def test_second_spike_disarms(self):
        self.moving()
        self.drive(left=.155)
        self.drive(left=.155)
        self.assertEqual(self.remote.transport.stop.call_count, 2)
        self.assertFalse(self.remote.base.enabled)

    def test_motor_stamps_frozen_while_new_scans_arrive(self):
        self.moving()
        stamp = self.tick*50_000_000
        for _ in range(6):
            raw = self.data()
            for m in raw["motor_info"]:
                m["header"]["data_nsec"] = stamp
            t = self.tick*.05
            self.remote.ingest(raw, t)
            self.remote.tick(Intent(True, "w", t), t)
        self.assertFalse(self.remote.base.enabled)
        self.assertEqual(self.remote.last_stop, "双轮反馈未更新")
        self.assertEqual(self.remote.transport.stop.call_count, 2)

    def test_emergency_during_hold_takes_priority(self):
        self.moving()
        self.drive(left=.155)
        raw = self.data()
        raw["emergency"] = True
        t = self.tick*.05
        self.remote.ingest(raw, t)
        self.remote.tick(Intent(True, "w", t), t)
        self.assertEqual(self.remote.last_stop, "底盘急停")
        self.assertFalse(self.remote.base.enabled)
        self.assertEqual(self.remote.transport.stop.call_count, 2)

    def test_release_during_hold_cannot_resume(self):
        self.moving()
        self.drive(left=.155)
        t = self.tick*.05
        self.remote.tick(Intent(True, "", t), t)
        self.assertFalse(self.remote.base.enabled)
        self.assertEqual(self.remote.transport.stop.call_count, 2)
        self.assertFalse(self.remote.base.stop_confirmed(t))

    def test_obstacle_overrides_spike(self):
        self.moving()
        self.drive(left=.155, obstacle="laser")
        self.assertEqual(self.remote.transport.stop.call_count, 2)
        self.assertFalse(self.remote.base.enabled)
