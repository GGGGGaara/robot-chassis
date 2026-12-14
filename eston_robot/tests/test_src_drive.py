import json
import unittest
from unittest.mock import Mock, patch

from eston_robot.base import BaseController, STOP, Velocity
from eston_robot.robokit import HEADER
from eston_robot.src_drive import Channel, DriveSample, SrcDrive


def response(speed=0., *, locked=False):
    motors = [
        dict(motor_name=side + "Motor", speed=speed, stop=speed == 0.,
             err=False, emc=False, header={"data_nsec": str(stamp)})
        for side, stamp in (("Left", 100), ("Right", 102))
    ]
    return dict(ret_code=0, vx=0., vy=0., w=0., is_stop=True,
                motor_info=motors, current_lock={"locked": locked}, task_id="",
                manualBlock=True, blocked=False, charging=False,
                emergency=False, driver_emc=False, soft_emc=False, errors=[], fatals=[])


class DriveFeedbackTests(unittest.TestCase):
    def test_locked_or_faulted_src_does_not_arm(self):
        for status in (response(locked=True), {**response(), "emergency": True}):
            base = BaseController(linear_limit=.055, lateral_limit=0., angular_limit=.17)
            base.update_feedback(DriveSample.parse(status, 1.).feedback, 1.)
            self.assertFalse(base.enable(1.))

    def test_body_zero_with_turning_wheels_cannot_confirm_stop(self):
        base = BaseController(linear_limit=.055, lateral_limit=0., angular_limit=.17)
        base.stop(1.)
        for stamp in (1.05, 1.15, 1.25):
            sample = DriveSample.parse(response(.02), stamp)
            self.assertEqual(sample.feedback.velocity, STOP)
            base.update_feedback(sample.feedback, stamp)
        self.assertFalse(base.stop_confirmed(1.25))
        for stamp in (1.35, 1.45, 1.55):
            base.update_feedback(DriveSample.parse(response(), stamp).feedback, stamp)
        self.assertTrue(base.stop_confirmed(1.55))

    def test_missing_motor_stamp_rejected(self):
        status = response()
        del status["motor_info"][0]["header"]["data_nsec"]
        with self.assertRaises(KeyError):
            DriveSample.parse(status, 1.)

    def test_src_motion_has_explicit_permission_and_no_lateral_axis(self):
        preview = SrcDrive("127.0.0.1")
        with self.assertRaises(RuntimeError):
            preview.send(Velocity(x=.04))
        driver = SrcDrive("127.0.0.1", motion=True)
        driver.control.request = Mock()
        driver.send(Velocity(x=.04, yaw=.1))
        driver.control.request.assert_called_once_with(2010, {"vx": .04, "vy": 0., "w": .1})
        driver.stop()
        driver.control.request.assert_called_with(2000)
        with self.assertRaises(ValueError):
            driver.send(Velocity(y=.01))

    def test_channel_matches_sequence_and_disconnects_on_invalid_reply(self):
        body = json.dumps({"ret_code": 0}).encode()
        good = HEADER.pack(0x5A, 1, 1, len(body), 12000, bytes(6))
        wrong = HEADER.pack(0x5A, 1, 999, len(body), 12000, bytes(6))
        connection = Mock()
        connection.recv.side_effect = [good[:4], good[4:], body, wrong]
        driver = Channel("127.0.0.1", 19205, None)
        with patch("eston_robot.src_drive.socket.create_connection", return_value=connection):
            self.assertEqual(driver.request(2000), {"ret_code": 0})
            connection.sendall.assert_called_once_with(HEADER.pack(0x5A, 1, 1, 0, 2000, bytes(6)))
            with self.assertRaisesRegex(ValueError, "response header"):
                driver.request(2000)
            connection.close.assert_called_once()
            self.assertIsNone(driver.socket)
