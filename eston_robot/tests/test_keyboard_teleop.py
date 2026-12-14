import math
import unittest
from unittest.mock import Mock

from eston_robot.base import Velocity
from eston_robot.keyboard_teleop import Intent, Teleop, stop_zone_hit
from test_src_drive import response


def status(stamp, *, scan_stamp=None, obstacle=None, velocity=Velocity()):
    raw = response()
    raw.update(vx=velocity.x, vy=velocity.y, w=velocity.yaw)
    for motor in raw["motor_info"]:
        motor["header"]["data_nsec"] = stamp
    raw["lasers"] = []
    for name, heading in (("laser", 0.), ("laser1", 180.)):
        beams = [dict(valid=True, angle=angle, dist=2.) for angle in range(-4, 5)]
        if obstacle == name:
            beams[4]["dist"] = .5
        raw["lasers"].append({
            "device_info": {"device_name": name},
            "install_info": {"x": 0., "y": 0., "z": 0., "yaw": heading, "upside": False},
            "header": {"data_nsec": stamp if scan_stamp is None else scan_stamp},
            "beams": beams,
        })
    return raw


class KeyboardTeleopTests(unittest.TestCase):
    def setUp(self):
        self.transport = Mock()
        self.teleop = Teleop(self.transport, execute=True)
        self.timestamp = 0

    def tick(self, now, key="", *, enabled=True, input_at=None, **sample):
        self.timestamp += 1
        self.teleop.ingest(status(self.timestamp, **sample), now)
        self.teleop.tick(Intent(enabled, key, now if input_at is None else input_at), now)

    def arm(self, key="w"):
        for now in (1., 1.07, 1.14, 1.23):
            self.tick(now, key)
        self.transport.send.assert_called_once()

    def test_initial_and_released_stop_require_fresh_wheel_feedback(self):
        self.tick(.95, enabled=False)
        self.transport.stop.assert_not_called()
        self.arm()
        self.tick(1.27)
        self.transport.send.assert_called_once_with(Velocity(x=.035))
        self.assertEqual(self.transport.stop.call_count, 2)
        self.assertFalse(self.teleop.base.stop_confirmed(1.27))
        for now in (1.33, 1.40, 1.49):
            self.tick(now)
        self.assertTrue(self.teleop.base.stop_confirmed(1.49))

    def test_start_is_ready_before_first_key_and_long_press_keeps_running(self):
        for now in (1., 1.07, 1.14, 1.23):
            self.tick(now)
        self.transport.stop.assert_called_once()
        self.transport.send.assert_not_called()
        self.tick(1.24, "w")
        self.transport.send.assert_called_once_with(Velocity(x=.035))
        for step in range(1, 76):
            self.tick(1.24 + step * .04, "w", obstacle="laser1",
                      velocity=Velocity(x=.035, yaw=.004))
        self.assertEqual(self.transport.send.call_count, 76)
        self.transport.stop.assert_called_once()

    def test_released_key_stops_without_waiting_for_another_sensor_poll(self):
        self.arm()
        self.teleop.tick(Intent(True, "", 1.25), 1.25)
        self.assertEqual(self.transport.stop.call_count, 2)
        self.transport.send.assert_called_once()

    def test_temporary_missing_feedback_keeps_motion_until_freshness_limit(self):
        self.arm()
        self.teleop.tick(Intent(True, "w", 1.33), 1.33)
        self.assertEqual(self.transport.send.call_count, 2)
        self.teleop.tick(Intent(True, "w", 1.49), 1.49)
        self.assertEqual(self.transport.stop.call_count, 2)

    def test_turn_command_waits_for_stop_when_switching_direction(self):
        self.arm()
        self.tick(1.27, "a")
        self.assertEqual(self.transport.stop.call_count, 2)
        self.transport.send.assert_called_once()
        for now in (1.33, 1.40, 1.49):
            self.tick(now, "a")
        self.transport.send.assert_called_with(Velocity(yaw=.10))

    def test_watchdog_recovers_with_fresh_held_input_after_stop(self):
        self.arm()
        self.tick(1.42, "w", input_at=1.22)
        self.assertEqual(self.transport.stop.call_count, 2)
        self.tick(1.47, "w", input_at=1.22)
        self.tick(1.54, "w", input_at=1.22)
        self.transport.send.assert_called_once()
        self.tick(1.62, "w")
        self.assertEqual(self.transport.send.call_count, 2)

    def test_rear_obstacle_stops_reverse_until_clear_with_same_key_held(self):
        self.arm("s")
        self.tick(1.27, "s", obstacle="laser1")
        self.assertEqual(self.transport.stop.call_count, 2)
        self.transport.send.assert_called_once_with(Velocity(x=-.035))
        for now in (1.32, 1.40, 1.51):
            self.tick(now, "s", obstacle="laser1")
        self.transport.send.assert_called_once()
        self.tick(1.56, "s")
        self.assertEqual(self.transport.send.call_count, 2)
        self.transport.send.assert_called_with(Velocity(x=-.035))

    def test_same_scan_repeated_past_timeout_cannot_keep_moving(self):
        self.arm()
        last_scan = self.timestamp
        for now in (1.31, 1.38, 1.46):
            self.tick(now, "w", scan_stamp=last_scan)
        self.tick(1.51, "w", scan_stamp=last_scan)
        self.assertEqual(self.transport.stop.call_count, 2)
        self.assertEqual(self.transport.send.call_count, 4)

    def test_read_only_mode_never_writes(self):
        self.teleop.execute = False
        for now in (1., 1.1, 1.2, 1.3):
            self.tick(now, "w")
        self.transport.send.assert_not_called()
        self.transport.stop.assert_not_called()

    def test_turning_checks_side_and_linear_checks_intended_direction(self):
        pt = [(-.51, .15)]
        self.assertFalse(stop_zone_hit(pt, Velocity(x=.035)))
        self.assertTrue(stop_zone_hit(pt, Velocity(x=-.035)))
        self.assertTrue(stop_zone_hit([(0., .55)], Velocity(yaw=.10)))
        self.assertFalse(stop_zone_hit([(0., math.nextafter(.60, 1.))], Velocity(yaw=.10)))
