import unittest
import numpy as np

from eston_robot.box_monitor import LAYERS, Monitor, crop, scene_changed


class ChargeTests(unittest.TestCase):
    def test_charging_never_grants_motion(self):
        from test_src_drive import response
        from eston_robot.src_drive import DriveSample, SrcDrive
        from eston_robot.box_monitor import capture_allowed
        from eston_robot.base import BaseController
        raw = dict(response(), charging=True, manual_charge=True)
        fb = DriveSample.parse(raw, 1.).feedback
        self.assertFalse(fb.ready)
        self.assertFalse(capture_allowed(raw, fb))
        self.assertTrue(capture_allowed(raw, fb, manual_charge=True))
        self.assertIsNone(SrcDrive("127.0.0.1", motion=False).control)
        base = BaseController(linear_limit=.035, lateral_limit=0., angular_limit=.1)
        base.update_feedback(fb, 1.)
        self.assertFalse(base.enable(1.))

    def test_charge_requires_static_healthy_feedback(self):
        from test_src_drive import response
        from eston_robot.src_drive import DriveSample
        from eston_robot.box_monitor import capture_allowed
        for change in (dict(charging=False),dict(manual_charge=False),dict(is_stop=False),
                       dict(blocked=True),dict(manualBlock=False),dict(current_lock=dict(locked=True)),
                       dict(vx=.02),dict(task_id="active"),dict(emergency=True),dict(errors=[1])):
            raw = dict(response(), charging=True, manual_charge=True)
            raw.update(change)
            with self.subTest(change=change):
                self.assertFalse(capture_allowed(raw,DriveSample.parse(raw,1.).feedback,
                                                 manual_charge=True))
        raw = dict(response(.03),charging=True,manual_charge=True)
        self.assertFalse(capture_allowed(raw,DriveSample.parse(raw,1.).feedback,manual_charge=True))


    def test_simultaneous_charge_spike_aborts_even_with_stop_flags(self):
        from test_src_drive import response
        from eston_robot.src_drive import DriveSample
        from eston_robot.box_monitor import ChargeObservation
        from eston_robot.wheel_check import WheelCheck
        observer, wheels = ChargeObservation(), WheelCheck()
        for tick in range(1, 9):
            raw = dict(response(), charging=True, manual_charge=True)
            for motor in raw["motor_info"]:
                motor["position"] = 0.
                motor["header"]["data_nsec"] = tick * 100_000_000
            if tick == 8:
                raw["motor_info"][0]["speed"] = .209110975
                raw["motor_info"][1]["speed"] = .206603393
                raw["vx"] = .2079
            sample = DriveSample.parse(raw, tick/10)
            checked = wheels.update(raw, sample)
            if tick == 8:
                self.assertEqual(checked.verdict, "overspeed")
                with self.assertRaises(RuntimeError):
                    observer.accept(raw, sample, checked)
            else:
                self.assertTrue(observer.accept(raw, sample, checked))

    def test_parked_observation_rechecks_without_publishing_spikes(self):
        from test_src_drive import response
        from eston_robot.src_drive import DriveSample
        from eston_robot.box_monitor import ChargeObservation
        from eston_robot.wheel_check import WheelCheck

        def frame(t, speed=0., displacement=0., **flags):
            raw = dict(response(), charging=True, manual_charge=True)
            raw.update(flags)
            for motor in raw["motor_info"]:
                motor["position"] = displacement
                motor["header"]["data_nsec"] = round(t*1e9)
            raw["motor_info"][0]["speed"] = speed
            raw["vx"] = speed/2
            sample = DriveSample.parse(raw,t)
            return observer.accept(raw,sample,wheels.update(raw,sample))

        for end in ("quiet", "repeat", "late", "movement", "fault", "unplug", "stop"):
            with self.subTest(end=end):
                observer, wheels = ChargeObservation(), WheelCheck()
                for i in range(1,8):
                    self.assertTrue(frame(i/10))
                self.assertFalse(frame(.8,.432))
                if end == "quiet":
                    self.assertTrue(frame(.9))
                    self.assertIsNone(observer.pending)
                    continue
                with self.assertRaises(RuntimeError):
                    frame(1. if end == "late" else .9,
                          speed=.006 if end == "repeat" else 0.,
                          displacement=.001 if end == "movement" else 0.,
                          emergency=end == "fault", charging=end != "unplug",
                          is_stop=end != "stop")


class MonitorTests(unittest.TestCase):
    def setUp(self):
        self.m = Monitor()
        self.empty = np.zeros((80, 80), dtype=np.int8)
        self.box = self.empty.copy()
        self.box[self.m.roi] = 100

    def baseline(self):
        for i in range(10):
            self.m.scan(i, 0)
            for k in LAYERS:
                self.m.grid(k, i+1, i+1, self.empty)
        self.assertIsNotNone(self.m.baseline)

    def test_crop_aligns_expanded_grids(self):
        padded = np.pad(self.box, ((2, 3), (5, 1)), constant_values=-1)
        np.testing.assert_array_equal(crop(padded, (-2.25, -2.10), .05), self.box)
        self.assertEqual(int(self.m.roi.sum()), 36)

    def test_preexisting_box_cannot_arm(self):
        for i in range(20):
            self.m.scan(i, 0)
            for k in LAYERS:
                self.m.grid(k, i+1, i+1, self.box)
        self.assertIsNone(self.m.baseline)

    def test_two_independent_receipt_times_during_echo_confirmation(self):
        self.baseline()
        self.m.scan(100, 8)
        self.m.grid("live", 101, 11, self.box)
        self.m.scan(102, 8)
        self.m.scan(103, 8)
        self.m.grid("slam", 104, 11, self.box)
        for k in LAYERS:
            self.m.grid(k, 109, 12, self.box)
        report = self.m.report(115)
        self.assertEqual(report["echo_ns"], 100)
        self.assertEqual(report["maps"]["live"]["first_ns"], 101)
        self.assertEqual(report["maps"]["slam"]["first_ns"], 104)
        self.assertEqual(report["maps"]["slam"]["new_occupied"], 36)

    def test_transient_and_repeated_map_not_confirmation(self):
        self.baseline()
        self.m.scan(20, 5)
        self.m.grid("live", 21, 11, self.box)
        self.m.scan(22, 0)
        for i in range(3):
            self.m.scan(30+i, 4)
        self.m.grid("live", 40, 12, self.box)
        self.m.grid("live", 42, 12, self.box)
        self.m.grid("live", 43, 13, self.empty)
        maps = self.m.report(50)["maps"]
        self.assertEqual(maps["live"]["state"], "not_observed")
        self.assertIsNone(maps["live"]["delay_ms"])
        self.assertEqual(maps["slam"]["state"], "no_fresh_map")
        with self.assertRaises(ValueError):
            self.m.grid("live", 51, 11, self.box)

    def test_scattered_noise_does_not_release_idle_filter(self):
        reference = np.ones(12)
        current = reference.copy()
        current[::3] = .5
        self.assertFalse(scene_changed(reference, current))
        current[-2:] = .4
        self.assertTrue(scene_changed(reference, current))

    def test_prior_occupancy_is_not_echo_response(self):
        self.baseline()
        self.m.grid("live", 80, 11, self.box)
        for i in range(3):
            self.m.scan(100+i, 6)
        for i in range(2):
            self.m.grid("live", 110+i, 12+i, self.box)
        result = self.m.report(120)["maps"]["live"]
        self.assertEqual(result["pre_echo_occupied"], 36)
        self.assertIsNone(result["delay_ms"])

    def test_two_updates_can_arrive_before_third_scan(self):
        self.baseline()
        self.m.scan(100, 5)
        self.m.grid("slam", 101, 11, self.box)
        self.m.scan(102, 4)
        self.m.grid("slam", 103, 12, self.box)
        self.m.scan(104, 5)
        result = self.m.report(105)
        self.assertEqual(result["maps"]["slam"]["first_ns"], 101)
        self.assertEqual(result["echo_frames"], 3)

    def test_can_wait_past_old_session_timeout(self):
        self.baseline()
        for i in range(3):
            self.m.scan(600_000_000_000+i, 6)
        self.assertEqual(self.m.echo, 600_000_000_000)
