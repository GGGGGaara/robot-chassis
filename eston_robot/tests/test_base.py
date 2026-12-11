import unittest

from eston_robot.base import BaseController, Feedback, STOP, Velocity, simulate


class BaseTests(unittest.TestCase):
    def setUp(self):
        self.base = BaseController(linear_limit=.10, lateral_limit=0., angular_limit=.20)

    def sample(self, stamp, velocity=STOP, *, estop=False, fault=False):
        return self.base.update_feedback(Feedback(stamp, velocity, True, estop, fault), stamp)

    def test_command_timeout_requires_new_feedback_and_reenable(self):
        self.assertFalse(self.base.enable(0.))
        self.sample(0.)
        self.assertTrue(self.base.enable(0.))
        self.assertTrue(self.base.set_command(Velocity(.2, yaw=.5), .01))
        self.assertEqual(self.base.output(.02), Velocity(.10, yaw=.20))
        self.sample(.22, Velocity(.05))
        self.assertEqual(self.base.output(.22), STOP)
        self.assertFalse(self.base.set_command(Velocity(.05), .23))
        for stamp in (.25, .32, .41):
            self.sample(stamp)
        self.assertTrue(self.base.stop_confirmed(.41))
        self.assertTrue(self.base.enable(.41))
        self.assertEqual(self.base.output(.41), STOP)

    def test_fault_and_estop_stop_immediately(self):
        for flags in ({"estop": True}, {"fault": True}):
            with self.subTest(flags=flags):
                self.setUp()
                self.sample(0.)
                self.base.enable(0.)
                self.base.set_command(Velocity(.05), .01)
                self.sample(.05, **flags)
                self.assertEqual(self.base.output(.05), STOP)
                self.assertFalse(self.base.enable(.05))

    def test_stale_and_duplicate_samples_cannot_confirm_stop(self):
        self.sample(0.)
        self.base.enable(0.)
        self.assertEqual(self.base.output(.3), STOP)
        self.sample(.31)
        self.assertFalse(self.sample(.31))
        self.assertFalse(self.base.stop_confirmed(.48))
        self.sample(.60)
        self.assertFalse(self.base.stop_confirmed(.61))

    def test_odom_uses_measured_velocity_and_skips_feedback_gap(self):
        self.sample(0., Velocity(.10))
        self.sample(.10)
        self.assertAlmostEqual(self.base.pose[0], .01)
        self.sample(1., Velocity(.10))
        self.assertAlmostEqual(self.base.pose[0], .01)

    def test_lateral_axis_requires_an_enabled_capability(self):
        self.sample(0.)
        self.base.enable(0.)
        self.assertFalse(self.base.set_command(Velocity(y=.02), .02))
        self.assertEqual(self.base.output(.02), STOP)

    def test_simulation_confirms_stop(self):
        report = simulate()
        self.assertTrue(report["stop_confirmed"])
        self.assertGreater(report["odom_xy_yaw"][0], 0.)
