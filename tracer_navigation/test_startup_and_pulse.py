import copy
import importlib.util
import unittest
from unittest.mock import patch
from common import settings,acceptance_error,CommandGate,ROOT
from pulse_metrics import summarize,integral


class StartupTests(unittest.TestCase):
    def setUp(self):
        self.config=settings();self.config['startup']={'mode':'automatic'}
        self.config['mount']['verified']=False

    def test_automatic_does_not_require_old_receipt_or_hashes(self):
        with patch('common.driver_fingerprint',side_effect=AssertionError('not a startup requirement')):
            self.assertIsNone(acceptance_error(self.config))

    def test_controller_tolerance_is_inside_team_arrival_envelope(self):
        import yaml
        checker=yaml.safe_load((ROOT/'generated/nav2.yaml').read_text())['controller_server']['ros__parameters']['general_goal_checker']
        self.assertLess(checker['xy_goal_tolerance'],.20)
        self.assertLess(checker['yaw_goal_tolerance'],.15)

    def test_automatic_still_rejects_invalid_geometry(self):
        for value in (None,0.,float('nan')):
            c=copy.deepcopy(self.config);c['robot']['height_m']=value
            self.assertIsNotNone(acceptance_error(c))
        c=copy.deepcopy(self.config);c['mount']['pitch_deg']=float('inf')
        self.assertIsNotNone(acceptance_error(c))

    def test_unknown_policy_cannot_bypass_checks(self):
        self.config['startup']['mode']='typo'
        self.assertEqual(acceptance_error(self.config),'invalid_startup_mode')

    def test_launch_description_allows_automatic_but_rejects_unaccepted_strict(self):
        spec=importlib.util.spec_from_file_location('navigation_launch_test',ROOT/'navigation.launch.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        # Construct launch actions only; never execute them or start a driver.
        with patch.object(module,'settings',return_value=self.config), patch.object(module,'LaunchConfiguration') as argument:
            argument.return_value.perform.side_effect=['true','false']
            self.assertTrue(module.start(None))
            self.config['startup']['mode']='commissioning'
            argument.return_value.perform.side_effect=['true','false']
            with self.assertRaisesRegex(RuntimeError,'mount_not_accepted'):module.start(None)

    def test_automatic_gate_still_requires_arm_health_and_fresh_feedback(self):
        gate=CommandGate(self.config);ages={k:0. for k in ('command','cloud','pose','feedback')}
        self.assertEqual(gate.evaluate((.03,0),ages,drive=True)[2],'disarmed')
        gate.armed=True
        self.assertEqual(gate.evaluate((.03,0),ages,healthy=False,drive=True)[2],'unhealthy_inputs')
        ages['feedback']=1.
        self.assertEqual(gate.evaluate((.03,0),ages,drive=True)[2],'feedback_timeout')
        ages['feedback']=0.
        self.assertEqual(gate.evaluate((.03,0),ages,drive=True)[2],'ok')
        gate.estop=True
        self.assertEqual(gate.evaluate((.03,0),ages,drive=True)[2],'estop')


class PulseTests(unittest.TestCase):
    def test_half_speed_is_reported_without_rescaling(self):
        wheels=[[i*.1,.015,0.] for i in range(11)]
        result=summarize([[0.,.03,0.],[1.,0.,0.]],wheels)
        self.assertAlmostEqual(result['commanded_distance_m'],.03)
        self.assertAlmostEqual(result['wheel_estimated_distance_m'],.015)
        self.assertFalse(result['distance_is_physical_measurement'])

    def test_missing_or_gapped_feedback_cannot_be_called_distance(self):
        self.assertIsNone(integral([],1,.3))
        self.assertIsNone(integral([[0.,.03,0.],[.5,.03,0.]],1,.3))
        self.assertIsNone(integral([[0.,.03,0.],[0.,.03,0.]],1,.3))


if __name__=='__main__':unittest.main()
