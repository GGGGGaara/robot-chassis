"""Offline preflight and field-client boundaries; no physical nodes or CAN."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from task2_preflight import destination_check, inspect
from task2_field_client import main


class PreparationTests(unittest.TestCase):
    def test_wrong_map_and_duplicate_stations_are_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'stations.json'
            base = {'frame_id': 'map', 'units': 'm', 'map_sha256': 'a'*64,
                    'locations': {'A': [0., 0., 0.], 'B': [1., 0., 0.]}}
            path.write_text(json.dumps(base))
            self.assertEqual(destination_check(path, 'a'*64), ['A', 'B'])
            with self.assertRaisesRegex(ValueError, 'mismatch'):
                destination_check(path, 'b'*64)
            base['locations']['B'] = [0., 0., 1.]
            path.write_text(json.dumps(base))
            with self.assertRaisesRegex(ValueError, 'distinct positions'):
                destination_check(path, 'a'*64)

    def test_preflight_does_not_initialize_ros_or_run_hardware_commands(self):
        original = subprocess.run
        def allowed(command, **kwargs):
            if not (command == ['ip', '-4', 'route', 'get', '127.0.0.1', 'ipproto', 'udp',
                                'dport', str(7400+250*int(os.environ.get('ROS_DOMAIN_ID', '42'))+10)] or
                    (len(command) == 2 and command[0].endswith('/bin/python') and command[1] == '--version')):
                raise AssertionError('Unexpected diagnostic subprocess: ' + repr(command))
            return original(command, **kwargs)
        with patch('rclpy.init', side_effect=AssertionError('Diagnostics must not initialize ROS')), \
                patch('subprocess.run', side_effect=allowed):
            report = inspect()
        self.assertTrue(report['passed'], report)
        self.assertFalse(report['hardware_started'])
        self.assertFalse(report['live_readiness_verified'])

    def test_field_client_default_is_plan_without_ros(self):
        with patch('rclpy.init', side_effect=AssertionError('Plan must not initialize ROS')):
            self.assertEqual(main(['--target', 'A']), 0)

    def test_field_client_existing_receipt_prevents_goal(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'receipt.json';path.write_text('original')
            with patch('task2_field_client.execute', side_effect=AssertionError('Must not contact ROS')):
                with self.assertRaises(FileExistsError):
                    main(['--target', 'A', '--execute', '--output', str(path)])
            self.assertEqual(path.read_text(), 'original')


if __name__ == '__main__':
    unittest.main()
