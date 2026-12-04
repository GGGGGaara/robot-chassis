"""Offline USB enumeration checks: no ROS, SocketCAN, or device configuration."""
from pathlib import Path
import tempfile
import unittest
from wait_can_interface import inspect_interface, wait_for_interface


class EnumerationTests(unittest.TestCase):
    def test_identity_and_missing_device(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            net = root / 'net'
            self.assertFalse(inspect_interface(net)[0])
            can = net / 'can0'
            can.mkdir(parents=True)
            can.joinpath('type').write_text('280\n')
            usb = root / 'usb'
            usb.mkdir()
            usb.joinpath('idVendor').write_text('1d50\n')
            usb.joinpath('idProduct').write_text('606f\n')
            device = usb / 'interface'
            device.mkdir()
            driver = root / 'drivers' / 'gs_usb'
            driver.mkdir(parents=True)
            device.joinpath('driver').symlink_to(driver, target_is_directory=True)
            can.joinpath('device').symlink_to(device, target_is_directory=True)
            self.assertTrue(inspect_interface(net)[0])
            usb.joinpath('idProduct').write_text('0000')
            self.assertFalse(inspect_interface(net)[0])
            usb.joinpath('idProduct').write_text('606f')
            can.joinpath('type').write_text('1')
            self.assertFalse(inspect_interface(net)[0])
            can.joinpath('type').write_text('280')
            device.joinpath('driver').unlink()
            self.assertFalse(inspect_interface(net)[0])

    def test_delayed_enumeration_and_bounded_timeout(self):
        now = [0.]
        def sleep(seconds):
            now[0] += seconds
        def delayed():
            return now[0] >= .6, 'pending'
        self.assertTrue(wait_for_interface(1., delayed, lambda: now[0], sleep)[0])
        now[0] = 0.
        passed, message = wait_for_interface(.5, lambda: (False, 'missing'), lambda: now[0], sleep)
        self.assertFalse(passed)
        self.assertEqual(now[0], .5)
        self.assertIn('no automatic resume', message)


if __name__ == '__main__':
    unittest.main()
