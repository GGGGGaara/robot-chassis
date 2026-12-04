"""Wait for the commissioned USB-CAN to enumerate; never configure or transmit."""
import argparse
from pathlib import Path
import time


def inspect_interface(sys_class_net=Path('/sys/class/net')):
    interface = sys_class_net / 'can0'
    try:
        if interface.joinpath('type').read_text().strip() != '280':
            return False, 'can0 exists but is not a CAN interface'
        device = interface.joinpath('device').resolve(strict=True)
        parents = (device, *device.parents)
        usb_match = any(
            p.joinpath('idVendor').is_file() and p.joinpath('idProduct').is_file()
            and p.joinpath('idVendor').read_text().strip().lower() == '1d50'
            and p.joinpath('idProduct').read_text().strip().lower() == '606f'
            for p in parents)
        driver_match = any(p.joinpath('driver').is_symlink()
                           and p.joinpath('driver').resolve().name == 'gs_usb'
                           for p in parents)
        if not usb_match or not driver_match:
            return False, 'can0 is not the expected candleLight gs_usb device'
        return True, 'can0 enumerated: candleLight 1d50:606f, gs_usb (not a feedback check)'
    except (OSError, RuntimeError) as error:
        return False, 'can0 not enumerated: ' + str(error)


def wait_for_interface(timeout_s, inspect=inspect_interface, clock=time.monotonic, sleep=time.sleep):
    deadline = clock() + timeout_s
    while True:
        ready, message = inspect()
        if ready:
            return True, message
        remaining = deadline - clock()
        if remaining <= 0:
            return False, message + '; reconnect USB-CAN and rerun preparation; no automatic resume'
        sleep(min(.2, remaining))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=10.)
    args = parser.parse_args()
    if not 0 < args.timeout <= 30:
        parser.error('timeout must be within (0, 30] seconds')
    ready, message = wait_for_interface(args.timeout)
    print(message)
    return 0 if ready else 1


if __name__ == '__main__':
    raise SystemExit(main())
