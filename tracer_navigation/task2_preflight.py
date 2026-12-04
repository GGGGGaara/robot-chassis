"""Optional offline diagnostics. No ROS nodes, CAN access, goals or network changes."""
import argparse
from datetime import datetime, timezone, timedelta
import filecmp
import hashlib
import importlib
import json
import os
from pathlib import Path
import subprocess
import sys

import yaml
from common import ROOT, settings, startup_geometry_error, localization_map_path


def destination_check(path, map_sha):
    from tracer_bringup.navigation_core import GoalRegistry
    registry = GoalRegistry(json.loads(Path(path).read_text(encoding='utf-8-sig')), map_sha)
    if len(registry.named) < 2:
        raise ValueError('At least two distinct named locations are needed for field acceptance')
    poses = list(registry.named.values())
    if len({tuple(p[:2]) for p in poses}) < 2:
        raise ValueError('Registered locations must have distinct positions')
    return sorted(registry.named)


def inspect():
    checks = []

    def check(name, operation, warning=False):
        try:
            detail = operation()
            checks.append({'name': name, 'status': 'passed', 'detail': detail})
            return detail
        except Exception as error:
            checks.append({'name': name, 'status': 'warning' if warning else 'failed', 'detail': str(error)})
            return None

    def require(condition, reason):
        if not condition:
            raise ValueError(reason)
        return True

    def existing(path, executable=False):
        path = Path(path).expanduser()
        require(path.is_file(), 'Missing file: ' + str(path))
        if executable:
            require(os.access(path, os.X_OK), 'Not executable: ' + str(path))
        return str(path)

    config = check('robot_configuration', settings)
    if config:
        check('startup_geometry', lambda: require(startup_geometry_error(config) is None,
              startup_geometry_error(config)))
        checks.append({'name': 'startup_mode', 'status': 'passed',
                       'detail': config.get('startup', {}).get('mode', 'commissioning')})
        if not config['mount']['verified']:
            checks.append({'name': 'mount_calibration', 'status': 'warning',
                           'detail': 'Provisional extrinsics; physical calibration is not verified'})
        source = Path(config['navigation']['static_map_lcm'])
        map_sha = check('reference_map_sha256', lambda: hashlib.sha256(source.read_bytes()).hexdigest())
        check('localization_map', lambda: existing(localization_map_path(config)))
        generated = ROOT / 'generated/map_source.json'
        def generated_map():
            value = json.loads(generated.read_text())
            require(Path(value['source']) == source and value['sha256'] == map_sha,
                    'Generated map differs from configured source; normal startup regenerates it')
            for name in ('nav2.yaml', 'static_map.yaml', 'static_map.pgm'):
                existing(ROOT / 'generated' / name)
            return value['sha256']
        check('generated_map', generated_map, warning=True)
        destinations = os.environ.get('TRACER_DESTINATIONS')
        if destinations and map_sha:
            check('named_destinations', lambda: destination_check(destinations, map_sha))
        else:
            checks.append({'name': 'named_destinations', 'status': 'warning',
                           'detail': 'No formal destination file selected. Register measured A/B before named-target acceptance'})
        check('task_timeouts', lambda: require(all(
            type(config['task2'][key]) in (int, float) and .2 <= config['task2'][key] <= 3600
            for key in ('mission_timeout_s', 'readiness_timeout_s', 'stop_timeout_s')), 'Invalid task timeout'))

    check('ros_python', lambda: require(sys.version_info[:2] == (3, 10), 'Use the ROS Python 3.10 environment'))
    mapping_python = Path(os.environ.get('TRACER_MAPPING_VENV', str(Path.home() / 'venvs/dimos-mapping'))) / 'bin/python'
    def mapping_version():
        existing(mapping_python, executable=True)  # Keep the virtualenv path; never resolve this symlink.
        result = subprocess.run([str(mapping_python), '--version'], capture_output=True, text=True, timeout=5, check=True)
        require(result.stdout.startswith('Python 3.12.'), 'Mapping needs its separate Python 3.12 virtualenv')
        return result.stdout.strip()
    check('mapping_python', mapping_version)
    runtime = Path(os.environ.get('TRACER_RUNTIME_ROOT', str(Path.home() / 'tracer_nav_runtime')))
    check('driver_binary', lambda: existing(runtime / 'ws/install/tracer_navigation_driver/lib/tracer_navigation_driver/tracer_safe_base', True))
    for name in ('rclpy', 'nav2_msgs.action', 'classroom_interfaces.action', 'tracer_bringup.nav2_adapter', 'tracer_bringup.entry'):
        check('import:' + name, lambda name=name: str(importlib.import_module(name).__file__))
    def installed_sources():
        source = ROOT / 'ws/src/tracer_bringup/tracer_bringup'
        imports = {}
        for module in ('nav2_adapter', 'navigation_core', 'frontier', 'entry'):
            installed = Path(importlib.import_module('tracer_bringup.' + module).__file__).resolve()
            require(filecmp.cmp(installed, source / installed.name, shallow=False),
                    'Installed code differs from checkout. Rebuild tracer_bringup: ' + str(installed))
            imports[module] = str(installed)
        return imports
    check('installed_source_imports', installed_sources)
    def packages():
        from ament_index_python.packages import get_package_prefix
        return {name: get_package_prefix(name) for name in (
            'nav2_map_server', 'nav2_controller', 'nav2_planner', 'nav2_behaviors',
            'nav2_bt_navigator', 'nav2_velocity_smoother', 'nav2_collision_monitor',
            'nav2_lifecycle_manager', 'classroom_interfaces', 'tracer_bringup', 'tracer_navigation_driver')}
    check('runtime_packages', packages)
    def route():
        domain = int(os.environ.get('ROS_DOMAIN_ID', '42'))
        require(0 <= domain <= 232, 'ROS domain out of range')
        result = subprocess.run(['ip', '-4', 'route', 'get', '127.0.0.1', 'ipproto', 'udp',
                                 'dport', str(7400 + 250 * domain + 10)],
                                capture_output=True, text=True, timeout=5, check=True)
        require(' dev lo ' in result.stdout, 'UDP loopback route is not lo; use prepare_ros_loopback.sh')
        return result.stdout.strip()
    check('ros_loopback_route', route, warning=True)
    return {'created_at': datetime.now(timezone(timedelta(hours=8))).isoformat(),
            'kind': 'offline_preflight', 'passed': not any(c['status'] == 'failed' for c in checks),
            'live_readiness_verified': False, 'physical_acceptance_verified': False,
            'hardware_started': False, 'checks': checks}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, help='New JSON report; never overwrites an existing file')
    args = parser.parse_args()
    report = inspect()
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump(report, stream, indent=2, ensure_ascii=False)
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
