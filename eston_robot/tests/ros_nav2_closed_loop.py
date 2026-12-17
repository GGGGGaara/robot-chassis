"""Closed-loop test with real Nav2, SLAM and collision monitor, no hardware sockets."""
import argparse
import json
import math
from pathlib import Path
import tempfile
import signal
import subprocess
import sys
import threading
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, String
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
import yaml

from eston_robot.base import STOP, integrate_pose
from eston_robot.drive_bridge import DriveBridge
from eston_robot.slam_bridge import Bridge


class Plant:
    def __init__(self, shelf=None, *, laser_offset=.28):
        self.pose = (0., 0., 0.)
        self.shelf = shelf
        self.laser_offset = laser_offset
        self.trajectory = [self.pose]
        self.velocity = STOP
        self.stamp = 1_000_000_000
        self.scan_sample = (self.stamp, self.pose, self.velocity)
        self.stop_count = 0
        self.polls = []
        self.clock_offsets = []
        self.scans_sent = []
        self.positions = [0., 0.]
        self.obstacle = False
        self.scan_on = True

    def send(self, command):
        self.velocity = command

    def stop(self):
        self.velocity = STOP
        self.stop_count += 1

    def close(self):
        pass

    def read(self):
        self.polls.append(time.monotonic())
        self.clock_offsets.append(time.time() - self.polls[-1])
        self.pose = integrate_pose(self.pose, self.velocity, .05)
        self.trajectory.append(self.pose)
        self.stamp += 50_000_000
        v = self.velocity
        self.scan_sample = (self.stamp, self.pose, v)
        still = v == STOP
        motors = [dict(motor_name=side + "Motor", speed=speed, stop=still, err=False, emc=False,
                       header={"data_nsec": str(self.stamp)})
                  for side, speed in (("Left", v.x - .25*v.yaw), ("Right", v.x + .25*v.yaw))]
        for index, motor in enumerate(motors):
            self.positions[index] += motor["speed"]*.05
            motor["position"] = self.positions[index]
        return dict(ret_code=0, vx=v.x, vy=v.y, w=v.yaw, is_stop=still, motor_info=motors,
                    current_lock={"locked": False}, task_id="", manualBlock=True, blocked=False,
                    charging=False, emergency=False, driver_emc=False, soft_emc=False, errors=[], fatals=[])

    def shelf_range(self, x, y, dx, dy):
        if self.shelf is None:
            return math.inf
        entry, exit_ = 0., math.inf
        for p, d, limits in ((x, dx, self.shelf[:2]), (y, dy, self.shelf[2:])):
            if abs(d) < 1e-8:
                if not limits[0] <= p <= limits[1]:
                    return math.inf
                continue
            s, t = sorted((limits[0]-p, limits[1]-p))
            a, b = sorted((s/d, t/d))
            entry, exit_ = max(entry, a), min(exit_, b)
        return entry if 0. < entry <= exit_ else math.inf

    def shelf_clearance(self, x, y):
        l, r, b, t = self.shelf
        return math.hypot(max(l-x, 0., x-r), max(b-y, 0., y-t))

    def scans(self, stamp, pose):
        x, y, yaw = pose
        result = []
        for name, mount, heading in (("laser", self.laser_offset, 0.), ("laser1", -self.laser_offset, math.pi)):
            sx, sy = x + mount*math.cos(yaw), y + mount*math.sin(yaw)
            beams = []
            for angle in range(-190, 191):
                bearing = yaw + heading + math.radians(angle/2)
                dx, dy = math.cos(bearing), math.sin(bearing)
                wall_x = 3.2 if dx > 0 else -2.5
                wall_y = 2.2 if dy > 0 else -1.65
                distance = min((wall_x-sx)/dx if abs(dx) > 1e-6 else math.inf,
                               (wall_y-sy)/dy if abs(dy) > 1e-6 else math.inf)
                distance = min(distance, self.shelf_range(sx, sy, dx, dy))
                if self.obstacle and name == "laser" and abs(angle) <= 8:
                    distance = .25
                beams.append(dict(valid=True, dist=distance, angle=angle/2))
            result.append(dict(device_info={"device_name": name},
                               install_info=dict(x=mount, y=0., z=.20, yaw=math.degrees(heading), upside=False),
                               header={"data_nsec": str(stamp)}, beams=beams))
        return result


class PlantMapping(Bridge):
    def __init__(self, plant):
        super().__init__()
        self.plant = plant
        self.last = None
        self.create_timer(.07, self.publish_sample)

    def publish_sample(self):
        plant = self.plant
        stamp, pose, v = plant.scan_sample
        if not plant.scan_on or stamp == self.last:
            return
        scans = plant.scans(stamp, pose)
        self.publish_status(dict(ret_code=0, vx=v.x, vy=v.y, w=v.yaw,
                                 is_stop=v == STOP, lasers=scans))
        plant.scans_sent.append(time.monotonic())
        self.last = stamp

def until(condition, description, timeout=12.):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = condition()
        if result:
            return result
        time.sleep(.02)
    raise RuntimeError(f"Timed out: {description}")


def run(folder, detour=False, dynamic=False, rolling=False, test_clock=False):
    detour = detour or dynamic
    sha = "a" * 64
    params = dict(use_sim_time=test_clock, enable_execution=True, backend_namespace="/eston", map_frame="eston_map",
                  base_frame="eston_base", reference_map_sha256=sha,
                  evidence_platform="synthetic_ros", report_directory=str(folder),
                  stop_timeout_sec=4., mission_timeout_sec=90. if detour else 40.)
    task_cmd = [sys.executable, "-c", "from tracer_bringup.nav2_adapter import main; main()"]
    if test_clock:
        # This adapter checks header stamps with Python time.time[_ns].
        # Bind only the synthetic adapter module to the source of /clock.
        # Never change system time, the global time module or any threshold.
        task_cmd = [sys.executable, "-c", """
import time
from types import SimpleNamespace
from tracer_bringup import nav2_adapter
nav2_adapter.time = SimpleNamespace(**{**vars(time), "time": time.monotonic, "time_ns": time.monotonic_ns})
nav2_adapter.main()
"""]
    params_file = folder / f"task-params-{time.time_ns()}.yaml"
    params_file.write_text(yaml.safe_dump({"/classroom/navigation_task_server":{"ros__parameters":params}}),
                           encoding="utf-8")
    shelf = (1.05, 1.42, -.70, .20)
    plant = Plant(shelf=shelf if detour and not dynamic else None,
                  laser_offset=.02 if (rolling or dynamic) else .28)
    goal_xy = (1.85, .73) if detour else (.45, 0.)
    mapping = PlantMapping(plant)
    drive = DriveBridge(plant, motion=True, platform="synthetic_ros", namespace="/eston")
    node = Node("eston_nav2_offline_test")
    checked = []
    state = {}
    node.create_subscription(String, "/classroom/navigation/status",
                             lambda msg: state.update(json.loads(msg.data)), 10)
    dynamic_evidence = {"appeared_at": None, "occupied_before": None, "occupied_after": 0}
    if dynamic:
        def detect_map(msg):
            info = msg.info
            low_x, high_x, low_y, high_y = shelf
            x0 = max(0, math.floor((low_x-.01-info.origin.position.x)/info.resolution))
            x1 = min(info.width, math.ceil((high_x+.01-info.origin.position.x)/info.resolution))
            y0 = max(0, math.floor((low_y-.01-info.origin.position.y)/info.resolution))
            y1 = min(info.height, math.ceil((high_y+.01-info.origin.position.y)/info.resolution))
            occupied = sum(msg.data[y*info.width+x] > 0 for y in range(y0,y1) for x in range(x0,x1))
            if plant.shelf is None:
                dynamic_evidence["occupied_before"] = occupied
            else:
                dynamic_evidence["occupied_after"] = max(dynamic_evidence["occupied_after"], occupied)

        def reveal():
            if plant.shelf is None and math.hypot(*plant.pose[:2]) >= .06:
                dynamic_evidence["appeared_at"] = plant.pose[:2]
                plant.shelf = shelf

        node.create_subscription(OccupancyGrid, "/eston/map", detect_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_timer(.04, reveal)
    health = {}
    wheel_receipts = []
    from nav_msgs.msg import Odometry
    node.create_subscription(Odometry, "/eston/tracer/wheel_odom",
                             lambda _: wheel_receipts.append(time.monotonic()), 10)
    node.create_subscription(Twist, "/eston/cmd_vel_collision_checked",
                             lambda msg: checked.append((time.monotonic(), msg.linear.x)), 10)
    for kind in ("perception", "localization"):
        node.create_subscription(Bool, f"/eston/navigation/{kind}_valid",
                                 lambda msg, name=kind: health.update({name: msg.data}), 1)
    raw = node.create_publisher(Twist, "/eston/cmd_vel_nav", 1)
    executor = MultiThreadedExecutor(num_threads=5)
    hardware_executor = SingleThreadedExecutor()
    hardware_executor.add_node(drive)
    for item in (mapping, node):
        executor.add_node(item)
    spin = threading.Thread(target=executor.spin, daemon=True)
    hardware_spin = threading.Thread(target=hardware_executor.spin, daemon=True)
    spin.start()
    hardware_spin.start()
    task = None
    task_log = (folder / f"task-{time.time_ns()}.log").open("w")
    try:
        task = subprocess.Popen([*task_cmd,"--ros-args","-r","__ns:=/classroom",
                                 "--params-file",str(params_file)],
                                stdout=task_log,stderr=subprocess.STDOUT)
        try:
            until(lambda: state.get("enabled") and state.get("ready_reason") is None,
                  "Nav2 and empty-map SLAM ready", 24.)
        except RuntimeError:
            print(json.dumps(state), flush=True)
            raise
        print("Live SLAM, both scans, collision monitor and planner ready", flush=True)
        receipt_file = folder / "offline-result.json"
        if receipt_file.exists():
            receipt_file = folder / f"offline-result-{time.time_ns()}.json"
        command = [sys.executable, "-m", "eston_robot.short_goal", "--x", str(goal_xy[0]),
                   "--y", str(goal_xy[1]), "--timeout", "95",
                   "--execute", "--receipt", str(receipt_file)]
        outcome = subprocess.run(command, capture_output=True, text=True, timeout=105 if detour else 58)
        assert receipt_file.exists(), outcome.stdout + outcome.stderr
        receipt = json.loads(receipt_file.read_text(encoding="utf-8"))
        print(json.dumps(dict(status=receipt["action_status"], result=receipt, plant_pose=plant.pose,
                              stop_requests=plant.stop_count)), flush=True)
        assert outcome.returncode == 0 and receipt["action_status"] == GoalStatus.STATUS_SUCCEEDED, receipt
        assert receipt["stop_confirmed"] and plant.stop_count >= 2, receipt
        assert math.dist(plant.pose[:2], goal_xy) <= .12
        assert abs(math.remainder(plant.pose[2] - math.atan2(goal_xy[1], goal_xy[0]), 2*math.pi)) <= .15
        if dynamic:
            print(json.dumps(dynamic_evidence), flush=True)
            assert dynamic_evidence["appeared_at"] is not None and dynamic_evidence["occupied_before"] == 0
            assert dynamic_evidence["occupied_after"] > 0
        if detour:
            direct = min(plant.shelf_clearance(goal_xy[0]*i/100, goal_xy[1]*i/100) for i in range(101))
            actual = min(plant.shelf_clearance(x,y) for x,y,_ in plant.trajectory)
            assert actual > .39 and actual > direct + .10, (direct, actual)
            print(json.dumps(dict(direct_center_clearance_m=direct,
                                  driven_center_clearance_m=actual)), flush=True)
            return  # Space beside the shelf is unsuitable for a clear-path probe.

        # Exercise the actual monitor while the plant is disarmed.
        def probe(expected):
            sent = time.monotonic()
            command = Twist()
            command.linear.x = .04
            raw.publish(command)
            time.sleep(.06)
            return any(stamp >= sent and expected(value) for stamp, value in checked)

        until(lambda: probe(lambda value: value > .025), "clear scan permits collision monitor output", 4.)
        plant.obstacle = True
        time.sleep(.35)
        until(lambda: probe(lambda value: abs(value) < 1e-6), "obstacle suppresses velocity", 4.)
        plant.scan_on = False
        until(lambda: health == {"perception": False, "localization": False}, "scan loss invalidates health", 4.)
        print("Collision monitor passed clear and occupied tests; scan loss withdrew readiness", flush=True)
    finally:
        if task is not None and task.poll() is None:
            task.send_signal(signal.SIGTERM)
            try:
                task.wait(timeout=12)
            except subprocess.TimeoutExpired:
                task.kill()
                task.wait(timeout=3)
        task_log.close()
        executor.shutdown(timeout_sec=5)
        hardware_executor.shutdown(timeout_sec=5)
        spin.join(5)
        hardware_spin.join(5)
        def timings(stamps):
            gaps = [(b-a, a) for a,b in zip(stamps, stamps[1:])]
            return dict(samples=len(stamps), max_gap_s=max(gaps)[0] if gaps else None,
                        gaps_above_150ms=[dict(t=t, gap_s=d) for d,t in gaps if d > .15])
        jumps = [dict(t=plant.polls[i], change_s=b-a)
                 for i,(a,b) in enumerate(zip(plant.clock_offsets,plant.clock_offsets[1:]))
                 if abs(b-a) > .05]
        timing = dict(platform="synthetic_ros", test_clock=test_clock, source=timings(plant.polls),
                      wall_monotonic_jumps=jumps,
                      scans=timings(plant.scans_sent), wheel_topic=timings(wheel_receipts),
                      dynamic=dynamic_evidence, last_protective_stop=drive.last_protective_stop,
                      stop_requests=plant.stop_count, trajectory=plant.trajectory)
        (folder/"timing.json").write_text(json.dumps(timing, indent=2))
        drive.close()
        for item in (node, drive, mapping):
            item.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reports", type=Path)
    parser.add_argument("--detour", action="store_true")
    parser.add_argument("--dynamic", action="store_true")
    parser.add_argument("--rolling", action="store_true")
    parser.add_argument("--test-clock", action="store_true")
    args = parser.parse_args()
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"] if args.test_clock else [])
    try:
        if args.reports is not None:
            args.reports.mkdir(parents=True, exist_ok=True)
            run(args.reports, args.detour, args.dynamic, args.rolling, args.test_clock)
        else:
            with tempfile.TemporaryDirectory() as directory:
                run(Path(directory), args.detour, args.dynamic, args.rolling, args.test_clock)
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
