"""One read-only mapping session, with optional offline scene injection."""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from time import monotonic_ns as clock

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
import yaml

from .box_monitor import BOUNDS, LAYERS, ChargeObservation, Monitor, capture_allowed, crop, endpoints, inside, scene_changed
from .slam_bridge import Bridge
from .slam_input import scans_from_status, merged_ranges
from .src_drive import DriveSample, SrcDrive
from .wheel_check import WheelCheck


def simulate(template, tick, box):
    """Freeze a recorded stationary scene, advancing synthetic device clocks."""
    raw = copy.deepcopy(template)
    for sensor in raw["lasers"] + raw["motor_info"]:
        header = sensor["header"]
        header["data_nsec"] = int(header["data_nsec"]) + tick*100_000_000
    if box:
        for laser in raw["lasers"]:
            if laser["device_info"]["device_name"] != "laser":
                continue
            mount = laser["install_info"]
            for beam in laser["beams"]:
                angle = math.radians(mount["yaw"] + (-1 if mount["upside"] else 1)*beam.get("angle", 0.))
                if math.cos(angle) <= .1 or not beam.get("valid"):
                    continue
                d = (1.55-mount["x"])/math.cos(angle)
                if -.1 <= mount["y"]+d*math.sin(angle) <= .25:
                    beam["dist"] = min(d, beam["dist"])
    return raw


def load_scene(path):
    with path.open() as f:
        row = json.loads(next(f))
    if not row["stopped"]:
        raise ValueError("expected a stationary reference")
    return dict(lasers=row["lasers"], motor_info=row["motor_info"], ret_code=0,
                is_stop=True, vx=0., vy=0., w=0., current_lock=dict(locked=False),
                task_id="", manualBlock=True, blocked=False, charging=False,
                emergency=False, driver_emc=False, soft_emc=False, errors=[], fatals=[])


def run(args, out, node, children, log):
    monitor = Monitor(args.roi)
    template = load_scene(args.scene) if args.scene else None
    src = None if template else SrcDrive(args.host, args.bind, motion=False)
    began = clock()
    wall = time.time_ns()
    last = None
    tick = 0
    ready = False
    result = "running"
    check = WheelCheck()
    skipped = 0
    max_gap_ns = 0
    reference = None
    changed = False
    merged_count = 0
    charge = ChargeObservation() if args.manual_charge_only else None
    previous_scan = None
    resumed = None
    mode = "synthetic_on_recorded_scene" if template else "physical_read_only"

    def record(t, kind, **data):
        log.write(json.dumps(dict(t_ns=t, kind=kind, **data), allow_nan=False)+"\n")

    def receive(msg, key):
        t = clock()
        info = msg.info
        q, p = info.origin.orientation, info.origin.position
        if (msg.header.frame_id != "eston_map" or
                not abs(q.w-1.)+abs(q.x)+abs(q.y)+abs(q.z) < 1e-6):
            raise ValueError("unexpected grid frame or rotation")
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        raw = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        grid = crop(raw, (p.x, p.y), info.resolution)
        monitor.grid(key, t, stamp, grid)
        record(t, key, ros_ns=stamp, origin=[p.x, p.y], resolution=info.resolution,
               roi=grid[monitor.roi].tolist())

    qos = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    topics = {"live": "/eston/map", "slam": "/map"}
    for key, topic in topics.items():
        node.create_subscription(OccupancyGrid, topic, lambda msg, k=key: receive(msg, k), qos)

    def save():
        report = monitor.report(clock())
        report.update(platform=mode, session=out.name, start_ns=began, start_unix_ns=wall,
                      outcome=result, samples=tick, skipped_spikes=skipped,
                      max_gap_ms=max_gap_ns/1e6, merged_count=merged_count,
                      resumed_ns=resumed, stationary_profile=args.stationary_profile,
                      manual_charge_only=args.manual_charge_only, motion_enabled=False,
                      resume_trigger=("continuous" if not args.stationary_profile else
                                      "roi_3_hits" if charge else "scene_changed"))
        tmp = out/"report.tmp"
        tmp.write_text(json.dumps(report, indent=2)+"\n")
        try:
            tmp.replace(out/"report.json")
        except PermissionError:  # Windows viewers can deny rename on DrvFS.
            if result != "running":
                (out/"final-report.json").write_bytes(tmp.read_bytes())
        log.flush()

    try:
        if src:
            src.state.timeout = .25
            info = src.state.request(1000)
            if (info.get("model"), info.get("vehicle_id")) != ("SJV-CSK04-KJ", "AMB-01"):
                raise RuntimeError("unexpected controller")
        next_poll = next_save = clock()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.005)
            now = clock()
            if any(child.poll() is not None for child in children):
                raise RuntimeError("mapping process exited")
            if (out/"cancel").exists():
                result = "cancelled"
                break
            if template and now-began > (60+args.wait)*1e9:
                raise TimeoutError("offline session timed out")
            if now >= next_poll:
                next_poll = now + 100_000_000
                inject = ready and now-monitor.baseline >= args.wait*1e9
                raw = simulate(template, tick, inject) if template else src.read()
                t = clock()
                sample = DriveSample.parse(raw, t/1e9)
                fb = sample.feedback
                scans = scans_from_status(raw)
                front = scans["laser"]
                hits = [(x, y) for x, y in endpoints(front) if inside(x, y, args.roi)]
                stamps = (*sample.motor_stamps, front[-1], scans["laser1"][-1])
                checked = check.update(raw, sample)
                record(t, "src", source_ns=stamps, wheels=sample.motor_speeds,
                       encoder_rates=checked.rates, wheel_check=checked.verdict,
                       charging=raw["charging"], manual_charge=raw.get("manual_charge"),
                       battery=raw.get("battery_level"), locked=raw["current_lock"]["locked"],
                       has_task=bool(raw["task_id"]), manual_block=raw["manualBlock"],
                       blocked=raw["blocked"], is_stop=raw["is_stop"],
                       motor_stop=[m["stop"] for m in raw["motor_info"]],
                       positions=[m.get("position") for m in raw["motor_info"]],
                       velocity=[fb.velocity.x, fb.velocity.y, fb.velocity.yaw],
                       stationary=fb.stationary(), ready=fb.ready, fault=fb.fault, estop=fb.estop,
                       hits=hits, mount=front[:4], beams=front[4],
                       rear_mount=scans["laser1"][:4], rear_beams=scans["laser1"][4])
                if charge:
                    if not charge.accept(raw, sample, checked):
                        record(t, "omitted", reason="parked_sample_recheck")
                        skipped += 1
                        continue
                elif not capture_allowed(raw, fb) or checked.unsafe:
                    raise RuntimeError("invalid feedback: "+checked.verdict)
                if (checked.hold and raw["is_stop"] and all(m["stop"] for m in raw["motor_info"])
                        and max(map(abs, checked.rates)) < .005):
                    if check.expired(t/1e9):
                        raise RuntimeError("wheel recheck timeout")
                    skipped += 1
                    continue
                if not fb.stationary():
                    raise RuntimeError("stationary state not verified")
                if last:
                    max_gap_ns = max(max_gap_ns, t-last[0])
                if last and ((not template and t-last[0] > 350_000_000) or
                             any(a < b for a,b in zip(stamps,last[1]))):
                    raise RuntimeError("sensor gap or timestamp regression")
                if checked.verdict == "isolated_spike" and max(map(abs, checked.rates)) >= .005:
                    raise RuntimeError("movement during recheck")
                if last and any(a == b for a,b in zip(stamps,last[1])):
                    continue
                last = (t, stamps)
                if min(len(scan[4]) for scan in scans.values()) < 8:
                    raise RuntimeError("insufficient beams")
                # Only the stationary experiment suppresses duplicate SLAM inputs.
                # Continue both raw scans and TF, never synthesize occupied cells.
                if args.stationary_profile and ready and reference is None:
                    reference = previous_scan
                previous_scan = np.asarray(merged_ranges(scans))
                if reference is not None and not changed:
                    # Ignore unrelated scene changes while waiting at the charger.
                    changed = (len(hits) >= 3 if charge else scene_changed(reference, previous_scan))
                    if changed:
                        resumed = t
                publish = reference is None or changed
                node.publish_status(raw, publish_merged=publish)
                record(t, "accepted", merged=publish, hits=len(hits), source_ns=stamps)
                merged_count += int(publish)
                monitor.scan(t, len(hits))
                tick += 1
            if now >= next_save:
                for topic in (*topics.values(), "/eston/scan"):
                    if node.count_publishers(topic) > 1:
                        raise RuntimeError("multiple publishers on "+topic)
                next_save = now+500_000_000
                save()
            if not ready and monitor.baseline is not None:
                ready = True
                for key in LAYERS:
                    np.save(out/f"{key}-before.npy", monitor.before[key])
                save()
                (out/"ready").touch()
                print("Baseline recorded. Place box now.", flush=True)
            if ready and check.pending is None and (not charge or charge.pending is None) and ((out/"capture").exists() or
                          (template and now-monitor.baseline > (10+args.wait)*1e9)):
                result = "saved"
                break
    except KeyboardInterrupt:
        result = "interrupted"
    except Exception as error:
        result = "invalid: "+str(error)
        raise
    finally:
        if result == "running":
            result = "interrupted"
        if src:
            src.close()
        for key, grid in monitor.latest.items():
            np.save(out/f"{key}-after.npy", grid)
            if key in monitor.first:
                np.save(out/f"{key}-first.npy", monitor.first[key][1])
        save()
        from .box_report import render
        render(out)
        saved = out/"final-report.json"
        print((saved if saved.exists() else out/"report.json").read_text(), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--scene", type=Path, help="stationary telemetry.jsonl, synthetic box")
    source.add_argument("--host", help="SRC address, status only")
    parser.add_argument("--bind")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--roi", nargs=4, type=float, default=BOUNDS)
    parser.add_argument("--wait", type=float, default=1., help="offline baseline wait in seconds")
    parser.add_argument("--stationary-profile", action="store_true")
    parser.add_argument("--manual-charge-only", action="store_true",
                        help="only collect while stationary on manual charge, with no control channel")
    args = parser.parse_args()
    if args.manual_charge_only and not args.host:
        parser.error("manual-charge-only requires a physical read-only source")
    if not math.isfinite(args.wait) or args.wait < 0:
        parser.error("invalid wait")
    if args.host and not args.bind:
        parser.error("bind the dedicated SRC interface")
    if os.getenv("ROS_LOCALHOST_ONLY") != "1" or not os.getenv("ROS_DOMAIN_ID"):
        parser.error("set ROS_LOCALHOST_ONLY=1 and a dedicated ROS_DOMAIN_ID")
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    config = yaml.safe_load((Path(__file__).resolve().parents[1]/"slam.yaml").read_text())
    params = config["slam_toolbox"]["ros__parameters"]
    params.update(map_update_interval=.30, minimum_travel_distance=.05, minimum_travel_heading=.08)
    if args.stationary_profile:
        params.update(minimum_travel_distance=0., minimum_travel_heading=0.,
                      use_scan_matching=False, do_loop_closing=False)
    (out/"slam.yaml").write_text(yaml.safe_dump(config))
    children = []
    slam = Path(get_package_prefix("slam_toolbox"))/"lib/slam_toolbox/async_slam_toolbox_node"
    rclpy.init()
    node = Bridge()
    try:
        with (out/"mapping.log").open("w") as console, (out/"events.jsonl").open("w") as log:
            for cmd in ([str(slam),
                         "--ros-args", "--params-file", str(out/"slam.yaml")],
                        [sys.executable, "-m", "eston_robot.nav_health",
                         "--ros-args", "-p", "optimistic_planning:=true"]):
                children.append(subprocess.Popen(cmd, stdout=console, stderr=subprocess.STDOUT,
                                                 start_new_session=True))
            run(args, out, node, children, log)
    finally:
        # Stop the subscriber first. Signal the node directly, without
        # simultaneously signalling a ros2run wrapper and its child.
        exits = {}
        for child in reversed(children):
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
            exits[Path(child.args[0]).name] = child.returncode
        node.destroy_node()
        rclpy.try_shutdown()
        (out/"shutdown.json").write_text(json.dumps(exits, indent=2))
        if any(exits.values()) and sys.exc_info()[0] is None:
            raise RuntimeError(f"mapping shutdown failed: {exits}")


if __name__ == "__main__":
    main()
