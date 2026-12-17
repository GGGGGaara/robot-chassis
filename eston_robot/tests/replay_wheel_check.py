"""Audit captured SRC samples locally. Never opens a device connection."""
import argparse
from collections import Counter
import json
from pathlib import Path

from eston_robot.base import Feedback, Velocity
from eston_robot.src_drive import DriveSample
from eston_robot.wheel_check import WheelCheck


def replay(path):
    check = WheelCheck()
    counts = Counter()
    events = []
    with path.open(encoding="utf8") as f:
        records = json.load(f) if path.suffix == ".json" else map(json.loads, f)
        for i, row in enumerate(records):
            motors = row.get("motors", row.get("motor_info"))
            if not motors:
                raise ValueError("missing recorded motor positions")
            pair = {m["motor_name"]:m for m in motors}
            wheels = [pair[name] for name in ("LeftMotor","RightMotor")]
            stamps = tuple(int(m["header"]["data_nsec"]) for m in wheels)
            speeds = tuple(m["speed"] for m in wheels)
            if "status" in row:
                status = row["status"]
                body = Velocity(status["vx"], status["vy"], status["w"])
            else:
                body = Velocity(*row["raw_velocity"])
            t = row.get("elapsed_s", stamps[0]*1e-9)
            feedback = Feedback(t, body, row.get("ready",True), row.get("estop",False),
                                row.get("fault",False), row["stopped"] and max(map(abs,speeds)) < .005)
            outcome = check.update({"motor_info":motors}, DriveSample(feedback, stamps, speeds))
            counts[outcome.verdict] += 1
            if outcome.verdict not in ("no_comparison", "normal"):
                events.append(dict(index=i, reported=speeds, rates=outcome.rates, verdict=outcome.verdict))
    return dict(path=str(path), counts=counts, events=events)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("captures", type=Path, nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    args.out.write_text(json.dumps([replay(p) for p in args.captures], indent=2), encoding="utf8")
