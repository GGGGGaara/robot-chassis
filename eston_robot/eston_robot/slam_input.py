"""Convert SRC scan snapshots and body velocity to session-local SLAM inputs."""
import math

from .base import STOP, Velocity, integrate_pose


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def scans_from_status(status):
    scans = {}
    for laser in status["lasers"]:
        name = laser["device_info"]["device_name"]
        if name not in ("laser", "laser1"):
            continue
        install = laser["install_info"]
        pose = tuple(install[key] for key in ("x", "y", "z", "yaw"))
        if not all(map(finite, pose)) or type(install["upside"]) is not bool:
            raise ValueError("invalid laser mounting parameters")
        x, y, z, yaw = pose
        points = []
        for beam in laser["beams"]:
            distance = beam.get("dist")
            # The controller omits the zero-valued angle in some valid beams.
            angle = beam.get("angle", 0.)
            if (beam.get("valid") is True and finite(distance) and .05 <= distance <= 20.
                    and finite(angle) and abs(angle) <= 180.):
                points.append((math.radians(-angle if install["upside"] else angle), distance))
        if not points:
            raise ValueError(f"{name} has no valid beams")
        scans[name] = (x, y, z, math.radians(yaw), points, int(laser["header"]["data_nsec"]))
    if set(scans) != {"laser", "laser1"}:
        raise ValueError("need both front and rear laser feedback")
    if abs(scans["laser"][-1] - scans["laser1"][-1]) > 100_000_000:
        raise ValueError("front and rear scan times differ by over 100 ms")
    return scans


def scan_ranges(points, start_deg, count, step_deg=.5):
    result = [math.nan] * count
    for angle, distance in points:
        idx = round((math.degrees(angle) - start_deg) / step_deg)
        if 0 <= idx < count and (math.isnan(result[idx]) or distance < result[idx]):
            result[idx] = distance
    return result


def merged_ranges(scans):
    points = []
    for x, y, _z, yaw, beams, _stamp in scans.values():
        for angle, distance in beams:
            px = x + distance * math.cos(angle + yaw)
            py = y + distance * math.sin(angle + yaw)
            angle = math.atan2(py, px)
            if angle >= math.pi - math.radians(.25):
                angle -= 2 * math.pi
            points.append((angle, math.hypot(px, py)))
    return scan_ranges(points, -180., 720)


class SessionOdometry:
    def __init__(self):
        self.pose = (0., 0., 0.)
        self.previous = None

    def update(self, status, scan_time_ns):
        # The summary's uptime can repeat across live packets. Pair velocity
        # snapshots with the advancing laser timestamp in the same reply.
        clock = scan_time_ns
        measured = tuple(status[key] for key in ("vx", "vy", "w"))
        stopped = status["is_stop"]
        if (not finite(clock) or not all(map(finite, measured))
                or type(stopped) is not bool):
            raise ValueError("invalid controller odometry input")
        velocity = STOP if stopped and max(map(abs, measured)) < .005 else Velocity(*measured)
        if self.previous is not None:
            last_clock, last_velocity = self.previous
            dt = (clock - last_clock) / 1_000_000_000
            if dt <= 0 or (dt > .5 and (velocity != STOP or last_velocity != STOP)):
                raise RuntimeError("controller time discontinuity or feedback gap during motion")
            self.pose = integrate_pose(self.pose, last_velocity, dt)
        self.previous = clock, velocity
        return self.pose, velocity
