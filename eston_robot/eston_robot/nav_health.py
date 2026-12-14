"""Gate navigation on recent independent scans, odometry and SLAM localization."""
from collections import deque
import math
import time

import rclpy
import numpy as np
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from .exploration_grid import BeamHistory, project_cells
from .observed_step import fine_forward_grid, mark_observed


class NavigationHealth(Node):
    def __init__(self):
        super().__init__("eston_navigation_health", namespace="/eston")
        self.seen = {}
        self.lifecycle = {name: self.create_client(GetState, f"{name}/get_state")
                          for name in ("bt_navigator", "collision_monitor")}
        self.requests = {}
        self.active_at = {}
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.perception = self.create_publisher(Bool, "navigation/perception_valid", 1)
        self.exploration = None
        self.exploration_origin = None
        self.scans = {}
        self.beam_history = BeamHistory()
        self.rolling = self.declare_parameter("optimistic_planning", False).value
        self.forward_map = None
        if self.rolling:
            self.forward_map = self.create_publisher(OccupancyGrid, "navigation/forward_coverage", 1)
        if self.declare_parameter("explore_unknown", False).value or self.rolling:
            self.exploration = self.create_publisher(
                OccupancyGrid, "map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.localization = self.create_publisher(Bool, "navigation/localization_valid", 1)
        for name in ("laser_front", "laser_rear"):
            self.create_subscription(LaserScan, f"{name}/scan", lambda msg, key=name: self.scan(key, msg),
                                     qos_profile_sensor_data)
        self.create_subscription(Odometry, "odom", self.odometry, 10)
        self.create_subscription(OccupancyGrid, "/map", self.map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(.05, self.publish)
        self.create_timer(.20, self.check_lifecycle)

    def remember(self, name, header, valid):
        stamp = Time.from_msg(header.stamp).nanoseconds
        previous = self.seen.get(name)
        if not valid:
            self.seen.pop(name, None)
        elif stamp > 0 and (previous is None or stamp > previous[0]):
            self.seen[name] = (stamp, time.monotonic())

    def scan(self, name, msg):
        valid = (msg.header.frame_id == "eston_" + name
                 and sum(math.isfinite(value) and msg.range_min <= value <= msg.range_max
                         for value in msg.ranges) >= 8)
        self.remember(name, msg.header, valid)
        if self.rolling and valid and name in self.seen:
            queue = self.scans.setdefault(name, deque(maxlen=8))
            if not queue or self.scan_stamp(msg) > self.scan_stamp(queue[-1]):
                queue.append(msg)

    @staticmethod
    def scan_stamp(msg):
        return Time.from_msg(msg.header.stamp).nanoseconds * 1e-9

    def odometry(self, msg):
        self.remember("odom", msg.header,
                      msg.header.frame_id == "eston_odom" and msg.child_frame_id == "eston_base")

    def map(self, msg):
        info = msg.info
        valid = (msg.header.frame_id == "eston_map" and info.width > 0 and info.height > 0
                 and 0 in msg.data and len(msg.data) == info.width * info.height)
        self.remember("map", msg.header, valid)
        if not valid or self.exploration is None:
            return
        q, p = info.origin.orientation, info.origin.position
        if not .0499 < info.resolution < .0501 or abs(q.x)+abs(q.y)+abs(q.z)+abs(q.w-1.) > 1e-6:
            return
        source = np.asarray(msg.data, dtype=np.int8).reshape(info.height, info.width)
        side = 480
        if self.exploration_origin is None:
            half_span = side * info.resolution / 2
            self.exploration_origin = tuple(
                c + math.floor((-half_span-c)/info.resolution)*info.resolution for c in (p.x, p.y))
        fixed = project_cells(source, (p.x, p.y), info.resolution,
                              side=side, window_origin=self.exploration_origin)
        if self.rolling:
            fixed = self.merge_live_observations(fixed, self.exploration_origin, info.resolution, msg.header)
        self.exploration.publish(self.grid_message(msg.header, fixed, self.exploration_origin,
                                                   info.resolution))

    @staticmethod
    def grid_message(header, grid, origin, resolution):
        out = OccupancyGrid()
        out.header = header
        out.info.resolution = resolution
        out.info.width, out.info.height = grid.shape[1], grid.shape[0]
        out.info.origin.position.x, out.info.origin.position.y = origin
        out.info.origin.orientation.w = 1.
        out.data = grid.ravel().tolist()
        return out

    def merge_live_observations(self, grid, origin, resolution, header):
        if not all(self.recent(name, .25) for name in ("laser_front", "laser_rear")):
            return grid
        try:
            transform = self.tf.lookup_transform("eston_map", "eston_odom", Time()).transform
            center = self.tf.lookup_transform("eston_map", "eston_base", Time()).transform.translation
        except TransformException:
            return grid
        p, q = transform.translation, transform.rotation
        if not all(map(math.isfinite, (p.x,p.y,q.z,q.w,center.x,center.y))):
            return grid
        self.beam_history.set_alignment((p.x,p.y,2*math.atan2(q.z,q.w)))
        now = self.get_clock().now().nanoseconds * 1e-9
        for name, queue in self.scans.items():
            resolved = []
            for scan in reversed(queue):
                stamp = self.scan_stamp(scan)
                if not 0 <= now-stamp < .25:
                    continue
                try:
                    t = self.tf.lookup_transform("eston_map", scan.header.frame_id,
                                                 Time.from_msg(scan.header.stamp)).transform
                except TransformException:
                    continue
                p, q = t.translation, t.rotation
                if not all(map(math.isfinite, (p.x,p.y,q.z,q.w))):
                    continue
                distances = np.asarray(scan.ranges)
                distances = np.where((distances >= scan.range_min) & (distances <= scan.range_max),
                                     distances, np.nan)
                bearings = scan.angle_min + np.arange(distances.size)*scan.angle_increment
                resolved.append((stamp, ((p.x,p.y,2*math.atan2(q.z,q.w)),bearings,distances)))
                if len(resolved) == 3:
                    break
            for stamp, fan in reversed(resolved):
                self.beam_history.add(name, stamp, fan)
        fans = self.beam_history.current(now)
        # All recent endpoints take priority over supported free rays.
        for (x0,y0,heading), bearings, distances in fans:
            hits = np.isfinite(distances) & (distances >= .05) & (distances <= 4.)
            angles = bearings[hits] + heading
            x = np.floor((x0 + distances[hits]*np.cos(angles)-origin[0])/resolution).astype(int)
            y = np.floor((y0 + distances[hits]*np.sin(angles)-origin[1])/resolution).astype(int)
            inside = (0 <= x) & (x < grid.shape[1]) & (0 <= y) & (y < grid.shape[0])
            grid[y[inside],x[inside]] = 100
        position = (center.x, center.y)
        observed = mark_observed(grid, origin, resolution, fans, position)
        fine = fine_forward_grid(observed, origin, resolution, fans, position)
        if fine is not None:
            self.forward_map.publish(self.grid_message(header, *fine))
        return observed

    def recent(self, name, seconds):
        stamp, receipt = self.seen.get(name, (0, 0.))
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        return 0 <= age < seconds and time.monotonic() - receipt < seconds

    def localized(self):
        if not self.recent("odom", .30) or not self.recent("map", 3.):
            return False
        try:
            pose = self.tf.lookup_transform("eston_map", "eston_base", Time())
        except TransformException:
            return False
        age = (self.get_clock().now().nanoseconds - Time.from_msg(pose.header.stamp).nanoseconds) * 1e-9
        t, q = pose.transform.translation, pose.transform.rotation
        return (-.25 <= age < .30 and all(math.isfinite(v) for v in (t.x, t.y, q.z, q.w))
                and abs(q.z * q.z + q.w * q.w - 1.) < .01)

    def check_lifecycle(self):
        for name, client in self.lifecycle.items():
            previous = self.requests.get(name)
            if previous is not None and not previous.done():
                continue
            if previous is not None:
                response = previous.result()
                if response.current_state.id == State.PRIMARY_STATE_ACTIVE:
                    self.active_at[name] = time.monotonic()
                else:
                    self.active_at.pop(name, None)
            if client.service_is_ready():
                self.requests[name] = client.call_async(GetState.Request())
            else:
                self.active_at.pop(name, None)
                self.requests.pop(name, None)

    def publish(self):
        lifecycle_ready = all(time.monotonic() - self.active_at.get(name, 0.) < .6 for name in self.lifecycle)
        scans_ready = lifecycle_ready and all(self.recent(name, .25) for name in ("laser_front", "laser_rear"))
        self.perception.publish(Bool(data=scans_ready))
        self.localization.publish(Bool(data=scans_ready and self.localized()))


def main():
    rclpy.init()
    node = NavigationHealth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
