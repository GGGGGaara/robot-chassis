"""Offline ROS message integration. No ROS graph, TCP connections or commands."""
import sys
import threading
import time
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from eston_robot.nav_health import NavigationHealth
from eston_robot.exploration_grid import BeamHistory
from tracer_bringup.nav2_adapter import Nav2Adapter
from tracer_bringup.frontier import ObservationHistory


class Replay(NavigationHealth):
    def __init__(self):
        self.rolling = False
        self.seen, self.scans = {}, {}
        self.beam_history = BeamHistory()
        self.exploration_origin = None
        self.tf = MagicMock()
        self.tf.lookup_transform.return_value = TransformStamped()
        self.exploration = MagicMock()
        self.adapter = MagicMock(map_frame="eston_map", backend_ns="/eston",
                                 lock=threading.Lock(), frontier_map=None, explore_radius=.58)
        self.adapter.pose.return_value = (0., 0., 0.)
        self.adapter.count_publishers.return_value = 1
        self.adapter.planner.server_is_ready.return_value = True
        self.adapter.plan_reachable.side_effect = lambda h,g,m,d,**kw: m.observed_path([(0.,0.),g[:2]])
        self.exploration.publish.side_effect = lambda msg: Nav2Adapter.frontier_update(self.adapter,msg)

    def get_clock(self):
        return self

    def now(self):
        return Time(nanoseconds=time.time_ns())

    def feed(self, data, distance=6., rear=True):
        msg = OccupancyGrid()
        msg.header.frame_id = "eston_map"
        msg.header.stamp = self.now().to_msg()
        msg.info.width = msg.info.height = 80
        msg.info.resolution = .05
        msg.info.origin.position.x = msg.info.origin.position.y = -2.
        msg.info.origin.orientation.w = 1.
        msg.data = data.astype(np.int8).ravel().tolist()
        for name in (["laser_front","laser_rear"] if rear else ["laser_front"]):
            scan = LaserScan(range_min=.05,range_max=8.,ranges=[distance if name=="laser_front" else 6.]*10)
            scan.header.frame_id = "eston_"+name
            scan.header.stamp = msg.header.stamp
            self.scan(name,scan)
        self.map(msg)
        return self.adapter.frontier_map

    def leg(self, history, after=0.):
        return Nav2Adapter.find_exploration_leg(self.adapter,None,(1.8,0.,0.),[],
            time.monotonic()+8,history,after,False,None)


def main(folder):
    free = np.zeros((80,80),dtype=np.int8)
    assert Replay().feed(free,rear=False) is None
    sim = Replay()
    _, grid = sim.feed(free,1.36)
    assert not grid.observed_path([(0.,0.),(1.8,0.)])
    partial = free.copy()
    partial[:,71:] = -1
    for label in ("clear","residual"):
        sim = Replay()
        history = ObservationHistory()
        source = partial.copy()
        if label == "residual":
            # Six residual ROI cells measured on 2026-12-15 (row, column).
            if folder is None:
                for row, col in ((40,68),(41,68),(42,67),(42,68),(43,67),(44,68)):
                    source[row,col] = 100
            else:
                source[np.load(folder/"slam-after.npy")>0] = 100
        stamp, grid = sim.feed(source)
        start = time.monotonic()
        point, final = sim.leg(history)
        print(label,point,round(time.monotonic()-start,3),"s",flush=True)
        assert not final and grid.observed_footprint(point[:2],.58)
        if label == "clear":
            sim.feed(free)
            assert sim.leg(history,stamp) == ((1.8,0.,0.),True)
        else:
            assert not grid.observed_path([(0.,0.),(1.8,0.)])


if __name__=="__main__":
    main(Path(sys.argv[1]) if len(sys.argv)>1 else None)
