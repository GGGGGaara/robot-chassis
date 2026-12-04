"""Capture fresh stationary ROS lidar samples and save a preview-only mount estimate."""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

from common import cloud_xyz, settings
from floor_mount_fit import estimate_preview_mount, validated_mount


def sample(node):
    frames = []
    stamps = set()
    poses = []
    safety = None

    def update_safety(msg):
        nonlocal safety
        safety = json.loads(msg.data)

    def update_pose(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if not 0 <= time.time()-stamp <= .35:
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        poses.append([p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))])

    def update_cloud(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if (msg.header.frame_id=='mid360_link' and stamp not in stamps and
                0 <= time.time()-stamp <= .35 and len(frames)<45):
            stamps.add(stamp)
            frames.append(cloud_xyz(msg))

    node.create_subscription(String,'/navigation/safety_status',update_safety,10)
    node.create_subscription(Odometry,'/lio/odom',update_pose,10)
    node.create_subscription(PointCloud2,'/lidar/points',update_cloud,qos_profile_sensor_data)
    end = time.monotonic()+6
    while time.monotonic()<end and len(frames)<45:
        rclpy.spin_once(node,timeout_sec=.1)
    if (not safety or safety.get('mode')!='dry-run' or safety.get('armed') is not False or
            node.count_publishers('/tracer/cmd_vel')!=0):
        raise RuntimeError('Mount estimation requires idle, disarmed preview')
    if len(poses)<12 or not np.isfinite(poses).all():
        raise RuntimeError('Not enough fresh stationary odometry')
    pose0 = np.asarray(poses[0])
    delta = np.asarray(poses)-pose0
    drift = float(np.max(np.linalg.norm(delta[:,:2],axis=1)))
    yaw_drift = float(np.max(np.abs(np.arctan2(np.sin(delta[:,2]),np.cos(delta[:,2])))))
    if drift>.025 or yaw_drift>.035:
        raise RuntimeError('Stationary estimation rejected: robot moved or odometry drifted')
    return frames, drift, yaw_drift


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--sensor-x-m',type=float,help='Measured lidar position relative to chassis center')
    parser.add_argument('--measured-height-m',type=float,help='Physical measurement for comparison')
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Choose a new output file')
    measured = args.measured_height_m
    if measured is not None and (not math.isfinite(measured) or not .10<=measured<=1.5):
        parser.error('Height must be finite and between 0.10 and 1.5 m')
    rclpy.init()
    node = rclpy.create_node('stationary_lidar_floor_fit')
    try:
        frames, drift, yaw_drift = sample(node)
        document = estimate_preview_mount(frames, settings(), args.sensor_x_m)
        validated_mount(document)
        document.update(captured_at=datetime.now().astimezone().isoformat(),
                        replay_platform='physical_stationary_preview',
                        motion_commands_sent=False,
                        odom_max_drift_m=drift, odom_max_yaw_drift_rad=yaw_drift,
                        measured_height_m=measured,
                        measured_minus_fitted_height_m=measured-document['mount']['z_m'] if measured is not None else None)
        args.output.parent.mkdir(parents=True,exist_ok=True)
        with args.output.open('x',encoding='utf-8') as stream:
            json.dump(document,stream,indent=2)
        print(json.dumps(document,indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
