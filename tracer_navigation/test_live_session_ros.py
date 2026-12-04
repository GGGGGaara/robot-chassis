"""Humble/Nav2, fresh-map raster and preview gate against an ideal synthetic room."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from std_srvs.srv import SetBool

from common import ROOT
from test_floor_ros import FloorProbe


def run():
    node = FloorProbe()
    node.command_on = False
    node.destroy_publisher(node.command)
    navigator = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    worker = threading.Thread(target=executor.spin, daemon=True)
    worker.start()
    result = {'platform':'synthetic_ros','domain':43,'checks':{}}
    checks = result['checks']

    def arm(enabled):
        response = node.await_future(node.arm.call_async(SetBool.Request(data=enabled)), 5)
        assert response.success, response.message

    def send(distance):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        heading = node.heading
        start = node.position.copy()
        target = start + distance * np.array([math.cos(heading), math.sin(heading)])
        goal.pose.pose.position.x, goal.pose.pose.position.y = map(float,target)
        goal.pose.pose.orientation.z = math.sin(heading/2)
        goal.pose.pose.orientation.w = math.cos(heading/2)
        handle = node.await_future(navigator.send_goal_async(goal), 6)
        assert handle.accepted, 'Nav2 rejected the simulated target'
        return handle, target, heading, start

    try:
        node.until(lambda:node.live is not None and node.safety and navigator.server_is_ready() and
                   node.arm.service_is_ready(), 25)
        for name in ('planner_server','controller_server','bt_navigator','collision_monitor'):
            state = node.create_client(GetState, f'/{name}/get_state')
            assert state.wait_for_service(timeout_sec=4), name
            end = time.monotonic()+10
            while time.monotonic()<end:
                message = node.await_future(state.call_async(GetState.Request()), 2)
                if message.current_state.id==State.PRIMARY_STATE_ACTIVE:
                    break
                node.wait(.15)
            else:
                raise TimeoutError(f'{name} never reached active')
            node.destroy_client(state)
        assert node.safety['mode'] == 'dry-run'
        topics = ('/tracer/cmd_vel','/tracer/ready','/navigation/reference_map')
        assert all(node.count_publishers(topic)==0 for topic in topics), 'Unexpected physical or reference publisher'
        checks['preview_only_and_no_reference_map'] = True
        node.simulating = True
        arm(True)
        h1, target, heading, initial = send(.60)
        arrival = node.await_future(h1.get_result_async(), 42)
        node.wait(.5)
        observed = node.position.copy()
        error_m = float(np.linalg.norm(observed-target))
        error_rad = abs(math.atan2(math.sin(node.heading-heading),math.cos(node.heading-heading)))
        result['arrival'] = {'action_status':arrival.status,'target_distance_m':.6,
                             'displacement_m':float(np.linalg.norm(observed-initial)),
                             'position_error_m':error_m,'heading_error_rad':error_rad,
                             'final_preview_command':list(node.sim_command)}
        assert arrival.status==4 and error_m<=.20 and error_rad<=.15
        checks['closed_loop_arrival'] = True
        assert max(map(abs,node.sim_command))<.001
        checks['zero_preview_output_at_arrival'] = True

        h2, _, _, _ = send(.7)
        node.until(lambda:node.safety and node.safety['linear']>.005, 14)
        loss_time = time.monotonic()
        node.cloud_on = False
        node.until(lambda:node.safety['linear']==0 and node.safety['angular']==0 and
                   node.safety['reason'] in ('unhealthy_inputs','perception_timeout','live_grid_stale','live_unknown'), 2)
        result['perception_loss'] = {'zero_output_after_s':time.monotonic()-loss_time,
                                     'gate_reason':node.safety['reason']}
        checks['perception_loss_stops_preview'] = True
        node.await_future(h2.cancel_goal_async(), 5)
        stopped = node.await_future(h2.get_result_async(), 7)
        arm(False)
        result['perception_loss']['nav2_status_after_cancel'] = stopped.status
        checks['nav2_ended_and_gate_disarmed'] = stopped.status in (5,6)
        assert checks['nav2_ended_and_gate_disarmed']
        result['passed'] = True
    except Exception as error:
        result.update(passed=False,error=repr(error),last_safety=node.safety,
                      recent_map_status=node.map_status,position=node.position.tolist())
    finally:
        executor.shutdown(timeout_sec=3)
        worker.join(timeout=3)
        navigator.destroy()
        node.destroy_node()
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '43' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        parser.error('isolated ROS domain 43 with localhost-only transport required')
    args.output.mkdir(parents=True,exist_ok=False)
    with tempfile.TemporaryDirectory(prefix='task2_live_room_') as session:
        env = dict(os.environ, TRACER_LIVE_SESSION_DIR=session,
                   TRACER_STATIC_MAP_LCM=session+'/deliberately_missing.lcm')
        subprocess.run([sys.executable,str(ROOT/'generate_config.py')],env=env,check=True)
        with (args.output/'launch.log').open('w') as log:
            rclpy.init()
            launch = subprocess.Popen(['ros2','launch',str(ROOT/'navigation.launch.py'),'bridge:=false',
                                       'enable_drive:=false'],env=env,stdout=log,stderr=subprocess.STDOUT,
                                      start_new_session=True)
            try:
                result=run()
                (args.output/'result.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
                print(json.dumps(result,indent=2),flush=True)
            finally:
                if launch.poll() is None:
                    os.killpg(launch.pid,signal.SIGINT)
                    try:
                        launch.wait(timeout=18)
                    except subprocess.TimeoutExpired:
                        os.killpg(launch.pid,signal.SIGTERM)
                        launch.wait(timeout=8)
                rclpy.shutdown()
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
