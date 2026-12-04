"""ROS domain 43 only. Fake Nav2, gate, TF and wheel data; never opens CAN or starts a driver."""
import json
import os
import tempfile
import threading
import time
import unittest
import uuid
import subprocess
import sys
import signal
from pathlib import Path
from http.server import ThreadingHTTPServer
from urllib.request import Request,urlopen
from urllib.error import HTTPError

import rclpy
from rclpy.action import ActionClient,ActionServer,CancelResponse,GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool,String
from std_srvs.srv import SetBool
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import TransformBroadcaster
from classroom_interfaces.action import Navigate
from tracer_bringup.nav2_adapter import Nav2Adapter
from coordinate_gateway import Gateway,make_handler


class FakeBackend(Node):
    def __init__(self,prefix,frame,explore=False):
        super().__init__('synthetic_backend_'+uuid.uuid4().hex[:8])
        self.mode='success';self.armed=False;self.active=False;self.pose=[0.,0.,0.];self.frame=frame
        self.started=0.;self.closed=False;self.goals=0
        self.arm_delay=0.;self.goal_delay=0.;self.arm_requested=False
        self.stopped_wheel_stamp = None
        self.flags={k:self.create_publisher(Bool,prefix+topic,10) for topic,k in (
            ('/navigation/localization_valid','localization'),('/navigation/perception_valid','perception'),('/tracer/ready','driver'))}
        self.safety=self.create_publisher(String,prefix+'/navigation/safety_status',10)
        self.wheel=self.create_publisher(Odometry,prefix+'/tracer/wheel_odom',10)
        self.tf=TransformBroadcaster(self)
        self.service=self.create_service(SetBool,prefix+'/navigation/arm',self.arm)
        self.server=ActionServer(self,NavigateToPose,prefix+'/navigate_to_pose',execute_callback=self.execute,
            goal_callback=self.accept_goal,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=ReentrantCallbackGroup())
        self.observation_map = None
        self.path_server = None
        self.clear_to = 1.55
        self.reveal_after_observation = True
        self.publish_map = True
        self.freeze_map_at_arrival = False
        self.requested_goals = []
        self.fake_plan_through_unknown = False
        self.start_pad_only = False
        self.plan_requests = 0
        self.block_first_leg = False
        self.last_grid_pub = 0.
        if explore:
            self.observation_map = self.create_publisher(OccupancyGrid,prefix+'/map',
                                   QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.path_server = ActionServer(self,ComputePathToPose,prefix+'/compute_path_to_pose',
                                            execute_callback=self.plan)
        self.create_timer(.02,self.tick)

    def arm(self,request,response):
        if request.data:self.arm_requested=True;time.sleep(self.arm_delay)
        self.armed=request.data;response.success=True;response.message='synthetic only';return response

    def accept_goal(self,_):
        time.sleep(self.goal_delay);return GoalResponse.ACCEPT

    def tick(self):
        for key,pub in self.flags.items():
            valid=not(key=='localization' and self.active and self.mode=='localization_loss' and time.monotonic()-self.started>.25)
            pub.publish(Bool(data=valid))
        blocked=self.block_first_leg and self.goals==1 and self.active
        self.safety.publish(String(data=json.dumps({'mode':'hardware','armed':self.armed,
            'reason':'live_unknown' if self.armed and blocked else 'ok' if self.armed else 'disarmed',
            'linear':.03 if self.active and self.armed and not blocked else 0.,'angular':0.})))
        stamp=self.get_clock().now().to_msg()
        wheel=Odometry();wheel.header.stamp=stamp;wheel.header.frame_id='wheel_odom';wheel.child_frame_id=self.frame
        if self.mode == 'repeated_stop_stamp' and self.arm_requested and not self.armed:
            if self.stopped_wheel_stamp is None:
                self.stopped_wheel_stamp = stamp
            wheel.header.stamp = self.stopped_wheel_stamp
        wheel.twist.twist.linear.x=.05 if self.active and self.armed and not blocked or self.mode=='wheel_stuck' else 0.
        self.wheel.publish(wheel)
        tf=TransformStamped();tf.header.stamp=stamp;tf.header.frame_id='map';tf.child_frame_id=self.frame
        tf.transform.translation.x=self.pose[0];tf.transform.translation.y=self.pose[1];tf.transform.rotation.w=1.
        self.tf.sendTransform(tf)
        if self.observation_map and self.publish_map and time.monotonic()-self.last_grid_pub>.05:
            self.last_grid_pub=time.monotonic()
            grid=OccupancyGrid()
            grid.header.frame_id='map'
            grid.header.stamp=stamp
            grid.info.width=65
            grid.info.height=30
            grid.info.resolution=.10
            grid.info.origin.position.x=-2.
            grid.info.origin.position.y=-1.5
            grid.info.origin.orientation.w=1.
            cutoff=3. if self.reveal_after_observation and self.pose[0]>.45 else self.clear_to
            def value(x,y):
                if self.start_pad_only:
                    return 0 if abs(x)<.32 and abs(y)<.30 else -1
                if self.fake_plan_through_unknown and .40<x<.65 and .69<y<.95:
                    return -1
                return 0 if x<cutoff else -1
            grid.data=[value(-2.+(x+.5)*.10,-1.5+(y+.5)*.10)
                       for y in range(grid.info.height) for x in range(grid.info.width)]
            self.observation_map.publish(grid)

    def plan(self,handle):
        self.plan_requests+=1
        goal=handle.request.goal.pose.position
        result=ComputePathToPose.Result()
        result.path.header.frame_id='map'
        for xy in (self.pose[:2],[goal.x,goal.y]):
            point=PoseStamped()
            point.header.frame_id='map'
            point.pose.position.x,point.pose.position.y=xy
            point.pose.orientation.w=1.
            result.path.poses.append(point)
        if self.fake_plan_through_unknown:
            detour=PoseStamped()
            detour.header.frame_id='map'
            detour.pose.position.x=.55
            detour.pose.position.y=.82
            detour.pose.orientation.w=1.
            result.path.poses.insert(1,detour)
        handle.succeed()
        return result

    def execute(self,handle):
        self.goals+=1;self.active=True;self.started=time.monotonic()
        target=handle.request.pose.pose.position
        self.requested_goals.append([target.x,target.y])
        while not self.closed:
            if handle.is_cancel_requested:
                self.active=False;handle.canceled();return NavigateToPose.Result()
            if (time.monotonic()-self.started>.4 and self.mode not in ('wait','localization_loss') and
                    not (self.block_first_leg and self.goals==1)):
                self.active=False
                if self.mode=='abort':handle.abort()
                else:
                    if self.mode!='wrong_pose':self.pose=[handle.request.pose.pose.position.x,handle.request.pose.pose.position.y,0.]
                    if self.freeze_map_at_arrival:
                        self.publish_map = False
                    handle.succeed()
                return NavigateToPose.Result()
            time.sleep(.01)
        self.active=False;handle.abort();return NavigateToPose.Result()


class PersistentTaskFixture:
    explore=False
    @classmethod
    def setUpClass(cls):
        if os.environ.get('ROS_DOMAIN_ID')!='43':raise unittest.SkipTest('Isolated domain 43 required')
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        if rclpy.ok():rclpy.shutdown()

    def setUp(self):
        uid=uuid.uuid4().hex[:8];self.prefix='/fake_'+uid;self.ns='/task2_'+uid
        self.folder=tempfile.TemporaryDirectory();self.addCleanup(self.folder.cleanup)
        source=self.folder.name+'/goals.json'
        with open(source,'w') as f:json.dump({'frame_id':'map','units':'m','map_sha256':'a'*64,
            'locations':{'A':[1.,0.,0.],'B':[2.,0.,0.]}},f)
        self.backend=FakeBackend(self.prefix,'base_'+uid,self.explore)
        overrides={'enable_execution':True,'destinations_file':source,'reference_map_sha256':'a'*64,
            'backend_namespace':self.prefix,'base_frame':'base_'+uid,'mission_timeout_sec':1.,
            'ready_timeout_sec':2.,'stop_timeout_sec':1.5,'require_command_owner':False,'evidence_platform':'synthetic_ros'}
        if self.explore:
            overrides.update(explore_unknown=True,mission_timeout_sec=6.)
        self.server=Nav2Adapter(namespace=self.ns,parameter_overrides=[Parameter(k,value=v) for k,v in overrides.items()])
        self.gateway=Gateway(self.ns)
        self.client_node=Node('task2_test_client_'+uid)
        self.client=ActionClient(self.client_node,Navigate,self.ns+'/navigation/navigate')
        self.executor=MultiThreadedExecutor(num_threads=10)
        for node in (self.backend,self.server,self.gateway,self.client_node):self.executor.add_node(node)
        self.thread=threading.Thread(target=self.executor.spin,daemon=True);self.thread.start()
        self.assertTrue(self.client.wait_for_server(timeout_sec=4))
        deadline=time.monotonic()+5
        while self.server.readiness() is not None and time.monotonic()<deadline:time.sleep(.05)
        self.assertIsNone(self.server.readiness())

    def tearDown(self):
        self.gateway.closed=True;self.gateway.cancel();self.server.closing.set();self.backend.closed=True
        end=time.monotonic()+3
        while self.server.busy and time.monotonic()<end:time.sleep(.02)
        self.executor.shutdown(timeout_sec=4);self.thread.join(timeout=5)
        for action in (self.client,self.gateway.action,self.server.server,self.server.navigator,self.backend.server):action.destroy()
        if self.server.planner is not None:self.server.planner.destroy()
        if self.backend.path_server is not None:self.backend.path_server.destroy()
        for node in (self.client_node,self.gateway,self.server,self.backend):node.destroy_node()

    @staticmethod
    def wait(future,seconds=8):
        end=time.monotonic()+seconds
        while not future.done() and time.monotonic()<end:time.sleep(.01)
        if not future.done():raise AssertionError('Future timed out')
        return future.result()

    def send(self,name='A'):
        handle=self.wait(self.client.send_goal_async(Navigate.Goal(task_id=uuid.uuid4().hex,target_location=name)))
        self.assertTrue(handle.accepted);return handle

    def result(self,handle,status,success):
        result=self.wait(handle.get_result_async());self.assertEqual(result.status,status,result.result.message)
        self.assertEqual(result.result.success,success)
        report=json.loads(result.result.message)
        self.assertEqual(report['test_platform'],'synthetic_ros')
        out=Path(os.environ.get('TRACER_SYNTHETIC_REPORTS',
                                Path(__file__).parent/'results/task2_offline_20261124/synthetic_runs'))
        out.mkdir(parents=True,exist_ok=True)
        (out/(report['run_id']+'.json')).write_text(json.dumps(report,indent=2))
        return report


class PersistentTaskTests(PersistentTaskFixture,unittest.TestCase):
    def test_two_named_targets_and_unknown(self):
        for name in ('A','B'):
            report=self.result(self.send(name),4,True)
            self.assertTrue(report['stop_confirmed']);self.assertAlmostEqual(report['position_error_m'],0.)
            self.assertGreaterEqual(len(report['stop_evidence']['wheel_samples']),3)
            self.assertAlmostEqual(report['lio_travelled_m'],1.)
        report=self.result(self.send('missing'),6,False)
        self.assertIn('unknown_target',report['error']);self.assertEqual(self.backend.goals,2)

    def test_nav2_success_without_arrival_fails(self):
        self.backend.mode='wrong_pose';report=self.result(self.send(),6,False)
        self.assertIn('arrival_pose',report['error']);self.assertTrue(report['stop_confirmed'])

    def test_unreachable_has_stop_evidence(self):
        self.backend.mode='abort';report=self.result(self.send(),6,False)
        self.assertIn('nav2_failed',report['error']);self.assertTrue(report['stop_confirmed'])

    def test_timeout_cancels_and_stops(self):
        self.backend.mode='wait';report=self.result(self.send(),6,False)
        self.assertIn('mission_timeout',report['error']);self.assertTrue(report['stop_confirmed'])

    def test_localization_loss_stops(self):
        self.backend.mode='localization_loss';report=self.result(self.send(),6,False)
        self.assertIn('localization_not_ready',report['error']);self.assertTrue(report['stop_confirmed'])

    def test_cancel_and_busy(self):
        self.backend.mode='wait';handle=self.send();time.sleep(.2)
        other=self.wait(self.client.send_goal_async(Navigate.Goal(task_id='other',target_location='B')))
        self.assertFalse(other.accepted)
        self.assertTrue(self.wait(handle.cancel_goal_async()).goals_canceling)
        self.assertTrue(self.result(handle,5,False)['stop_confirmed'])

    def test_unconfirmed_stop_latches_next_task(self):
        self.backend.mode='wheel_stuck';report=self.result(self.send(),6,False)
        self.assertFalse(report['stop_confirmed']);self.assertTrue(self.server.fault)
        other=self.wait(self.client.send_goal_async(Navigate.Goal(task_id='other',target_location='B')))
        self.assertFalse(other.accepted)

    def test_repeated_zero_feedback_cannot_confirm_stop(self):
        self.backend.mode='repeated_stop_stamp'
        report=self.result(self.send(),6,False)
        self.assertIn('stop_unconfirmed',report['error'])
        self.assertFalse(report['stop_confirmed'])
        self.assertTrue(self.server.fault)

    def test_http_coordinate_uses_existing_server(self):
        end=time.monotonic()+3
        while self.gateway.snapshot().get('ready_reason') and time.monotonic()<end:time.sleep(.05)
        http=ThreadingHTTPServer(('127.0.0.1',0),make_handler(self.gateway,0))
        thread=threading.Thread(target=http.serve_forever,daemon=True);thread.start()
        try:
            body=json.dumps({'live':True,'offset':[1.,0.],'map_sha256':'a'*64}).encode()
            try:
                with urlopen(Request('http://127.0.0.1:'+str(http.server_port)+'/navigate',data=body,headers={'Content-Type':'application/json'}),timeout=10) as response:
                    accepted=json.load(response)
            except HTTPError as error:self.fail(error.read().decode())
            self.assertTrue(accepted['accepted']);self.assertEqual(accepted['goal'],[1.,0.])
            end=time.monotonic()+6
            while (self.gateway.current is not None or self.server.busy) and time.monotonic()<end:time.sleep(.05)
            self.assertTrue(self.server.current['result']['success'])
            self.assertEqual(self.backend.goals,1)
            self.assertEqual(len(self.server.registry.temporary),0)
        finally:http.shutdown();http.server_close();thread.join(timeout=2)

    def test_command_ownership_is_required_in_production(self):
        self.server.require_command_owner=True
        self.assertEqual(self.server.readiness(),'ambiguous_hardware_ownership')
        self.assertEqual(self.backend.goals,0)

    def test_cancel_while_arm_response_pending(self):
        self.backend.mode='wait';self.backend.arm_delay=.3;handle=self.send()
        end=time.monotonic()+3
        while not self.backend.arm_requested and time.monotonic()<end:time.sleep(.01)
        self.assertTrue(self.backend.arm_requested)
        self.wait(handle.cancel_goal_async())
        self.assertTrue(self.result(handle,5,False)['stop_confirmed'])
        self.assertFalse(self.backend.armed)

    def test_cancel_while_nav2_acceptance_pending(self):
        self.backend.mode='wait';self.backend.goal_delay=.4;handle=self.send()
        time.sleep(.1);self.wait(handle.cancel_goal_async())
        self.assertTrue(self.result(handle,5,False)['stop_confirmed'])
        self.assertFalse(self.backend.armed)
        self.assertFalse(self.backend.arm_requested)

    def test_mission_deadline_while_nav2_acceptance_pending_never_arms(self):
        self.server.timeout = .2
        self.backend.goal_delay = .45
        report=self.result(self.send(),6,False)
        self.assertEqual(report['error'],'mission_timeout')
        self.assertTrue(report['stop_confirmed'])
        self.assertFalse(self.backend.arm_requested)

    def test_field_client_saves_receipt_and_cancels_own_goal(self):
        from task2_report import arrival_evidence_errors, stop_evidence_errors
        for target,cancel in (('A',False),('B',True),('missing',False)):
            self.backend.mode='wait' if cancel else 'success'
            path=Path(self.folder.name)/(target+'.json')
            command=[sys.executable,str(Path(__file__).parent/'task2_field_client.py'),
                '--target',target,'--namespace',self.ns,'--execute','--output',str(path)]
            if cancel:command+=['--cancel-after','.25']
            result=subprocess.run(command,capture_output=True,text=True,timeout=15)
            self.assertEqual(result.returncode,0 if target=='A' else 1,result.stderr+result.stdout)
            report=json.loads(path.read_text())
            self.assertEqual(report['test_platform'],'synthetic_ros')
            if target=='A':self.assertEqual(arrival_evidence_errors(report),[])
            elif cancel:
                self.assertEqual(report['action_status'],5)
                self.assertEqual(report['field_client']['cancel_reason'],'scheduled_cancel')
                self.assertEqual(stop_evidence_errors(report),[])
            else:self.assertIn('unknown_target',report['error'])

    def test_field_client_cancels_pending_backend_and_client_deadline(self):
        from task2_report import stop_evidence_errors
        self.backend.mode='wait';self.backend.goal_delay=.35
        for option,reason in (('--cancel-after','scheduled_cancel'),('--deadline','client_deadline')):
            path=Path(self.folder.name)/(reason+'.json')
            command=[sys.executable,str(Path(__file__).parent/'task2_field_client.py'),
                '--target','A','--namespace',self.ns,'--execute','--output',str(path),option,'.05']
            result=subprocess.run(command,capture_output=True,text=True,timeout=15)
            self.assertEqual(result.returncode,1,result.stderr+result.stdout)
            report=json.loads(path.read_text())
            self.assertEqual(report['action_status'],5,report)
            self.assertEqual(report['field_client']['cancel_reason'],reason)
            self.assertEqual(stop_evidence_errors(report),[])

    def test_field_client_sigint_waits_for_canceled_stop_receipt(self):
        from task2_report import stop_evidence_errors
        self.backend.mode='wait'
        path=Path(self.folder.name)/'signal.json'
        command=[sys.executable,str(Path(__file__).parent/'task2_field_client.py'),
            '--target','A','--namespace',self.ns,'--execute','--output',str(path)]
        process=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        try:
            end=time.monotonic()+6
            while not self.backend.active and process.poll() is None and time.monotonic()<end:time.sleep(.01)
            self.assertTrue(self.backend.active)
            process.send_signal(signal.SIGINT)
            stdout,stderr=process.communicate(timeout=15)
            self.assertEqual(process.returncode,1,stderr+stdout)
            report=json.loads(path.read_text())
            self.assertEqual(report['action_status'],5)
            self.assertEqual(report['field_client']['cancel_reason'],'signal')
            self.assertEqual(stop_evidence_errors(report),[])
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.communicate(timeout=25)


class ExplorationTaskTests(PersistentTaskFixture,unittest.TestCase):
    explore=True

    def test_observation_waypoint_reveals_then_reaches_original_target(self):
        report=self.result(self.send('B'),4,True)
        self.assertEqual(self.backend.goals,2)
        self.assertEqual(report['goal'],[2.,0.,0.])
        self.assertEqual(self.backend.requested_goals[-1],[2.,0.])
        self.assertLess(self.backend.requested_goals[0][0],1.55)
        self.assertEqual(len(report['observation_legs']),1)
        self.assertTrue(report['observation_legs'][0]['stop_confirmed'])
        self.assertGreaterEqual(len(report['observation_legs'][0]['stop_evidence']['wheel_samples']),3)
        self.assertGreater(report['observation_legs'][0]['newly_observed_cells'],0)
        self.assertTrue(report['stop_confirmed'])

    def test_repeated_observations_without_new_cells_finish_safely(self):
        self.backend.reveal_after_observation=False
        time.sleep(.18)
        report=self.result(self.send('B'),6,False)
        self.assertEqual(report['error'],'exploration_no_new_observations')
        self.assertEqual(self.backend.goals,2)
        self.assertEqual([leg['newly_observed_cells'] for leg in report['observation_legs']],[0,0])
        self.assertTrue(report['stop_confirmed'])

    def test_observation_requires_map_captured_after_stop(self):
        self.backend.freeze_map_at_arrival=True
        report=self.result(self.send('B'),6,False)
        self.assertEqual(report['error'],'exploration_map_stale')
        self.assertEqual(self.backend.goals,1)
        self.assertTrue(report['stop_confirmed'])

    def test_no_safe_observation_point_never_arms(self):
        self.backend.start_pad_only=True
        self.backend.reveal_after_observation=False
        time.sleep(.18)
        report=self.result(self.send('B'),6,False)
        self.assertEqual(report['error'],'no_safe_observation_waypoint')
        self.assertFalse(report['motion_requested'])
        self.assertFalse(self.backend.arm_requested)
        self.assertEqual(self.backend.goals,0)

    def test_path_through_unknown_is_rejected_even_if_planner_returns_success(self):
        self.backend.fake_plan_through_unknown=True
        time.sleep(.18)
        report=self.result(self.send('B'),6,False)
        self.assertEqual(report['error'],'no_safe_observation_waypoint')
        self.assertFalse(report['motion_requested'])
        self.assertFalse(self.backend.arm_requested)
        self.assertGreater(self.backend.plan_requests,0)

    def test_cancel_during_observation_does_not_dispatch_final_target(self):
        self.backend.mode='wait'
        handle=self.send('B')
        end=time.monotonic()+4
        while not (self.backend.active and self.backend.armed) and time.monotonic()<end:
            time.sleep(.02)
        self.assertTrue(self.backend.active and self.backend.armed)
        self.wait(handle.cancel_goal_async())
        report=self.result(handle,5,False)
        self.assertEqual(self.backend.goals,1)
        self.assertTrue(report['stop_confirmed'])
        self.assertFalse(self.backend.armed)

    def test_blocked_final_route_replans_via_observation_waypoint(self):
        self.backend.clear_to=2.35
        self.backend.block_first_leg=True
        time.sleep(.18)
        report=self.result(self.send('B'),4,True)
        self.assertEqual(self.backend.goals,3)
        self.assertEqual(self.backend.requested_goals[0],[2.,0.])
        self.assertNotEqual(self.backend.requested_goals[1],[2.,0.])
        self.assertEqual(self.backend.requested_goals[2],[2.,0.])
        self.assertEqual(report['exploration_replans'][0]['error'],'path_blocked:live_unknown')
        self.assertTrue(report['observation_legs'][0]['stop_confirmed'])


if __name__=='__main__':unittest.main()
