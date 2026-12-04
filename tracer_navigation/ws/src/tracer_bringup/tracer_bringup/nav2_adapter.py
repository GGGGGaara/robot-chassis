"""Persistent Navigate v0.1 server over Nav2; no drivers, subprocesses or velocity output."""
import json
import math
import signal
from pathlib import Path
import threading
import time
import uuid

import rclpy
from rclpy.action import ActionServer, ActionClient, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import Buffer, TransformListener
from classroom_interfaces.action import Navigate
from .navigation_core import GoalRegistry, arrival
from .frontier import Grid, ObservationHistory, observation_goals


class Nav2Adapter(Node):
    def __init__(self, **kwargs):
        super().__init__('navigation_task_server', **kwargs)
        self.enabled = bool(self.declare_parameter('enable_execution', False).value)
        source = self.declare_parameter('destinations_file', '').value
        map_sha = self.declare_parameter('reference_map_sha256', '').value
        document = json.loads(Path(source).read_text()) if source else {
            'frame_id':'map','units':'m','map_sha256':map_sha,'locations':{}}
        self.registry = GoalRegistry(document, map_sha)
        self.timeout = float(self.declare_parameter('mission_timeout_sec', 180.).value)
        self.stop_timeout = float(self.declare_parameter('stop_timeout_sec', 5.).value)
        self.ready_timeout = float(self.declare_parameter('ready_timeout_sec', 8.).value)
        if not all(math.isfinite(v) and .2 <= v <= 3600 for v in (self.timeout,self.stop_timeout,self.ready_timeout)):
            raise ValueError('Invalid task timeouts')
        self.output_dir = self.declare_parameter('report_directory', '').value
        self.backend_ns = self.declare_parameter('backend_namespace', '').value.rstrip('/')
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.require_command_owner = bool(self.declare_parameter('require_command_owner', True).value)
        self.platform = self.declare_parameter('evidence_platform', 'physical').value
        if self.platform not in ('physical','synthetic_ros','bag'):raise ValueError('Invalid evidence platform')
        self.declare_parameter('coordinate_request', '')
        self.explore = bool(self.declare_parameter('explore_unknown',False).value)
        self.explore_radius = float(self.declare_parameter('explore_footprint_radius_m',.58).value)
        if not .3<=self.explore_radius<=1.5:
            raise ValueError('Invalid exploration footprint radius')
        self.frontier_map = None
        self.lock = threading.RLock()
        self.busy=False; self.fault=False; self.closing=threading.Event()
        self.flags={}; self.safety=None; self.wheel=None; self.wheel_count=0; self.plan=[];self.plan_since=time.time()
        self.wheel_stamp_ns = -1
        self.command_stages={}
        self.modeling=None
        self.last_stop_evidence=None
        self.motion_started_at=None;self.wheel_history=[]
        self.current={'phase':'idle','active':False,'result':None,'startup':'waiting_for_live_data'}
        self.tf=Buffer(); self.listener=TransformListener(self.tf,self)
        for topic,key in (('/navigation/localization_valid','localization'),('/navigation/perception_valid','perception'),('/tracer/ready','driver')):
            self.create_subscription(Bool,self.backend_ns+topic,lambda msg,k=key:self.health(k,msg),10)
        self.create_subscription(String,self.backend_ns+'/navigation/safety_status',self.safety_update,10)
        self.create_subscription(Odometry,self.backend_ns+'/tracer/wheel_odom',self.wheel_update,10)
        self.create_subscription(NavPath,self.backend_ns+'/plan',self.plan_update,10)
        self.create_subscription(String,self.backend_ns+'/mapping/recorder_status',self.model_update,10)
        for topic in ('/cmd_vel_nav','/cmd_vel_smoothed','/cmd_vel_collision_checked'):
            from geometry_msgs.msg import Twist
            self.create_subscription(Twist,self.backend_ns+topic,lambda msg,t=topic:self.command_update(t,msg),10)
        group=ReentrantCallbackGroup()
        self.navigator=ActionClient(self,NavigateToPose,self.backend_ns+'/navigate_to_pose',callback_group=group)
        self.planner = None
        if self.explore:
            self.planner = ActionClient(self,ComputePathToPose,self.backend_ns+'/compute_path_to_pose',callback_group=group)
            self.create_subscription(OccupancyGrid,self.backend_ns+'/map',self.frontier_update,
                                     QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.arm=self.create_client(SetBool,self.backend_ns+'/navigation/arm',callback_group=group)
        self.server=ActionServer(self,Navigate,'navigation/navigate',execute_callback=self.execute,
            goal_callback=self.accept,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=group)
        self.publisher=self.create_publisher(String,'navigation/status',10)
        self.add_on_set_parameters_callback(self.register_coordinate)
        self.create_timer(.2,self.publish_status)

    def health(self,key,msg):
        with self.lock:self.flags[key]=(time.monotonic(),bool(msg.data))

    def safety_update(self,msg):
        try:
            value=json.loads(msg.data)
            if not isinstance(value,dict):return
            with self.lock:self.safety=(time.monotonic(),value)
        except (ValueError,TypeError):pass

    def wheel_update(self,msg):
        stamp_ns = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        values=[msg.twist.twist.linear.x,msg.twist.twist.angular.z]
        if msg.header.frame_id!='wheel_odom' or msg.child_frame_id!=self.base_frame or not 0 <= time.time()-stamp_ns*1e-9 <= .3 or not all(math.isfinite(v) for v in values):return
        with self.lock:
            if stamp_ns <= self.wheel_stamp_ns:
                return
            self.wheel_stamp_ns = stamp_ns
            self.wheel_count+=1;self.wheel=(time.monotonic(),*values,self.wheel_count)
            if self.motion_started_at is not None:
                self.wheel_history.append([self.wheel[0]-self.motion_started_at,*values,self.wheel_count])

    def command_update(self,topic,msg):
        values=[msg.linear.x,msg.angular.z]
        if all(math.isfinite(v) for v in values):
            with self.lock:self.command_stages[topic]=(time.monotonic(),*values)

    def model_update(self,msg):
        try:
            value=json.loads(msg.data)
            if isinstance(value,dict):
                with self.lock:self.modeling=(time.monotonic(),value)
        except (ValueError,TypeError):pass

    def plan_update(self,msg):
        if msg.header.frame_id!=self.map_frame:return
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if stamp<self.plan_since or not 0<=time.time()-stamp<=1.:return
        points=[[p.pose.position.x,p.pose.position.y] for p in msg.poses]
        if all(all(math.isfinite(v) for v in xy) for xy in points):
            with self.lock:self.plan=points

    def frontier_update(self,msg):
        info = msg.info
        pos, rotation = info.origin.position,info.origin.orientation
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if (msg.header.frame_id!=self.map_frame or not 0<=time.time()-stamp<=.45 or
                not all(math.isfinite(value) for value in (pos.x,pos.y,rotation.x,rotation.y,rotation.z,rotation.w)) or
                not .05<=info.resolution<=.20 or not 0<info.width*info.height<=250000 or
                len(msg.data)!=info.width*info.height or
                abs(rotation.x)+abs(rotation.y)+abs(rotation.z)+abs(rotation.w-1)>1e-6):
            return
        grid = Grid(info.width,info.height,info.resolution,(pos.x,pos.y),tuple(msg.data))
        with self.lock:
            if self.frontier_map is None or stamp>self.frontier_map[0]:
                self.frontier_map = (stamp,grid)

    def target_pose(self, stamped, pose):
        stamped.header.frame_id=self.map_frame
        stamped.header.stamp=self.get_clock().now().to_msg()
        stamped.pose.position.x,stamped.pose.position.y=pose[:2]
        stamped.pose.orientation.z=math.sin(pose[2]/2)
        stamped.pose.orientation.w=math.cos(pose[2]/2)

    def plan_reachable(self, handle, target, grid, deadline, max_length=None):
        self.check_mission(handle,deadline)
        request = ComputePathToPose.Goal()
        self.target_pose(request.goal,target)
        pending = self.planner.send_goal_async(request)
        try:
            plan_handle = self.wait(pending,1.5,handle,deadline)
        except (RuntimeError,TimeoutError):
            def cancel_late(future):
                try:
                    late = future.result()
                    if late and late.accepted:
                        late.cancel_goal_async()
                except Exception as error:
                    self.get_logger().warning(str(error))
            pending.add_done_callback(cancel_late)
            raise
        if not plan_handle.accepted:
            return False
        try:
            result = self.wait(plan_handle.get_result_async(),1.8,handle,deadline)
        except (RuntimeError,TimeoutError):
            plan_handle.cancel_goal_async()
            raise
        if result.status!=4 or result.result.path.header.frame_id!=self.map_frame:
            return False
        points = [(pose.pose.position.x,pose.pose.position.y) for pose in result.result.path.poses]
        if (not points or not all(math.isfinite(value) for point in points for value in point) or
                math.dist(points[-1],target[:2])>.15):
            return False
        if max_length is not None and sum(math.dist(a,b) for a,b in zip(points,points[1:]))>max_length:
            return False
        with self.lock:
            latest=self.frontier_map
        if not latest or not 0<=time.time()-latest[0]<=.45:
            raise RuntimeError('exploration_map_stale')
        current=latest[1]
        if current.geometry != grid.geometry:
            raise RuntimeError('exploration_map_geometry_changed')
        if self.count_publishers(self.backend_ns+'/map')!=1:
            raise RuntimeError('exploration_map_source_ambiguous')
        if current.value(target[:2])!=0 or not current.observed_path(points):
            return False
        if max_length is not None and not current.observed_footprint(target[:2],self.explore_radius):
            return False
        return grid.observed_path(points)

    def find_exploration_leg(self, handle, goal, visited, deadline, history, after, seek_view,
                             last_observation):
        view_deadline = min(deadline,time.monotonic()+2.5)
        while time.monotonic()<view_deadline:
            self.check_mission(handle,deadline)
            with self.lock:
                view = self.frontier_map
            if view and view[0]>after and 0<=time.time()-view[0]<=.45:
                break
            time.sleep(.04)
        else:
            self.check_mission(handle,deadline)
            raise RuntimeError('exploration_map_stale')
        self.phase(handle,'exploration_planning',active_waypoint=None)
        if self.count_publishers(self.backend_ns+'/map')!=1:
            raise RuntimeError('exploration_map_source_ambiguous')
        if not self.planner.server_is_ready():
            raise RuntimeError('exploration_planner_unavailable')
        _,grid = view
        pose = self.pose()
        gain = history.update(grid,pose[:2],self.explore_radius,
                              attempted=last_observation is not None and last_observation['nav2_status']==4)
        if last_observation is not None:
            last_observation['newly_observed_cells'] = gain
        target_value = grid.value(goal[:2])
        if target_value is None:
            raise RuntimeError('exploration_target_outside_map')
        if not seek_view and target_value==0 and self.plan_reachable(handle,goal,grid,deadline):
            return goal,True
        if history.empty_attempts>=2:
            raise RuntimeError('exploration_no_new_observations')
        if len(visited)>=8:
            raise RuntimeError('exploration_waypoint_limit')
        for waypoint in observation_goals(grid,pose,goal,self.explore_radius,visited,seen=history.seen):
            if self.plan_reachable(handle,waypoint,grid,deadline,max_length=2.8):
                return waypoint,False
        self.check_mission(handle,deadline)
        raise RuntimeError('no_safe_observation_waypoint')

    def pose(self):
        t=self.tf.lookup_transform(self.map_frame,self.base_frame,rclpy.time.Time())
        stamp=t.header.stamp.sec+t.header.stamp.nanosec*1e-9
        if not 0<=time.time()-stamp<=.5:raise RuntimeError('pose_stale')
        q=t.transform.rotation;p=t.transform.translation
        if not all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)) or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)>.01:
            raise RuntimeError('pose_invalid')
        return [p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]

    def readiness(self, executing=False):
        now=time.monotonic()
        with self.lock:
            flags=dict(self.flags);safety=self.safety;wheel=self.wheel
        if sum(name==self.get_name() and namespace==self.get_namespace() for name,namespace in self.get_node_names_and_namespaces())!=1:
            return 'duplicate_task_server'
        for key in ('localization','perception','driver'):
            stamp,valid=flags.get(key,(0.,False))
            if not valid or now-stamp>.5:return key+'_not_ready'
        if not safety or now-safety[0]>.5:return 'safety_status_stale'
        gate=safety[1]
        if gate.get('mode')!='hardware':return 'hardware_mode_required'
        if not wheel or now-wheel[0]>.3:return 'wheel_feedback_stale'
        if self.count_publishers(self.backend_ns+'/tracer/wheel_odom')!=1 or self.count_publishers(self.backend_ns+'/navigation/safety_status')!=1:
            return 'ambiguous_feedback_publishers'
        if self.require_command_owner and (self.count_publishers(self.backend_ns+'/tracer/cmd_vel')!=1 or self.count_publishers(self.backend_ns+'/tracer/ready')!=1):
            return 'ambiguous_hardware_ownership'
        if not self.navigator.server_is_ready() or not self.arm.service_is_ready():return 'backend_unavailable'
        if not executing and gate.get('armed'):return 'gate_already_armed'
        if executing and not gate.get('armed'):return 'gate_disarmed:'+gate.get('reason','unknown')
        try:self.pose()
        except Exception:return 'localization_pose_unavailable'
        return None

    def register_coordinate(self,parameters):
        if not parameters:return SetParametersResult(successful=True)
        if len(parameters)!=1 or parameters[0].name!='coordinate_request':
            return SetParametersResult(successful=False,reason='Runtime configuration is immutable')
        try:
            with self.lock:
                if self.busy or self.fault or self.closing.is_set():raise ValueError('Task server busy or latched')
                if not self.enabled:raise ValueError('Execution disabled')
                reason=self.readiness()
                if reason:raise ValueError(reason)
                result=self.registry.register(json.loads(parameters[0].value),self.pose())
                self.current['coordinate_registration']=result
            return SetParametersResult(successful=True,reason=json.dumps(result))
        except Exception as error:return SetParametersResult(successful=False,reason=str(error))

    def snapshot(self):
        with self.lock:result=dict(self.current);result['fault_latched']=self.fault
        result['enabled']=self.enabled;result['ready_reason']=self.readiness(executing=self.busy)
        try:result['pose']=self.pose();result['pose_fresh']=True
        except Exception:result['pose']=None;result['pose_fresh']=False
        result['map_sha256']=self.registry.map_sha
        result['exploration_enabled']=self.explore
        with self.lock:model=self.modeling
        result['modeling']=model[1] if model and time.monotonic()-model[0]<3. else {'status':'unavailable'}
        return result

    def publish_status(self):
        self.publisher.publish(String(data=json.dumps(self.snapshot(),allow_nan=False)))

    def accept(self,request):
        with self.lock:
            if self.busy or self.fault or self.closing.is_set() or not request.task_id.strip():return GoalResponse.REJECT
            self.busy=True
        return GoalResponse.ACCEPT

    def phase(self,handle,name,**extra):
        with self.lock:self.current.update(phase=name,**extra)
        handle.publish_feedback(Navigate.Feedback(phase=name))

    def check_mission(self,handle,deadline):
        if handle.is_cancel_requested or self.closing.is_set():
            raise RuntimeError('canceled')
        if time.monotonic()>=deadline:
            raise TimeoutError('mission_timeout')

    def wait(self,future,seconds,handle,deadline):
        end=time.monotonic()+seconds
        while True:
            self.check_mission(handle,deadline)
            if future.done():
                return future.result()
            if time.monotonic()>end:raise TimeoutError('backend_response_timeout')
            time.sleep(.01)

    def stop(self,nav_handle,result_future,send_future,arm_future):
        stop_started=time.monotonic();deadline=stop_started+self.stop_timeout
        stop_stamp_ns = time.time_ns()
        # Always request disarm, including a timed-out/canceled arm request.
        disarm=self.arm.call_async(SetBool.Request(data=False)) if self.arm.service_is_ready() else None
        cancellation=None
        stable_since=None;seen=set();observations=[]
        while time.monotonic()<deadline:
            if nav_handle is None and send_future is not None and send_future.done():
                nav_handle=send_future.result()
                if nav_handle.accepted:result_future=nav_handle.get_result_async()
            if nav_handle is not None and nav_handle.accepted and result_future is not None and not result_future.done() and cancellation is None:
                cancellation=nav_handle.cancel_goal_async()
            nav_ended=(send_future is None or (send_future.done() and
                (not send_future.result().accepted or (result_future is not None and result_future.done()))))
            arm_ended=arm_future is None or arm_future.done()
            disarmed=disarm is not None and disarm.done() and disarm.result().success
            with self.lock:
                gate=self.safety;wheel=self.wheel;wheel_stamp_ns=self.wheel_stamp_ns
            now=time.monotonic()
            valid=bool(disarmed and arm_ended and nav_ended and gate and gate[0]>=stop_started and now-gate[0]<.35 and
                gate[1].get('armed') is False and gate[1].get('linear')==0 and gate[1].get('angular')==0 and
                wheel and wheel_stamp_ns>=stop_stamp_ns and wheel[0]>=stop_started and
                now-wheel[0]<.3 and abs(wheel[1])<.01 and abs(wheel[2])<.02)
            if valid:
                if wheel[3] not in seen:observations.append([wheel[0]-stop_started,wheel[1],wheel[2],wheel[3]])
                seen.add(wheel[3]);stable_since=stable_since or now
                if len(seen)>=3 and now-stable_since>=.15:
                    self.last_stop_evidence={'confirmed':True,'source':self.backend_ns+'/tracer/wheel_odom',
                        'wheel_samples':observations,'stable_duration_s':now-stable_since,
                        'gate':gate[1],'disarm_response':True,'nav2_ended':True}
                    return True
            else:stable_since=None;seen.clear();observations.clear()
            time.sleep(.02)
        self.last_stop_evidence={'confirmed':False,'source':self.backend_ns+'/tracer/wheel_odom',
            'wheel_samples':observations,'gate':gate[1] if gate else None,
            'disarm_response':disarmed,'nav2_ended':nav_ended}
        return False

    def follow_leg(self,handle,waypoint,is_final,leg,report,start,deadline):
        self.check_mission(handle,deadline)
        reason=self.readiness()
        if reason:
            raise RuntimeError(reason)
        request=NavigateToPose.Goal()
        self.target_pose(request.pose,waypoint)
        self.phase(handle,'planning' if is_final else 'exploring',active_waypoint=waypoint)
        self.check_mission(handle,deadline)
        leg['send']=self.navigator.send_goal_async(request)
        report.update(motion_requested=True,stop_confirmed=False)
        nav_handle=self.wait(leg['send'],5.,handle,deadline)
        leg['handle']=nav_handle
        if not nav_handle.accepted:
            raise RuntimeError('nav2_goal_rejected')
        result=leg['result']=nav_handle.get_result_async()
        if result.done():
            return result.result().status,None
        reason=self.readiness()
        if reason:
            raise RuntimeError(reason)
        self.check_mission(handle,deadline)
        leg['arm']=self.arm.call_async(SetBool.Request(data=True))
        response=self.wait(leg['arm'],5.,handle,deadline)
        if not response.success:
            raise RuntimeError('arm_refused:'+response.message)
        armed_at=last_progress=time.monotonic()
        last_record=0.
        last_pose=self.pose()
        wheel_still=blocked_since=None
        phase='navigating' if is_final else 'exploring'
        self.phase(handle,phase)
        while not result.done():
            self.check_mission(handle,deadline)
            now=time.monotonic()
            reason=self.readiness(executing=now-armed_at>.5)
            if reason and reason!='gate_already_armed':
                raise RuntimeError(reason)
            pose=self.pose()
            if math.dist(pose[:2],last_pose[:2])>.05 or abs(math.atan2(
                    math.sin(pose[2]-last_pose[2]),math.cos(pose[2]-last_pose[2])))>.08:
                last_progress=now
                last_pose=pose
            if now-last_progress>45:
                raise RuntimeError('no_position_progress')
            with self.lock:
                gate=self.safety[1];wheel=self.wheel;stages=dict(self.command_stages)
            requested=abs(gate.get('linear',0))>.01 or abs(gate.get('angular',0))>.03
            still=wheel and abs(wheel[1])<.002 and abs(wheel[2])<.01
            if requested and still:
                wheel_still=wheel_still or now
                if now-wheel_still>3:
                    raise RuntimeError('commanded_motion_without_wheel_response')
            else:
                wheel_still=None
            waiting=gate.get('reason') in ('near_obstacle','live_unknown','live_obstacle')
            blocked_since=(blocked_since or now) if waiting else None
            if self.explore and blocked_since and now-blocked_since>3.:
                return None,'path_blocked:'+gate['reason']
            if now-last_record>=.1:
                report['trace'].append({'elapsed_s':now-start,'pose':pose,'wheel':[wheel[1],wheel[2]],
                    'linear_command_mps':gate.get('linear',0),'angular_command_rps':gate.get('angular',0),
                    'wheel_receive_id':wheel[3],
                    'command_stages':{k:{'age_s':now-v[0],'linear_mps':v[1],'angular_rps':v[2]} for k,v in stages.items()}})
                last_record=now
                desired='waiting_clearance' if waiting else phase
                if self.current['phase']!=desired:
                    self.phase(handle,desired)
            time.sleep(.02)
        self.check_mission(handle,deadline)
        return result.result().status,None

    def settle_leg(self,handle,leg,report):
        self.phase(handle,'stopping')
        self.last_stop_evidence=None
        try:
            report['stop_confirmed']=self.stop(leg.get('handle'),leg.get('result'),leg.get('send'),leg.get('arm'))
        except Exception as error:
            report['stop_confirmed']=False
            report['stop_error']=str(error)
        report['stop_evidence']=self.last_stop_evidence
        if report['stop_confirmed']:
            return True
        self.fault=True
        send=leg.get('send')
        if send is not None and not send.done():
            def cancel_late_goal(future):
                try:
                    late=future.result()
                    if late.accepted:
                        late.cancel_goal_async()
                except Exception as error:
                    self.get_logger().error('Late goal cancellation: '+str(error))
            send.add_done_callback(cancel_late_goal)
        return False

    def execute(self,handle):
        report={'run_id':uuid.uuid4().hex,'task_id':handle.request.task_id,'target_location':handle.request.target_location,
            'timestamp':time.time(),'success':False,'stop_confirmed':False,'trace':[],'map_sha256':self.registry.map_sha,
            'test_platform':self.platform}
        with self.lock:self.current={'active':True,'phase':'queued','run_id':report['run_id'],'task_id':report['task_id'],'result':None};self.plan=[];self.plan_since=report['timestamp'];self.last_stop_evidence=None;self.motion_started_at=None;self.wheel_history=[]
        leg={}
        failure=None
        start=time.monotonic()
        try:
            with self.lock:goal=self.registry.resolve(handle.request.target_location,handle.request.task_id)
            report['goal']=goal
            if not self.enabled:raise RuntimeError('execution_disabled')
            self.phase(handle,'waiting_ready')
            end=time.monotonic()+self.ready_timeout
            while True:
                if handle.is_cancel_requested or self.closing.is_set():raise RuntimeError('canceled')
                reason=self.readiness()
                if reason is None:break
                if time.monotonic()>end:raise RuntimeError(reason)
                time.sleep(.05)
            report['start']=self.pose()
            start=time.monotonic()
            deadline=start+self.timeout
            with self.lock:
                initial_wheel=self.wheel;self.motion_started_at=start
                self.wheel_history=[[0.,initial_wheel[1],initial_wheel[2],initial_wheel[3]]]
            report['trace'].append({'elapsed_s':0.,'pose':report['start'],'wheel':[initial_wheel[1],initial_wheel[2]]})
            visited=[]
            after=0.
            seek_view=False
            last_observation=None
            if self.explore:
                history=ObservationHistory()
                report['observation_legs']=[]
            while True:
                if self.explore:
                    self.phase(handle,'observing' if after else 'exploration_planning',active_waypoint=None)
                    target,is_final=self.find_exploration_leg(handle,goal,visited,deadline,history,after,
                                                              seek_view,last_observation)
                    last_observation=None
                else:
                    target,is_final=goal,True
                status,leg_error=self.follow_leg(handle,target,is_final,leg,report,start,deadline)
                if is_final and (status==4 or not self.explore):
                    report['nav2_status']=status
                    if status!=4:
                        raise RuntimeError('nav2_failed:'+str(status))
                    break
                if is_final:
                    replan={'goal':target,'nav2_status':status,'error':leg_error}
                    report.setdefault('exploration_replans',[]).append(replan)
                    stopped=self.settle_leg(handle,leg,report)
                    leg={}
                    replan.update(stop_confirmed=stopped,stop_evidence=report['stop_evidence'])
                    if not stopped:
                        raise RuntimeError('stop_unconfirmed:before_replan')
                    after=time.time()
                    seek_view=True
                    continue
                observation={'goal':target,'nav2_status':status,'error':leg_error}
                report['observation_legs'].append(observation)
                stopped=self.settle_leg(handle,leg,report)
                leg={}
                observation.update(stop_confirmed=stopped,stop_evidence=report['stop_evidence'])
                if not stopped:
                    raise RuntimeError('stop_unconfirmed:observation')
                visited.append(target)
                last_observation=observation
                after=time.time()
                seek_view=False
        except Exception as error:failure=str(error)
        finally:
            if leg and not self.settle_leg(handle,leg,report):
                failure='stop_unconfirmed:'+str(failure or 'arrival')
            # Verify the final pose after independent stop evidence has settled,
            # not against a TF sample racing Nav2's success notification.
            if failure is None and report.get('nav2_status')==4 and report['stop_confirmed']:
                self.phase(handle,'verifying_arrival')
                try:
                    report['final']=self.pose();ok,distance,yaw=arrival(report['final'],goal)
                    report.update(position_error_m=distance,yaw_error_rad=yaw)
                    with self.lock:final_wheel=self.wheel
                    report['trace'].append({'elapsed_s':time.monotonic()-start,'pose':report['final'],
                        'wheel':[final_wheel[1],final_wheel[2]]})
                    if not ok:failure='arrival_pose_outside_tolerance'
                except Exception as error:failure='arrival_pose_unavailable:'+str(error)
            if failure is None and handle.is_cancel_requested:failure='canceled'
            report['duration_s']=time.monotonic()-start
            with self.lock:report['path']=list(self.plan)
            report['planned_length_m']=sum(math.dist(a,b) for a,b in zip(report['path'],report['path'][1:])) if len(report['path'])>=2 else None
            if 'start' in report:report['straight_distance_m']=math.dist(report['start'][:2],report['goal'][:2])
            report['lio_travelled_m']=sum(math.dist(a['pose'][:2],b['pose'][:2]) for a,b in zip(report['trace'],report['trace'][1:]))
            with self.lock:report['wheel_trace']=list(self.wheel_history);self.motion_started_at=None
            pairs=list(zip(report['wheel_trace'],report['wheel_trace'][1:]))
            report['wheel_estimated_distance_m']=(sum((b[0]-a[0])*(abs(a[1])+abs(b[1]))*.5 for a,b in pairs)
                if pairs and all(0<b[0]-a[0]<=.3 for a,b in pairs) else None)
            report['distance_is_physical_measurement']=False
            report.setdefault('motion_requested',False)
            report['error']=failure
            report['success']=failure is None and report.get('nav2_status')==4 and report['stop_confirmed']
            canceled=failure=='canceled' and (not report['motion_requested'] or report['stop_confirmed'])
            report['action_status']=4 if report['success'] else 5 if canceled else 6
            if self.output_dir:
                try:
                    folder=Path(self.output_dir);folder.mkdir(parents=True,exist_ok=True)
                    path=folder/(report['run_id']+'.json');temp=path.with_suffix('.pending')
                    temp.write_text(json.dumps(report,indent=2));temp.replace(path)
                except OSError as error:report['audit_write_error']=str(error)
            message=json.dumps({k:v for k,v in report.items() if k not in ('trace','path','wheel_trace')})
            if report['success']:handle.succeed();phase='succeeded'
            elif canceled:handle.canceled();phase='canceled'
            else:handle.abort();phase='failed'
            with self.lock:
                self.busy=False;self.current.update(active=False,phase=phase,result=json.loads(message))
        return Navigate.Result(success=report['success'],message=message)


def main(args=None):
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO)
    node=Nav2Adapter();executor=MultiThreadedExecutor(num_threads=6);executor.add_node(node)
    signal.signal(signal.SIGINT,lambda *_:node.closing.set())
    signal.signal(signal.SIGTERM,lambda *_:node.closing.set())
    closing_since=None
    try:
        while rclpy.ok():
            if node.closing.is_set():
                closing_since=closing_since or time.monotonic()
                if not node.busy or time.monotonic()-closing_since>node.stop_timeout+6.:break
            executor.spin_once(timeout_sec=.05)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.closing.set();executor.shutdown(timeout_sec=node.stop_timeout+8.)
        node.server.destroy();node.navigator.destroy()
        if node.planner is not None:
            node.planner.destroy()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
