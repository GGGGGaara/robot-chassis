"""Persistent loopback HTTP/ROS gateway. A client only; never owns an Action server or velocity topic."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import signal
import threading
import time
import uuid
from io import BytesIO

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParametersAtomically
from std_msgs.msg import String
from classroom_interfaces.action import Navigate
from live_session import directory, load
from coordinate_geometry import distance_metrics


class Gateway(Node):
    def __init__(self,namespace='/classroom'):
        super().__init__('coordinate_http_gateway')
        self.lock=threading.RLock();self.state={'active':False,'enabled':False,'ready_reason':'task_server_unavailable','result':None}
        self.current=None;self.last_status=0.;self.closed=False
        prefix=namespace.rstrip('/')
        self.action=ActionClient(self,Navigate,prefix+'/navigation/navigate')
        self.registration=self.create_client(SetParametersAtomically,prefix+'/navigation_task_server/set_parameters_atomically')
        self.create_subscription(String,prefix+'/navigation/status',self.update,10)
        session = directory()
        self.session = load(session) if session else None
        self.live_map = None
        self.plan_lock = threading.Lock()
        self.planner = None
        if self.session:
            from nav_msgs.msg import OccupancyGrid
            from rclpy.qos import QoSProfile, DurabilityPolicy
            self.create_subscription(OccupancyGrid, '/map', self.map_update,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if self.declare_parameter('preview_planning', False).value and self.session:
            from nav2_msgs.action import ComputePathToPose
            self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')

    def map_update(self, msg):
        info = msg.info
        shape = (self.session['height'], self.session['width'])
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if (msg.header.frame_id != 'map' or (info.height, info.width) != shape or
                len(msg.data) != shape[0] * shape[1] or
                not 0 <= time.time() - stamp <= .5 or
                abs(info.resolution - self.session['resolution']) > 1e-6 or
                any(abs(a-b) > 1e-6 for a,b in zip(
                    (info.origin.position.x, info.origin.position.y), self.session['origin']))):
            return
        with self.lock:
            self.live_map = stamp, msg.data

    def map_png(self):
        import numpy as np
        from PIL import Image
        with self.lock:
            sample = self.live_map
        shape = (self.session['height'], self.session['width'])
        pixels = np.full((*shape, 3), [41, 50, 65], dtype=np.uint8)
        if sample and 0 <= time.time() - sample[0] <= .6:
            cells = np.asarray(sample[1], dtype=np.int8).reshape(shape)
            pixels[cells == 0] = [207, 225, 218]
            pixels[cells == 100] = [179, 107, 88]
        output = BytesIO()
        Image.fromarray(np.flipud(pixels)).save(output, format='PNG')
        return output.getvalue()

    def update(self,msg):
        try:
            state=json.loads(msg.data)
            if not isinstance(state,dict):return
            with self.lock:
                self.state=state;self.last_status=time.monotonic()
        except (ValueError,TypeError):pass

    def snapshot(self):
        with self.lock:
            state=dict(self.state)
            if time.monotonic()-self.last_status>1.:
                state.update(enabled=False,ready_reason='task_server_status_stale')
            if self.current is not None:
                state.update(active=True,task_id=self.current['task_id'])
            return state

    @staticmethod
    def wait(future,timeout=6.):
        end=time.monotonic()+timeout
        while not future.done():
            if time.monotonic()>end:raise TimeoutError('ROS response timeout')
            time.sleep(.01)
        return future.result()

    def plan(self, request):
        if self.planner is None:
            raise ValueError('实况路线检查仅在新场地预览模式可用')
        if not self.plan_lock.acquire(blocking=False):
            raise ValueError('正在检查另一条路线，请稍候')
        try:
            return self.compute_preview_route(request)
        finally:
            self.plan_lock.release()

    def compute_preview_route(self, request):
        from nav2_msgs.action import ComputePathToPose
        from action_msgs.msg import GoalStatus

        if not isinstance(request, dict) or request.get('map_sha256') != self.session['sha256']:
            raise ValueError('坐标必须属于当前建图会话')
        goal = request.get('goal')
        if (not isinstance(goal, list) or len(goal) != 2 or
                any(type(v) not in (int, float) or not math.isfinite(v) for v in goal)):
            raise ValueError('请输入两个有限的目标坐标')
        with self.lock:
            state = self.snapshot()
            sample = self.live_map
            if (self.closed or state.get('enabled') is not False or state.get('active') or
                    self.state.get('enabled') is not False or state.get('map_sha256') != self.session['sha256']):
                raise ValueError('等待新场地预览会话')
        if not state.get('pose_fresh') or not state.get('pose') or state['ready_reason'] == 'task_server_status_stale':
            raise ValueError('等待实时定位')
        if not sample or not 0 <= time.time()-sample[0] <= .6:
            raise ValueError('等待新鲜实时栅格')
        start = state['pose'][:2]
        if not .05 <= math.dist(start, goal) <= 15:
            raise ValueError('目标直线距离应为 0.05 至 15 米')
        col, row = (math.floor((p-o)/self.session['resolution'])
                    for p,o in zip(goal, self.session['origin']))
        if not (0 <= col < self.session['width'] and 0 <= row < self.session['height']):
            raise ValueError('目标超出本次建图范围')
        goal_cell = sample[1][row*self.session['width']+col]
        if goal_cell < 0:
            raise ValueError('目标落在雷达尚未确认的未知区域')
        if goal_cell >= 100:
            raise ValueError('目标落在实时障碍区域')
        if not self.planner.server_is_ready():
            raise ValueError('Nav2 规划器尚未就绪')

        command = ComputePathToPose.Goal()
        command.use_start = True
        stamp = self.get_clock().now().to_msg()
        yaw = math.atan2(goal[1]-start[1], goal[0]-start[0])
        for pose, xy, angle in ((command.start, start, state['pose'][2]), (command.goal, goal, yaw)):
            pose.header.frame_id = 'map'
            pose.header.stamp = stamp
            pose.pose.position.x, pose.pose.position.y = map(float,xy)
            pose.pose.orientation.z = math.sin(angle/2)
            pose.pose.orientation.w = math.cos(angle/2)
        pending = self.planner.send_goal_async(command)
        try:
            handle = self.wait(pending, 3.)
        except TimeoutError as error:
            def cancel_late(future):
                try:
                    late = future.result()
                    if late and late.accepted:
                        late.cancel_goal_async()
                except Exception:
                    self.get_logger().warning('Late plan acceptance could not be checked')
            pending.add_done_callback(cancel_late)
            raise ValueError('Nav2 未确认规划请求，稍后重试') from error
        if not handle.accepted:
            raise ValueError('Nav2 暂未接收规划请求，请等待就绪')
        try:
            response = self.wait(handle.get_result_async(), 4.)
        except TimeoutError as error:
            handle.cancel_goal_async()
            raise ValueError('Nav2 规划超时') from error
        points = [[p.pose.position.x,p.pose.position.y] for p in response.result.path.poses]
        if response.status != GoalStatus.STATUS_SUCCEEDED or len(points)<2:
            raise ValueError('Nav2 未找到连接起点与目标的实时路线')
        metrics = distance_metrics(start, goal, points)
        return {'points':points, 'start':start, 'goal':goal, 'valid':True,
                'route_kind':'nav2_preview', 'length_m':metrics['planned_length_m'], **metrics}

    def navigate(self,request):
        if not isinstance(request,dict) or type(request.get('live',True)) is not bool or not request.get('live',True):
            raise ValueError('Live coordinate JSON object required')
        with self.lock:
            state=self.snapshot()
            if self.closed or self.current is not None or state.get('active') or state.get('fault_latched'):
                raise ValueError('Task server busy or stop unconfirmed')
            if not state.get('enabled') or state.get('ready_reason'):
                raise ValueError(state.get('ready_reason') or 'Execution disabled')
            task_id=uuid.uuid4().hex
            job={'task_id':task_id,'handle':None,'send':None,'cancel_requested':False}
            self.current=job
        sent=False
        try:
            if not self.registration.wait_for_service(timeout_sec=2) or not self.action.wait_for_server(timeout_sec=2):
                raise RuntimeError('Persistent task server unavailable')
            registration={k:request[k] for k in ('offset','goal','yaw_rad','map_sha256') if k in request}
            registration.update(task_id=task_id,frame='map',units='m')
            parameter=Parameter(name='coordinate_request',value=ParameterValue(type=ParameterType.PARAMETER_STRING,string_value=json.dumps(registration,allow_nan=False)))
            response=self.wait(self.registration.call_async(SetParametersAtomically.Request(parameters=[parameter])))
            if not response.result.successful:raise ValueError(response.result.reason)
            # Humble's parameter service discards successful callback reasons.
            # Obtain the UUID-correlated frozen target from the status stream.
            end=time.monotonic()+3.;target=None
            while time.monotonic()<end:
                with self.lock:ack=self.state.get('coordinate_registration',{})
                if ack.get('task_id')==task_id:target=ack;break
                time.sleep(.01)
            if target is None:raise RuntimeError('Coordinate registration acknowledgment missing')
            send=self.action.send_goal_async(Navigate.Goal(task_id=task_id,target_location=target['name']))
            job['send']=send;sent=True
            # The completion callback owns cleanup even if the HTTP connection times out.
            send.add_done_callback(lambda future:self.accepted(job,future))
            handle=self.wait(send)
            if not handle.accepted:raise ValueError('Navigation request rejected')
            return {'accepted':True,'task_id':task_id,'goal':target['goal'][:2],
                    'start':target['start'],'frame':'map','message':'已提交常驻任务二 Navigate 服务'}
        finally:
            if not sent:
                with self.lock:
                    if self.current is job:self.current=None

    def accepted(self,job,future):
        try:
            handle=future.result()
            with self.lock:
                job['handle']=handle
                cancel=job['cancel_requested'] or self.closed
            if not handle.accepted:
                with self.lock:
                    if self.current is job:self.current=None
                return
            if cancel:handle.cancel_goal_async()
            handle.get_result_async().add_done_callback(lambda result:self.completed(job,result))
        except Exception:
            # Unknown acceptance must retain the slot; status/stop needs inspection.
            with self.lock:self.state.update(fault_latched=True,ready_reason='acceptance_unconfirmed')

    def completed(self,job,future):
        try:
            value=future.result();report=json.loads(value.result.message)
            report['action_status']=value.status
            report['success']=bool(value.status==4 and value.result.success and report.get('stop_confirmed'))
            with self.lock:
                self.state.update(result=report,active=False,phase='succeeded' if report['success'] else 'canceled' if value.status==5 else 'failed')
                if self.current is job:self.current=None
        except Exception:
            with self.lock:self.state.update(fault_latched=True,ready_reason='result_unconfirmed')

    def cancel(self):
        with self.lock:
            job=self.current
            if job is not None:
                job['cancel_requested']=True
                if job['handle'] is not None and job['handle'].accepted:job['handle'].cancel_goal_async()
        return {'message':'已请求取消当前坐标任务；等待任务结束及停车确认'}


def make_handler(node,port):
    class Handler(BaseHTTPRequestHandler):
        def send(self,value,status=200,mime='application/json; charset=utf-8'):
            raw=value if isinstance(value, bytes) else json.dumps(value,ensure_ascii=False,allow_nan=False).encode()
            self.send_response(status);self.send_header('Content-Type',mime)
            self.send_header('Content-Length',str(len(raw)));self.send_header('Cache-Control','no-store')
            self.end_headers();self.wfile.write(raw)
        def do_GET(self):
            if self.path=='/state':self.send(node.snapshot())
            elif self.path=='/map.png' and node.session:self.send(node.map_png(),mime='image/png')
            else:self.send({'error':'Not found'},404)
        def do_POST(self):
            if self.headers.get('Origin') not in (None,f'http://localhost:{port}',f'http://127.0.0.1:{port}'):
                self.send({'error':'Origin rejected'},403);return
            if self.path not in ('/navigate','/cancel','/plan'):self.send({'error':'Not found'},404);return
            try:
                size=int(self.headers.get('Content-Length','0'))
                if not 0<size<4096:raise ValueError('Invalid request size')
                request=json.loads(self.rfile.read(size))
                actions={'/navigate':node.navigate,'/cancel':lambda _:node.cancel(),'/plan':node.plan}
                self.send(actions[self.path](request))
            except (ValueError,TypeError,KeyError,RuntimeError,TimeoutError) as error:self.send({'error':str(error)},400)
        def log_message(self,*_):pass
    return Handler


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--port',type=int,default=9881)
    parser.add_argument('--namespace',default='/classroom');args,ros_args=parser.parse_known_args()
    rclpy.init(args=ros_args,signal_handler_options=SignalHandlerOptions.NO)
    def interrupted(*_):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupted)
    node=Gateway(args.namespace);executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
    server=ThreadingHTTPServer(('127.0.0.1',args.port),make_handler(node,args.port))
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:
        with node.lock:node.closed=True
        node.cancel();end=time.monotonic()+8.
        while node.current is not None and time.monotonic()<end:time.sleep(.05)
        server.server_close();executor.shutdown(timeout_sec=2.);thread.join(timeout=3.)
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
