"""Real ROS IPC + HTTP, synthetic Nav2 in a separate process; domain 43 only."""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time
import unittest
import uuid
from http.server import ThreadingHTTPServer
from urllib.request import Request,urlopen

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from tracer_bringup.nav2_adapter import Nav2Adapter
from coordinate_gateway import Gateway,make_handler


class CrossProcessTests(unittest.TestCase):
    def test_process_entrypoints_preview_and_clean_shutdown(self):
        if os.environ.get('ROS_DOMAIN_ID')!='43':self.skipTest('Isolated domain 43 required')
        root=Path(__file__).parent;out=root/'results/task2_offline_20261124';out.mkdir(parents=True,exist_ok=True)
        namespace='/entry_'+uuid.uuid4().hex[:8]
        with socket.socket() as listener:
            listener.bind(('127.0.0.1',0));port=listener.getsockname()[1]
        children=[]
        with (out/'entrypoints.log').open('w') as log:
            try:
                adapter = Path(get_package_prefix('tracer_bringup')) / 'lib/tracer_bringup/nav2_adapter'
                children.append(subprocess.Popen([str(adapter),
                    '--ros-args','-r','__ns:='+namespace,'-p','reference_map_sha256:='+'a'*64,
                    '-p','enable_execution:=false','-p','evidence_platform:=synthetic_ros'],stdout=log,stderr=subprocess.STDOUT))
                children.append(subprocess.Popen([sys.executable,str(root/'coordinate_gateway.py'),'--port',str(port),
                    '--namespace',namespace,'--ros-args','-r','__node:=offline_gateway_smoke'],stdout=log,stderr=subprocess.STDOUT))
                end=time.monotonic()+10;state=None
                while time.monotonic()<end:
                    self.assertTrue(all(child.poll() is None for child in children),'Entry point exited; inspect log')
                    try:
                        with urlopen('http://127.0.0.1:'+str(port)+'/state',timeout=.5) as response:state=json.load(response)
                        if state.get('ready_reason')!='task_server_status_stale':break
                    except OSError:pass
                    time.sleep(.1)
                self.assertIsNotNone(state);self.assertFalse(state['enabled']);self.assertFalse(state['active'])
                for child in reversed(children):child.send_signal(signal.SIGINT)
                for child in children:self.assertEqual(child.wait(timeout=8),0)
            finally:
                for child in children:
                    if child.poll() is None:
                        child.send_signal(signal.SIGINT)
                        try:child.wait(timeout=8)
                        except subprocess.TimeoutExpired:child.kill();child.wait(timeout=2)  # execution-disabled fixture only

    def test_http_to_persistent_server_to_external_nav2_and_stop(self):
        if os.environ.get('ROS_DOMAIN_ID')!='43':self.skipTest('Isolated domain 43 required')
        root=Path(__file__).parent;out=root/'results/task2_offline_20261124';out.mkdir(parents=True,exist_ok=True)
        uid=uuid.uuid4().hex[:8];prefix='/fake_'+uid;ns='/task2_'+uid;frame='base_'+uid
        rclpy.init();server=None;gateway=None;executor=None;thread=None;child=None;http=None;http_thread=None
        log=(out/'cross_process_backend.log').open('w')
        try:
            child=subprocess.Popen([sys.executable,str(root/'synthetic_nav2_backend.py'),'--prefix',prefix,'--frame',frame],stdout=log,stderr=subprocess.STDOUT)
            values={'enable_execution':True,'reference_map_sha256':'a'*64,'backend_namespace':prefix,
                'base_frame':frame,'require_command_owner':False,'evidence_platform':'synthetic_ros','mission_timeout_sec':5.}
            server=Nav2Adapter(namespace=ns,parameter_overrides=[Parameter(k,value=v) for k,v in values.items()])
            gateway=Gateway(ns);executor=MultiThreadedExecutor(num_threads=8)
            executor.add_node(server);executor.add_node(gateway)
            thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
            end=time.monotonic()+12
            while (server.readiness() is not None or gateway.snapshot().get('ready_reason')) and time.monotonic()<end:
                self.assertIsNone(child.poll(),'Synthetic backend exited; inspect log');time.sleep(.05)
            self.assertIsNone(server.readiness())
            http=ThreadingHTTPServer(('127.0.0.1',0),make_handler(gateway,0))
            http_thread=threading.Thread(target=http.serve_forever,daemon=True);http_thread.start()
            body=json.dumps({'live':True,'offset':[1.,0.],'map_sha256':'a'*64}).encode()
            with urlopen(Request('http://127.0.0.1:'+str(http.server_port)+'/navigate',data=body,headers={'Content-Type':'application/json'}),timeout=12) as response:
                accepted=json.load(response)
            self.assertTrue(accepted['accepted'])
            end=time.monotonic()+10
            while (gateway.current is not None or server.busy) and time.monotonic()<end:time.sleep(.05)
            report=server.current.get('result') or {}
            self.assertTrue(report.get('success'),report);self.assertTrue(report['stop_confirmed'])
            self.assertEqual(report['test_platform'],'synthetic_ros')
            self.assertEqual(server.count_publishers(prefix+'/tracer/cmd_vel'),0)
            (out/'cross_process_result.json').write_text(json.dumps({'passed':True,'physical_hardware_started':False,'report':report},indent=2))
        finally:
            if gateway:gateway.closed=True;gateway.cancel()
            if server:server.closing.set()
            if http:http.shutdown();http.server_close()
            if http_thread:http_thread.join(timeout=2)
            if executor:executor.shutdown(timeout_sec=8)
            if thread:thread.join(timeout=3)
            if child and child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:child.wait(timeout=6)
                except subprocess.TimeoutExpired:child.kill();child.wait(timeout=2)  # fake process only
            log.close()
            if gateway:gateway.action.destroy();gateway.destroy_node()
            if server:server.server.destroy();server.navigator.destroy();server.destroy_node()
            if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':unittest.main()
