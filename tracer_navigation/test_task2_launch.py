"""Construct launch actions and inspect event scope; never execute a process."""
import importlib.util
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from common import ROOT
from launch.actions import RegisterEventHandler,EmitEvent
from launch import LaunchContext
from launch.events.process import ProcessExited
from launch.events import Shutdown


class Task2Launch(unittest.TestCase):
    def test_optional_recorder_does_not_shutdown_but_critical_mapping_does(self):
        spec=importlib.util.spec_from_file_location('task2_system_launch',ROOT/'ws/src/tracer_bringup/launch/system.launch.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        values={'project_root':str(ROOT),'start_backend':'false','navigation':'true','enable_drive':'false','task2':'true','task2_web':'true','output_dir':'/tmp/not_executed'}
        class Argument:
            def __init__(self,name):self.name=name
            def perform(self,_):return values[self.name]
        with tempfile.TemporaryDirectory() as folder:
            session = Path(folder)
            (session/'nav2.yaml').write_text('{}',encoding='utf-8')
            (session/'map_source.json').write_text('{"sha256":"'+'a'*64+'"}',encoding='utf-8')
            with patch.dict(os.environ,{'TRACER_LIVE_SESSION_DIR':folder}), patch.object(module,'LaunchConfiguration',Argument):
                actions=module.start(None)
        handlers=[a.event_handler for a in actions if isinstance(a,RegisterEventHandler)]
        # Two critical mapping nodes, two optional model nodes, one critical task server.
        self.assertEqual(len(handlers),5)
        self.assertEqual(len(actions),13)
        def exited(action):
            return ProcessExited(action=action,name='synthetic',cmd=['not-executed'],cwd=None,env=None,pid=0,returncode=1)
        critical,recorder=exited(actions[4]),exited(actions[7])
        self.assertTrue(handlers[0].matches(critical))
        self.assertFalse(handlers[0].matches(recorder))
        self.assertTrue(handlers[3].matches(recorder))
        self.assertTrue(any(isinstance(a,EmitEvent) for a in handlers[0].handle(critical,LaunchContext())))
        self.assertFalse(any(isinstance(a,EmitEvent) for a in handlers[3].handle(recorder,LaunchContext())))


if __name__=='__main__':unittest.main()
