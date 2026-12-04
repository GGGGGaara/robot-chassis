import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch
from ros_model_recorder import ModelRecorder


class ModelHeartbeatTests(unittest.TestCase):
    def node(self,**changes):
        values=dict(last_save=0.,interval=10.,last_receive=0.,last_metadata=None,recording_error=None,
            save=Mock(),status=Mock(),get_logger=Mock(return_value=Mock()))
        values.update(changes);return SimpleNamespace(**values)

    def test_missing_points_are_reported_without_nav_dependency(self):
        node=self.node()
        with patch('ros_model_recorder.time.monotonic',return_value=20.):ModelRecorder.tick(node)
        self.assertEqual(json.loads(node.status.publish.call_args.args[0].data)['status'],'waiting_points')

    def test_disk_error_is_visible_and_does_not_raise_into_navigation(self):
        node=self.node(save=Mock(side_effect=OSError('disk full')))
        with patch('ros_model_recorder.time.monotonic',return_value=20.):ModelRecorder.tick(node)
        self.assertEqual(json.loads(node.status.publish.call_args.args[0].data)['status'],'error')

    def test_old_pending_cloud_is_not_exported_as_current(self):
        node=SimpleNamespace(pending=(object(),10.))
        with patch('ros_model_recorder.time.time',return_value=20.):ModelRecorder.save(node)
        self.assertIsNone(node.pending)


if __name__=='__main__':unittest.main()
