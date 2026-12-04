"""Bounded startup discovery keeps the same health checks before planning."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from mission import Mission


class MissionReadiness(unittest.TestCase):
    def test_discovery_after_two_seconds_can_finish_before_deadline(self):
        clock=[0.]
        def pause(seconds):clock[0]+=seconds
        def healthy(execute):
            self.assertTrue(execute)
            if clock[0]<2.5:raise RuntimeError('Safety status stale')
        probe=SimpleNamespace(pause=pause,healthy=healthy)
        with patch('mission.time.monotonic',side_effect=lambda:clock[0]):
            Mission.await_ready(probe,True)
        self.assertGreaterEqual(clock[0],2.5)
        self.assertLess(clock[0],8.)

    def test_failed_health_never_becomes_ready_by_waiting(self):
        clock=[0.]
        def pause(seconds):clock[0]+=seconds
        def unhealthy(_):raise RuntimeError('cloud not ready')
        probe=SimpleNamespace(pause=pause,healthy=unhealthy)
        with patch('mission.time.monotonic',side_effect=lambda:clock[0]):
            with self.assertRaisesRegex(RuntimeError,'cloud not ready'):
                Mission.await_ready(probe,False,seconds=.5)
        self.assertLessEqual(clock[0],.6)


if __name__=='__main__':unittest.main()
