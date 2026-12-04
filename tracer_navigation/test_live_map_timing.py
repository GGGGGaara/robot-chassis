"""Fast TF polling publishes new scans promptly and retains original freshness checks."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch
import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from dimos_ros_bridge import Bridge
from live_map_node import LiveMaps
from live_session import seed_occupied_footprint


class LiveMapTiming(unittest.TestCase):
    def setUp(self):
        self.core=SimpleNamespace(lo=np.array([0,0]),res=.1,n=2,required_bands=3,
            clearance_mode='ground',required_height=.3,height=1.2,
            update=Mock(),view=Mock(return_value=np.zeros((2,2),dtype=np.int8)))
        transform=TransformStamped();transform.transform.rotation.w=1.
        self.node=SimpleNamespace(core=self.core,pending=None,tf=Mock(),
            origin_sensor=np.array([0.,0.,.3]),mount=np.eye(4),
            source_wall=100.,source_stamp=Time(sec=100),last_publish=50.,counter=0,
            live_pub=Mock(),status=Mock(),fused_pub=Mock(),reference=None,map_transform=None)
        self.node.tf.lookup_transform.return_value=transform

    def cloud(self):
        return Bridge.ros_cloud(np.tile([2.,0.,.1],(250,1)),'mid360_link',100.02)

    def test_polling_without_new_data_does_not_repeat_ray_tracing(self):
        with patch('live_map_node.time.monotonic',return_value=50.02),patch('live_map_node.time.time',return_value=100.02):
            LiveMaps.tick(self.node)
        self.core.update.assert_not_called()
        self.core.view.assert_not_called()
        self.node.live_pub.publish.assert_not_called()

    def test_new_scan_bypasses_publication_throttle(self):
        self.node.pending=self.cloud()
        with patch('live_map_node.time.monotonic',return_value=50.02),patch('live_map_node.time.time',return_value=100.04):
            LiveMaps.tick(self.node)
        self.core.update.assert_called_once()
        self.node.live_pub.publish.assert_called_once()
        msg=self.node.live_pub.publish.call_args.args[0]
        self.assertEqual(msg.header.stamp.sec,100)
        self.assertEqual(msg.header.stamp.nanosec,self.node.source_stamp.nanosec)

    def test_processing_delay_is_checked_again_at_publication(self):
        self.node.pending=self.cloud()
        with patch('live_map_node.time.monotonic',return_value=50.02),patch('live_map_node.time.time',side_effect=[100.04,100.5]):
            LiveMaps.tick(self.node)
        msg=self.node.live_pub.publish.call_args.args[0]
        self.assertTrue(all(value==-1 for value in msg.data))
        self.assertEqual(msg.header.stamp.sec,100)
        self.core.view.assert_not_called()

    def test_live_session_publishes_observed_cells_and_fails_closed_on_stale_cloud(self):
        self.node.session={'height':8,'width':8,'origin':[-.4,-.4],'resolution':.1}
        self.node.last_global=0.
        self.node.config={'robot':{'length_m':.702,'width_m':.610}}
        self.core.pose=np.array([4.,4.,0.])
        self.core.view.return_value=np.array([[0,100],[-1,0]],dtype=np.int8)
        with patch('live_map_node.time.monotonic',return_value=50.2),patch('live_map_node.time.time',return_value=100.2):
            LiveMaps.tick(self.node)
        msg=self.node.fused_pub.publish.call_args.args[0]
        cells=np.array(msg.data).reshape(8,8)
        np.testing.assert_array_equal(cells[4:6,4:6],self.core.view.return_value)
        self.assertEqual(np.count_nonzero(cells>=0),3)
        with patch('live_map_node.time.monotonic',return_value=50.6),patch('live_map_node.time.time',return_value=100.6):
            LiveMaps.tick(self.node)
        self.assertTrue(all(v==-1 for v in self.node.fused_pub.publish.call_args.args[0].data))

    def test_planner_footprint_seeds_only_wholly_covered_cells_and_retains_hits(self):
        grid=np.full((20,20),-1,np.int8)
        grid[10,10]=100
        yaw=np.pi/4
        seed_occupied_footprint(grid,[-1.,-1.],.1,[0.,0.,yaw],.702,.610)
        self.assertEqual(grid[10,10],100)
        self.assertTrue((grid==0).any())
        self.assertEqual(grid[10,14],-1)
        for y,x in np.argwhere(grid==0):
            for ox,oy in ((0,0),(0,1),(1,0),(1,1)):
                dx,dy=(x+ox)*.1-1,(y+oy)*.1-1
                self.assertLessEqual(abs(np.cos(yaw)*dx+np.sin(yaw)*dy),.702/2+1e-9)
                self.assertLessEqual(abs(-np.sin(yaw)*dx+np.cos(yaw)*dy),.610/2+1e-9)


if __name__=='__main__':unittest.main()
