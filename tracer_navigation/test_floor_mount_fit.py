import copy
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from common import acceptance_error, filter_cloud, mount_matrix, near_stop_count, settings
from floor_mount_fit import estimate_preview_mount, validated_mount


class FloorMountTests(unittest.TestCase):
    def setUp(self):
        self.nominal = settings()
        self.physical = copy.deepcopy(self.nominal)
        self.physical['mount'].update(pitch_deg=39.,roll_deg=2.,z_m=.305)
        matrix = mount_matrix(self.physical)
        self.to_sensor = lambda points: (points-matrix[:3,3]) @ matrix[:3,:3]
        xx,yy = np.meshgrid(np.linspace(1.,2.6,32),np.linspace(-.7,.7,30))
        self.floor = np.column_stack((xx.ravel(),yy.ravel(),np.zeros(xx.size)))
        self.block = np.array([[.43,.10,.055],[.44,.08,.055],[.44,-.1,.08]])
        frame = self.to_sensor(np.vstack((self.floor,self.block)))
        self.frames = [frame.copy() for _ in range(21)]

    def test_floor_alignment_retains_low_obstacle_hits(self):
        report = estimate_preview_mount(self.frames,self.nominal,x_m=.331)
        config = copy.deepcopy(self.nominal)
        config['mount'] = validated_mount(report)
        self.assertAlmostEqual(config['mount']['pitch_deg'],39.,places=3)
        self.assertAlmostEqual(config['mount']['z_m'],.305,places=4)
        ground = filter_cloud(self.to_sensor(self.floor),config)
        self.assertLess(float(np.abs(ground[:,2]).max()),.004)
        # Sensor X is measured independently; use the same lever arm to
        # exercise the physical stop region around the modeled chassis.
        config['mount']['x_m']=self.physical['mount']['x_m']
        obstacle = filter_cloud(self.to_sensor(self.block),config)
        self.assertGreaterEqual(near_stop_count(obstacle,config),2)

    def test_fit_rejects_narrow_returns_and_inconsistent_groups(self):
        stripped=self.to_sensor(self.floor[np.abs(self.floor[:,1])<.13])
        with self.assertRaisesRegex(ValueError,'lack range or width'):
            estimate_preview_mount([stripped]*21,self.nominal)
        shifted = self.to_sensor(self.floor+np.array([0,0,.07]))
        with self.assertRaisesRegex(ValueError,'changed between scan groups'):
            estimate_preview_mount(self.frames[:14]+[shifted]*7,self.nominal)

    def test_preview_estimate_cannot_authorize_hardware(self):
        data=estimate_preview_mount(self.frames,self.nominal)
        with tempfile.TemporaryDirectory() as temp:
            path=Path(temp)/'mount.json'
            path.write_text(json.dumps(data))
            with patch.dict(os.environ,TRACER_LIVE_PREVIEW_MOUNT=str(path)):
                config=settings()
                self.assertFalse(config['mount']['verified'])
                self.assertEqual(acceptance_error(config),'preview_mount_cannot_drive')


if __name__ == '__main__':
    unittest.main()
