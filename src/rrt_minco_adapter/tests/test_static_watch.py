import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import rospy

root = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(root/'scripts'), str(root/'rrt_core')]
from static_watch import StaticWatch, Monitor, certified, brake_sample
from preview_3d import plan_trajectory


class StaticWatchTests(unittest.TestCase):
    def setUp(self):
        self.scene = dict(bounds=[-2, 6, -2, 6], resolution=.1, voxels=[[5., 5., .5]])
        self.watch = StaticWatch(self.scene)

    def test_repeat_occlusion_and_gap(self):
        new = [[1.05, .05, .55]] * 20
        self.assertFalse(self.watch.observe(new, 1.))
        self.assertFalse(self.watch.observe(new, 1.))
        self.assertFalse(self.watch.observe(new, 2.))
        self.assertFalse(self.watch.observe([[4., 4., .5]], 2.1))
        self.assertTrue(self.watch.observe(new, 2.2))
        for i in range(4):
            self.watch.observe(self.scene['voxels'], 2.3+i*.1)
        self.assertEqual(len(self.watch.snapshot()['voxels']), 2)
        self.assertEqual(len(self.scene['voxels']), 1)

    def test_remaining_segment_and_braking(self):
        tr = plan_trajectory(dict(scene=self.scene, voxels=self.scene['voxels']),
                             online=True, goal=(3., 0., .5))
        self.assertTrue(certified(self.scene, tr))
        hit = dict(self.scene, voxels=[[.8, 0., .5]])
        self.assertFalse(certified(hit, tr))
        self.assertTrue(certified(hit, tr, tr.total_time*.75))
        b = tr.total_time*.4
        for i, value in enumerate(brake_sample(tr, b, 0., 1.)[:3]):
            np.testing.assert_allclose(value, tr.derivative(b, i))
        stop = brake_sample(tr, b, 1., 1.)
        np.testing.assert_allclose(stop[0], tr.derivative(b+.5))
        np.testing.assert_allclose(stop[1:], 0.)
        monitor = Monitor.__new__(Monitor)
        monitor.node = SimpleNamespace(active=(tr, rospy.Time(0)))
        monitor.report = Mock()
        monitor.scene = dict(self.scene, voxels=[tr.derivative(b).tolist()])
        monitor.begin_brake(rospy.Time.from_sec(b), 'test')
        self.assertTrue(monitor.blocked)
        np.testing.assert_allclose(monitor.hold, tr.derivative(b), atol=1.e-7)
