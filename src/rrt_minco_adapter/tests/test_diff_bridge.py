#!/usr/bin/env python3
"""Integration tests: requires an isolated ROS master and built official worker."""
import os
import sys
from pathlib import Path
import unittest
import numpy as np
import rospy
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from plan_diff import solve, REVISION


class OfficialDiffBridge(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Prevent accidentally connecting these native planning tests to a flight master.
        if os.environ.get('ROS_MASTER_URI') != 'http://127.0.0.1:11329':
            raise unittest.SkipTest('Run with dedicated localhost master on port 11329')
        rospy.init_node('diff_bridge_tests', anonymous=True)

    def check_scene(self, boxes):
        scene = {'bounds':[-2.,6.,-2.,6.], 'boundary_clearance':0., 'boxes':boxes}
        trajectory, result = solve(scene, [0.,0.], [4.,4.])
        self.assertEqual(result['upstream_revision'], REVISION)
        self.assertEqual(result['native_order'], 5)
        np.testing.assert_allclose(trajectory.sample(0)[0], [0,0], atol=1e-8)
        np.testing.assert_allclose(trajectory.sample(trajectory.total_time)[0], [4,4], atol=1e-8)
        for t in np.linspace(0, trajectory.total_time, 1001):
            self.assertLessEqual(np.linalg.norm(trajectory.derivative(t,1)), .2+1e-8)
            self.assertLessEqual(np.linalg.norm(trajectory.derivative(t,2)), .8+1e-8)
        for controls in trajectory.controls():
            np.testing.assert_allclose(controls[:,2], .5, atol=1e-8)
        return trajectory

    def test_empty(self):
        self.check_scene([])

    def test_detour(self):
        trajectory = self.check_scene([[2.,2.,.8,1.8]])
        points = np.array([trajectory.sample(t)[0] for t in np.linspace(0,trajectory.total_time,501)])
        self.assertGreater(np.max(abs(points[:,0]-points[:,1])), .5)

    def test_occupied_start_rejected(self):
        with self.assertRaisesRegex(ValueError, 'Start/goal'):
            self.check_scene([[0.,0.,.5,.5]])


if __name__ == '__main__':
    unittest.main()
