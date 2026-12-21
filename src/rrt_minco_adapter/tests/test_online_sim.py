import sys
import unittest
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'rrt_core'))
from online_sim import Simulation, interval_free, DT
from preview_3d import VoxelScene


class OnlineTests(unittest.TestCase):
    def setUp(self):
        self.data = dict(scene=dict(bounds=[-2,6,-2,6], resolution=.1),
                         voxels=[[-1.5,-1.5,.1]])

    def test_remaining_curve_ignores_passed_obstacle(self):
        sim = Simulation(self.data, 'clear')
        self.addCleanup(sim.pool.shutdown)
        tr = sim.initial
        start = VoxelScene(dict(self.data, voxels=[[0.,0.,.5]]))
        self.assertFalse(interval_free(tr, start, 0., tr.total_time))
        self.assertTrue(interval_free(tr, start, .5*tr.total_time, tr.total_time))

    def test_block_brake_remove_resume(self):
        sim = Simulation(self.data, 'remove')
        self.addCleanup(sim.pool.shutdown)
        for _ in range(1000):
            sim.advance()
            if sim.phase == 'WAIT':
                sim.pending.result(timeout=20)
            if sim.tick == 180:
                self.assertEqual(sim.phase, 'HOLD')
                np.testing.assert_allclose(sim.trace[100], sim.trace[-1])
            if sim.phase == 'GOAL':
                break
        self.assertEqual((sim.phase, sim.attempts, sim.switches), ('GOAL', 2, 1))
        np.testing.assert_allclose(sim.trace[-1], [4.,4.,.5], atol=1e-7)
        velocity = np.diff(sim.trace, axis=0)/DT
        self.assertLessEqual(np.linalg.norm(velocity,axis=1).max(), .2)
        self.assertLessEqual(np.linalg.norm(np.diff(velocity,axis=0)/DT,axis=1).max(), .8)
