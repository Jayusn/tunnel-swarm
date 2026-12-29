import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'rrt_core'))
from predictive_rrt import Tracker, Experiment, conflicts
from predictive_world import observations
from preview_3d import VoxelScene, plan_trajectory


class PredictiveTests(unittest.TestCase):
    def test_models(self):
        for expected, motion in [('CV', lambda t: [t, 0]),
                                 ('CA', lambda t: [t*t, 0]),
                                 ('CT', lambda t: [np.cos(t), np.sin(t)])]:
            tracker = Tracker()
            for t in np.arange(10)*.1:
                obj = tracker.update(([*motion(t), .4], [.2,.2,.8]), 30)
            self.assertEqual(obj.model, expected)
            np.testing.assert_allclose(obj.path[1,:2], motion(1.), atol=1e-9)
            self.assertTrue(np.all(np.diff(obj.sigma)>0))

    def test_between_frames(self):
        tr = SimpleNamespace(times=[0,1], total_time=1., durations=np.ones(1),
                             coefficients=np.zeros((1,6,3)))
        box = SimpleNamespace(path=np.array([[-1.,0,0],[1.,0,0]]),
                              size=np.array([.2,.2,.8]), sigma=np.zeros(2))
        hit, key = conflicts(tr,0.,{5:box})[0]
        self.assertEqual(key,5)
        self.assertAlmostEqual(hit,.03,places=3)
        box.path[:,1] = .5
        self.assertFalse(conflicts(tr,0.,{5:box}))

    def test_clear_and_blocked(self):
        data = dict(scene=dict(bounds=[-2,6,-2,6], resolution=.1),
                    voxels=[[-1.5,-1.5,.1]])
        scene = VoxelScene(data)
        tr = plan_trajectory(data,scene=scene,max_speed=.5)
        for case, end in [('clear','GOAL'),('blocked','HOLD')]:
            sim = Experiment(scene,tr,realtime=False)
            self.addCleanup(sim.pool.shutdown)
            for frame in observations(case,42):
                sim.step(frame)
                if sim.done:
                    break
            self.assertEqual(sim.phase,end)
            self.assertFalse(sim.pending)
            self.assertEqual(sim.brakes,int(case=='blocked'))


if __name__ == '__main__':
    unittest.main()
