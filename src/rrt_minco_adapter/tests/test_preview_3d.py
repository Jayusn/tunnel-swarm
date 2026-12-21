import sys
import unittest
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'rrt_core'))
from preview_3d import VoxelScene, solve


class PreviewTests(unittest.TestCase):
    def test_over_wall_and_under_beam(self):
        # Barrier spans the workspace. Only the vertical opening is passable.
        data = dict(scene=dict(bounds=[-1,5,-1,5], resolution=.1),
                    voxels=[[2., y, z] for y in np.arange(-1, 5.1, .1)
                            for z in (.15, .25, .35, .45, 1.35, 1.45)])
        points, duration = solve(data)
        crossing = points[abs(points[:, 0]-2.) < .4, 2]
        self.assertGreater(crossing.min(), .725)
        self.assertLess(crossing.max(), 1.075)
        np.testing.assert_allclose(points[[0, -1]], [[0,0,.5], [4,4,.5]], atol=1e-7)
        self.assertGreater(duration, np.sqrt(32)/.2)

    def test_interior_collision_and_ceiling(self):
        scene = VoxelScene(dict(scene=dict(bounds=[-1,5,-1,5], resolution=.1),
                                voxels=[[2,2,.5]]), 2.)
        self.assertFalse(scene.free([0,0,.5], [4,4,.5]))
        self.assertFalse(scene.certified(np.linspace([0,0,.5], [4,4,.5], 6)))
        self.assertFalse(scene.free([0,0,.5], [0,0,1.9]))
        self.assertTrue(scene.free([0,0,1.], [4,4,1.]))
