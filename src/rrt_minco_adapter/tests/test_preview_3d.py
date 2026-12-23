import sys
import unittest
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'rrt_core'))
from preview_3d import VoxelScene, solve
from minco_trajectory import basis
from trajectory_backend import build_trajectory


class PreviewTests(unittest.TestCase):
    def test_vehicle_clearance(self):
        scene = VoxelScene(dict(scene=dict(bounds=[-1,5,-1,5], resolution=.1),
                                voxels=[[0.,0.,.5]]))
        np.testing.assert_allclose(scene.half, [.35, .35, .275])
        np.testing.assert_allclose(scene.padded(.035).half, [.385, .385, .31])

    def test_guided_overflight_with_local_cap(self):
        from preview_3d import plan_trajectory
        data = dict(scene=dict(bounds=[-1,5,-1,5], resolution=.1, local_to_map_z=-.06),
                    voxels=[[2., y, z] for y in np.arange(-1,5.1,.1)
                            for z in np.arange(.15,1.1,.1)])
        scene = VoxelScene(data)
        self.assertAlmostEqual(scene.high[2], 1.44)
        tr = plan_trajectory(data)
        pts = np.asarray(tr.points)
        self.assertGreater(pts[abs(pts[:,0]-2.) < .4,2].min(), 1.325)
        self.assertLessEqual(pts[:,2].max()+.06, 1.5)
        choices = tr.selection['candidates']
        self.assertEqual(min(choices, key=lambda m: m['score'])['bias'], tr.selection['selected'])
        self.assertEqual(len(choices)+len(tr.selection['failures']), 3)
        data['scene']['local_to_map_z'] = .06
        self.assertEqual(VoxelScene(data).high[2], 1.5)

    def test_quality_penalizes_turn_time_length_and_close_passes(self):
        from types import SimpleNamespace
        from preview_3d import quality
        scene = VoxelScene(dict(scene=dict(bounds=[-1,5,-1,5], resolution=.1),
                                voxels=[[1.,.45,.5]]))
        def metrics(y, duration=10., end=2.):
            return quality(SimpleNamespace(points=[[0.,0.,.5],[1.,y,.5],[end,0.,.5]],
                                           total_time=duration), scene)
        straight = metrics(0.)
        self.assertGreater(metrics(0.,11.)['score'], straight['score'])
        self.assertGreater(metrics(0.,end=3.)['score'], straight['score'])
        self.assertGreater(metrics(-.3)['turn_rad'], straight['turn_rad'])
        self.assertGreater(metrics(-.3)['extra_gap_capped_m'], straight['extra_gap_capped_m'])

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

    def test_mission_polynomial_uses_physical_xyz_time(self):
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
        from plan_rrt import solve_3d
        scene = dict(bounds=[-1, 5, -1, 5], resolution=.1,
                     voxels=[[2., y, .45] for y in np.arange(-1, 5.1, .1)])
        start, goal = [.02, -.01, .48], [3.9, 4., .5]
        tr, result = solve_3d(scene, start, goal)
        coeff = np.array([result['coef_'+axis] for axis in 'xyz']).reshape(3, -1, 6)
        np.testing.assert_allclose(tr.sample(0.)[0], start, atol=1e-7)
        np.testing.assert_allclose(tr.sample(tr.total_time)[0], goal, atol=1e-7)
        self.assertGreater(np.max(np.asarray(tr.points)[:, 2]), .725)
        self.assertLessEqual(tr.vertical_bound, .15+1e-9)
        for i, duration in enumerate(result['duration']):
            t = .63*duration
            for order in range(4):
                values = [np.polyval(np.polyder(axis[i], order), t) for axis in coeff]
                np.testing.assert_allclose(values, tr.derivative(tr.times[i]+t, order), atol=1e-7)

    def test_interior_collision_and_ceiling(self):
        scene = VoxelScene(dict(scene=dict(bounds=[-1,5,-1,5], resolution=.1),
                                voxels=[[2,2,.5]]), 2.)
        self.assertFalse(scene.free([0,0,.5], [4,4,.5]))
        self.assertFalse(scene.certified(np.linspace([0,0,.5], [4,4,.5], 6)))
        self.assertFalse(scene.free([0,0,.5], [0,0,1.9]))
        self.assertTrue(scene.free([0,0,1.], [4,4,1.]))

    def test_vertical_limit_and_continuity_after_time_search(self):
        scene = VoxelScene(dict(scene=dict(bounds=[-1,5,-1,5], resolution=.1),
                                voxels=[[3,3,.5]]), 2.)
        tr = build_trajectory([(0,0,.5), (0,0,1.6)], scene, .2, .8,
                              position_speed_weight=1., pair_search=True)
        self.assertEqual(tr.sample(0)[1], [0.,0.,0.])
        self.assertEqual(tr.sample(tr.total_time)[1], [0.,0.,0.])
        self.assertLessEqual(tr.total_time, tr.time_optimization['before']['duration_s']+1e-9)
        self.assertGreater(tr.time_optimization['pair_search']['evaluations'], 0)
        self.assertLessEqual(tr.vertical_bound, .15)
        self.assertGreater(tr.vertical_bound, .14)
        for t in np.linspace(0, tr.total_time, 101):
            self.assertLessEqual(abs(tr.derivative(t, 1)[2]), .15)
            self.assertLessEqual(np.linalg.norm(tr.derivative(t, 2)), .8)
        for i in range(1, len(tr.durations)):
            for d in range(5):
                left = basis(1., d)@tr.coefficients[i-1]/tr.durations[i-1]**d
                right = basis(0., d)@tr.coefficients[i]/tr.durations[i]**d
                np.testing.assert_allclose(left, right, atol=1e-8)

    def test_diagonal_plane_excludes_entire_inflated_voxel(self):
        scene = VoxelScene(dict(scene=dict(bounds=[-1,5,-1,5], resolution=.1),
                                voxels=[[.05,.95,.7]]))
        edge = np.array([[0.,0.,.5], [1.,1.,.9]])
        normals, limits = scene.corridor(*edge)
        self.assertTrue(np.all(edge@normals.T <= limits))
        support = normals@scene.points[0] - abs(normals)@scene.half
        self.assertTrue(np.any(support > limits))
