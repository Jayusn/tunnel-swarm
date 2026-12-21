import json
import sys
import unittest
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'rrt_core'))
from online_sim import Simulation, Predictor, interval_free, DT, LEAD_TICKS
from minco_trajectory import piece_norm_bounds, bernstein_norm_bound
from concurrent.futures import Future
from unittest.mock import patch
from preview_3d import VoxelScene


class OnlineTests(unittest.TestCase):
    def setUp(self):
        self.data = dict(scene=dict(bounds=[-2,6,-2,6], resolution=.1),
                         voxels=[[-1.5,-1.5,.1]])

    def test_sim_clearance_and_search_padding(self):
        from online_sim import simulation_scene
        scene = simulation_scene(dict(self.data, voxels=[[0., -.375, .5], [0., .375, .5]]))
        np.testing.assert_allclose(scene.half-.05, [.28, .28, .225])
        search = scene.padded(.035)
        np.testing.assert_allclose(search.half-.05, [.315, .315, .26])
        # A 65 cm gap leaves 1 cm on either side of the search envelope.
        self.assertTrue(search.free([-1., 0., .5], [1., 0., .5]))
        self.assertFalse(search.free([-1., .02, .5], [1., .02, .5]))
        self.assertGreater(VoxelScene(self.data).half[0], scene.half[0])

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
            if sim.phase in ('WAIT', 'REPLAN'):
                sim.pending.result(timeout=20)
            if sim.tick == 180:
                self.assertEqual(sim.phase, 'HOLD')
                np.testing.assert_allclose(sim.trace[110], sim.trace[-1])
            if sim.phase == 'GOAL':
                break
        self.assertEqual((sim.phase, sim.attempts, sim.switches), ('GOAL', 3, 1))
        np.testing.assert_allclose(sim.trace[-1], [4.,4.,.5], atol=1e-7)
        velocity = np.diff(sim.trace, axis=0)/DT
        self.assertLessEqual(np.linalg.norm(velocity,axis=1).max(), .2)
        self.assertLessEqual(np.linalg.norm(np.diff(velocity,axis=0)/DT,axis=1).max(), .8)

    def test_prediction_is_time_dependent_and_forgets_lost_track(self):
        sim = Simulation(self.data, 'clear')
        self.addCleanup(sim.pool.shutdown)
        tr = sim.initial
        # At t=5 the crossing box and vehicle occupy the same point.
        p = tr.derivative(5.)
        predictor = Predictor()
        for i in range(11):
            predictor.observe(i, (p+[0., (i*DT-6.)*.4, 0.], [.2]*3))
        np.testing.assert_allclose(predictor.velocity, [0.,.4,0.], atol=1e-10)
        self.assertFalse(predictor.clear(tr, 0., tr.total_time, sim.half))
        self.assertTrue(predictor.clear(tr, 0., 1., sim.half))
        predictor.observe(11, None)
        predictor.observe(12, (p+[0.,-2.,0.], [.2]*3))
        np.testing.assert_array_equal(predictor.velocity, np.zeros(3))
        self.assertTrue(predictor.clear(tr, 0., tr.total_time, sim.half))

    def test_nonzero_handover(self):
        sim = Simulation(self.data, 'clear')
        self.addCleanup(sim.pool.shutdown)
        for _ in range(60):
            sim.advance()
        sim.request(True)
        sim.phase = 'REPLAN'
        sim.pending.result(timeout=10)
        old, join = sim.current, sim.join
        for _ in range(LEAD_TICKS+1):
            sim.advance()
        self.assertEqual((sim.switches, sim.brakes), (1, 0))
        self.assertGreater(np.linalg.norm(old.derivative(join, 1)), .05)
        self.assertGreater(np.linalg.norm(old.derivative(join, 2)), 1e-5)
        for d in range(3):
            np.testing.assert_allclose(sim.current.derivative(0., d), old.derivative(join, d), atol=1e-8)
        for d in (1,2):
            np.testing.assert_allclose(sim.current.derivative(sim.current.total_time, d), 0., atol=1e-8)
        self.assertLessEqual(sim.current.velocity_bound, .2)
        self.assertLessEqual(sim.current.acceleration_bound, .8)

    def test_late_or_obstructed_handover_rejected(self):
        for late in (True, False):
            sim = Simulation(self.data, 'clear')
            self.addCleanup(sim.pool.shutdown)
            sim.phase = 'REPLAN'
            sim.join = 0.
            sim.pending = Future()
            if not late:
                sim.pending.set_result((sim.initial, .1, ''))
            with patch('online_sim.obstacle', return_value=([2,2,.5], [.5]*3)), patch.object(sim,'request'):
                sim.advance()
            self.assertEqual((sim.switches, sim.phase), (0, 'BRAKE'))

    def test_batch_derivative_certificates(self):
        controls = np.random.default_rng(9).normal(size=(7,5,3))
        np.testing.assert_allclose(piece_norm_bounds(controls),
                                   [bernstein_norm_bound(c) for c in controls])

    def test_moving_route_compares_certified_curves_and_preserves_global_fallback(self):
        from types import SimpleNamespace
        from preview_3d import plan_trajectory
        curves = [SimpleNamespace(points=[(0,0,.5), (0,4,.5), (4,4,.5)]),
                  SimpleNamespace(points=[(0,0,.5), (2,2,.7), (4,4,.5)])]
        with patch('preview_3d.plan', return_value=([], dict(seed=7, nodes=2))) as search, \
                patch('preview_3d.build_trajectory', side_effect=curves):
            best = plan_trajectory(self.data, online=True, dynamic=True)
            self.assertIs(best, curves[1])
            self.assertEqual(search.call_count, 2)
            for call in search.call_args_list:
                self.assertEqual(call.kwargs['sample_bounds'][4:], (.4, 1.2))
                self.assertEqual(call.args[0].bounds[:4], (-2,6,-2,6))
        with patch('preview_3d.plan', side_effect=[RuntimeError('blocked')]*4+[([], dict(seed=7, nodes=2))]) as search, \
                patch('preview_3d.build_trajectory', return_value=curves[0]):
            self.assertIs(plan_trajectory(self.data, online=True, dynamic=True), curves[0])
            self.assertNotIn('sample_bounds', search.call_args.kwargs)

    def test_local_time_and_space_repair_keep_original_suffix(self):
        from local_repair import repair
        sim = Simulation(self.data, 'clear')
        self.addCleanup(sim.pool.shutdown)
        tr = sim.initial
        for velocity in ([.25,-.25,0.], [0.,0.,0.]):
            prediction = Predictor()
            prediction.velocity = np.array(velocity)
            prediction.box = (tr.derivative(15.)-prediction.velocity*10, [.2]*3)
            result = repair(tr, 5., sim.base, prediction, sim.half, 7)
            self.assertEqual(result.rejoin['method'], 'rrt_minco')
            if prediction.velocity.any():
                self.assertLessEqual(result.rejoin['joint_after'], result.rejoin['joint_before'])
                json.dumps(result.rejoin, allow_nan=False)
            else:
                self.assertNotIn('joint_updates', result.rejoin)
            self.assertGreater(result.rejoin['rrt_nodes'], 2)
            route = result.rejoin['rrt_route']
            np.testing.assert_allclose(route[0], tr.derivative(5.))
            np.testing.assert_allclose(route[-1], tr.derivative(result.rejoin['rejoin_s']))
            with patch('local_repair.plan', side_effect=RuntimeError('no RRT route')) as search:
                self.assertIsNone(repair(tr, 5., sim.base, prediction, sim.half, 7))
                self.assertTrue(search.called)
            self.assertTrue(prediction.clear(result, 0., result.total_time, sim.half, rolling=False))
            self.assertLessEqual(result.velocity_bound, .2)
            self.assertLessEqual(result.acceleration_bound, .8)
            self.assertLess(max(result.rejoin['rejoin_errors']), 1e-6)
            for d in range(3):
                np.testing.assert_allclose(result.derivative(0., d), tr.derivative(5., d), atol=1e-7)
                for offset in (0., .7, 2.):
                    np.testing.assert_allclose(result.derivative(result.rejoin['patch_s']+offset, d),
                                               tr.derivative(result.rejoin['rejoin_s']+offset, d),
                                               atol=1e-7)

    def test_forecast_snapshot_and_shifted_suffix(self):
        sim = Simulation(self.data, 'clear')
        self.addCleanup(sim.pool.shutdown)
        p = Predictor()
        p.velocity = np.array([.4,-.4,0.])
        p.box = (sim.initial.derivative(20.)-p.velocity*21.4, [.2]*3)
        snapshot = p.forecast(1.4)
        p.observe(10, None)
        self.assertTrue(snapshot.clear(sim.initial, 0., 30., sim.half))
        self.assertFalse(snapshot.clear(sim.initial, 0., 30., sim.half, rolling=False))

    def test_overlay_reuses_tree_without_changing_static_map(self):
        base = VoxelScene(self.data)
        overlay = base.with_box(([1.,1.,.5], [.51,.51,.5]))
        self.assertIs(overlay.tree, base.tree)
        self.assertTrue(base.free([0,0,.5], [2,2,.5]))
        self.assertFalse(overlay.free([0,0,.5], [2,2,.5]))
        tiled = VoxelScene(dict(self.data, voxels=self.data['voxels']+overlay.extra.tolist()))
        rng = np.random.default_rng(73)
        for a, b in rng.uniform([0.,0.,.4], [2.,2.,1.2], (200,2,3)):
            self.assertEqual(overlay.free(a,b), tiled.free(a,b))

    def test_static_obstacle_rechecked_when_entering_replan_window(self):
        from online_sim import trigger_window
        sim = Simulation(self.data, 'clear')
        self.addCleanup(sim.pool.shutdown)
        tr = sim.initial
        box = (tr.derivative(20.).tolist(), [.2]*3)
        with patch('online_sim.obstacle', return_value=box), patch.object(sim, 'request') as request:
            for _ in range(200):
                begin = sim.elapsed
                sim.advance()
                if request.called:
                    break
            request.assert_called_once_with(True)
            self.assertGreater(begin, 0.)
            previous = trigger_window(tr.derivative(begin-DT, 1), np.zeros(3))
            self.assertTrue(sim.clear(tr, begin-DT, begin-DT+previous, sim.half))
            self.assertFalse(sim.clear(tr, begin, begin+sim.window, sim.half))

    def test_turning_cost_ignores_repeated_endpoints(self):
        from types import SimpleNamespace
        from local_repair import curve_cost
        def score(points):
            return curve_cost(SimpleNamespace(points=np.array(points, float), total_time=3.))
        straight = score([[0,0], [1,0], [1,0], [2,0]])
        bent = score([[0,0], [1,0], [1,0], [1,1]])
        self.assertEqual(straight[1], 0.)
        self.assertGreater(bent[0], straight[0])

    def test_velocity_and_closing_speed_advance_trigger(self):
        from online_sim import trigger_window, HORIZON, BRAKE
        v = np.array([.2, 0., 0.])
        self.assertLess(trigger_window(v/2, v*0), trigger_window(v, v*0))
        self.assertLess(trigger_window(v, v), trigger_window(v, -v))
        self.assertEqual(trigger_window(v, -100*v), HORIZON)
        self.assertGreaterEqual(trigger_window(v*0, v*0), LEAD_TICKS*DT+BRAKE)

    def test_multiple_tracks_and_earliest_threat(self):
        sim = Simulation(self.data, 'multi')
        self.addCleanup(sim.pool.shutdown)
        sim.tick = 90
        sim.advance()
        sim.advance()
        self.assertEqual(set(sim.tracks), {0, 1, 2})
        np.testing.assert_allclose(sim.tracks[0].velocity, [.065,0,0])
        np.testing.assert_allclose(sim.tracks[2].velocity, [0,-.055,0])
        sim.tick = 260
        sim.advance()
        self.assertEqual(set(sim.tracks), {2})
        sim.elapsed = 6.
        sim.tracks = {0: Predictor(), 1: Predictor()}
        for key, t in enumerate([14., 10.]):
            for tick in range(2):
                sim.tracks[key].observe(tick, (sim.current.derivative(t), [.2]*3))
        self.assertEqual(sim.conflict()[0], 1)
        self.assertFalse(sim.clear(sim.current, 6., 11., sim.half))

    def test_separate_boxes_do_not_fill_gap(self):
        scene = VoxelScene(self.data).with_box(([0,0,.5], [.2]*3)).with_box(([2,0,.5], [.2]*3))
        for x in [0., 2.]:
            self.assertFalse(scene.free([x,-1,.5], [x,1,.5]))
        self.assertTrue(scene.free([1,-1,.5], [1,1,.5]))

    def test_subdivision_preserves_derivative_bounds(self):
        from moving_minco import derivative_bounds
        rng = np.random.default_rng(42)
        for n, dim in ((4,3), (5,3), (5,1)):
            controls = rng.normal(size=(12,n,dim))
            np.testing.assert_allclose(derivative_bounds(controls), piece_norm_bounds(controls),
                                       atol=1e-13, rtol=1e-13)

    def test_circle_curvature_with_duplicate_points(self):
        from local_repair import peak_curvature
        t = np.linspace(0, np.pi/2, 2001)
        circle = np.column_stack((2*np.cos(t), 2*np.sin(t), np.zeros_like(t)))
        self.assertAlmostEqual(peak_curvature(np.repeat(circle, 2, axis=0)), .5, delta=.001)

    def test_two_nonzero_handoffs(self):
        sim = Simulation(self.data, 'clear')
        self.addCleanup(sim.pool.shutdown)
        def boxes(case, tick):
            if 30 <= tick < 155:
                return {0: ([1.4,1.4,.35], [.2,.2,.7])}
            if 175 <= tick:
                return {1: ([3.15,3.15,.35], [.2,.2,.7])}
            return {}
        with patch('online_sim.observations', side_effect=boxes):
            for _ in range(700):
                sim.advance()
                if sim.pending:
                    sim.pending.result(timeout=10)
                if sim.phase in ('GOAL', 'HOLD', 'CONFLICT'):
                    break
        self.assertEqual((sim.phase, sim.brakes), ('GOAL', 0))
        self.assertEqual([h['threat'] for h in sim.handovers], [0,1])
        json.dumps(sim.handovers, allow_nan=False)
        for h in sim.handovers:
            self.assertGreater(h['speed_mps'], .01)
            self.assertLess(max(h['pva_errors']), 1e-6)
            self.assertGreater(h['rrt_nodes'], 2)

    def test_joint_search_changes_space_and_time_without_moving_endpoints(self):
        from local_repair import joint_trials
        p = Predictor()
        p.velocity = np.array([0., .1, 0.])
        p.box = ([1., -.6, .5], [.2]*3)
        knots = np.array([[0.,0.,.5], [1.,0.,.5], [2.,0.,.5]])
        dt = np.array([6., 6.])
        trials = list(joint_trials(knots, dt, p, np.array([.28,.28,.225]), 1., False))
        for points, durations in trials:
            np.testing.assert_array_equal(points[[0,-1]], knots[[0,-1]])
            self.assertTrue((durations > 0).all())
        offsets = [(q[1,1], t[0]-dt[0]) for q,t in trials]
        self.assertTrue(any(y < 0 and d < 0 for y,d in offsets))
        self.assertTrue(any(y > 0 and d > 0 for y,d in offsets))
        self.assertFalse(list(joint_trials(knots[:2], dt[:1], p, np.zeros(3), 1., False)))

    def test_joint_cost_uses_physical_jerk_and_time_of_encounter(self):
        from types import SimpleNamespace
        from scipy.spatial import cKDTree
        from local_repair import motion_cost
        # x = u^3, integral of squared physical jerk = 36 / T^5.
        points = np.zeros((33, 3))
        points[:, 0] = np.linspace(0., 1., len(points))**3
        c = np.zeros((1,6,3))
        c[0,3,0] = 1.
        ref = cKDTree(points)
        p = Predictor()
        p.velocity = np.array([0., 1., 0.])
        p.box = ([.125,-1.,0.], [.02]*3)
        risk = []
        for duration in (2., 4.):
            tr = SimpleNamespace(coefficients=c, points=points, durations=np.array([duration]),
                                 times=np.array([0., duration]))
            base = motion_cost(tr, ref, (), np.zeros(3))
            self.assertAlmostEqual(base, 72./duration**5)
            risk.append(motion_cost(tr, ref, (p,), np.zeros(3))-base)
        self.assertGreater(risk[0], risk[1])

    def test_accelerating_forecast_and_handover_share_one_clock(self):
        p = Predictor()
        v, a = np.array([.1, 0., 0.]), np.array([.02, .01, 0.])
        for tick in range(6):
            t = tick*DT
            p.observe(tick, (t*v+.5*t*t*a, [.2]*3))
        np.testing.assert_allclose(p.acceleration, a, atol=1e-10)
        np.testing.assert_allclose(p.velocity, v+.5*a)
        np.testing.assert_allclose(p.offset(1.), v+a)
        np.testing.assert_allclose(p.offset(5.)-p.offset(2.), 3*(v+2.5*a))
        for lead in (1.4, 2., 3.):
            q = p.forecast(lead)
            for future in (.1, 1., 5.):
                np.testing.assert_allclose(q.box[0]+q.offset(future),
                                           p.box[0]+p.offset(lead+future))
        p.observe(6, None)
        self.assertFalse(p.moving)
        self.assertTrue(q.moving)

    def test_braking_and_abrupt_stop_do_not_predict_reversal(self):
        p = Predictor()
        for tick in range(6):
            t = tick*DT
            p.observe(tick, ([t-.5*t*t, 0., 0.], [.2]*3))
        np.testing.assert_allclose(p.forecast(12.).box[0], [.5,0.,0.])
        self.assertFalse(p.forecast(1.).moving)
        p.observe(6, p.box)
        self.assertFalse(p.moving)
        p.observe(7, ([.375,.01,0.], [.2]*3))
        np.testing.assert_allclose(p.velocity, [0.,.1,0.])
        self.assertEqual(p.arc, 0.)

    def test_arc_interior_extremum_and_cruise_collision(self):
        from types import SimpleNamespace
        p = Predictor()
        p.box = ([0.,0.,0.], [.02]*3)
        p.velocity = np.array([1.,1.,0.])
        p.acceleration = np.array([-1.,0.,0.])
        p.arc = 2.
        center, size = p.sweep(0., 2.)
        self.assertAlmostEqual(center[0]+size[0]/2, .51)
        for t in (1., 2., 3.):
            tr = SimpleNamespace(times=[0.], durations=[4.],
                                 control_points=[np.tile(p.offset(t), (6,1))])
            self.assertFalse(p.clear(tr, 0., 4., np.zeros(3)))
            self.assertTrue(p.clear(tr, 0., t-.1, np.zeros(3)))

    def test_curving_track_forecast_improves_on_constant_velocity(self):
        from online_sim import observations
        p = Predictor()
        for tick in range(140, 146):
            p.observe(tick, observations('turn', tick)[2])
        self.assertGreater(p.arc, 0.)
        truth = np.array(observations('turn', 159)[2][0])
        linear = p.box[0]+1.4*p.velocity
        self.assertLess(np.linalg.norm(p.forecast(1.4).box[0]-truth),
                        np.linalg.norm(linear-truth))

    def test_seeded_random_walks_stay_in_free_space(self):
        from random_obstacles import RandomObstacles
        sim = Simulation(self.data, 'random_multi', obstacle_seed=19, obstacle_count=5)
        self.addCleanup(sim.pool.shutdown)
        world = sim.random_world
        prior = None
        for tick in range(400):
            frame = world.frame(tick)
            self.assertEqual(len(frame), 5)
            for k, (point, size) in frame.items():
                self.assertEqual(size, [.2, .2, .8])
                self.assertTrue(world.world.free(point, point))
                if prior is not None:
                    self.assertLessEqual(np.linalg.norm(np.subtract(point, prior[k][0])), .3*DT)
                for j in range(k):
                    self.assertTrue(np.any(abs(np.subtract(point, frame[j][0])) > size))
            prior = frame
        sim.seed += 1
        sim.reset()
        self.assertEqual(sim.random_world.frame(399), prior)
        self.assertEqual(sim.random_world.frames, world.frames)
        other = RandomObstacles('random_multi', 20, 5, sim.base, sim.initial, DT)
        self.assertNotEqual(other.frame(0), world.frame(0))
        with self.assertRaises(ValueError):
            RandomObstacles('random_multi', 1, 6, sim.base, sim.initial, DT)

    def test_random_cross_intersects_reference_and_respects_walls(self):
        sim = Simulation(self.data, 'random_cross', obstacle_seed=42)
        self.addCleanup(sim.pool.shutdown)
        world = sim.random_world
        a, b, start, end = world.segments[0]
        mid = (start+end)//2
        self.assertTrue(world.world.free(a, b))
        xy = world.frame(mid)[0][0][:2]
        self.assertLessEqual(np.linalg.norm(xy-sim.initial.derivative(mid*DT)[:2]), .011)
        self.assertFalse(world.free(0, np.array([-1.8,-1.5,.4]), np.array([-1.1,-1.5,.4])))
        self.assertFalse(world.free(0, np.array([5.,2.,.4]), np.array([5.99,2.,.4])))

    def test_backup_must_pass_live_checks_at_same_handover(self):
        from copy import copy
        sim = Simulation(self.data, 'clear')
        self.addCleanup(sim.pool.shutdown)
        primary, wrong, backup = [copy(sim.initial) for _ in range(3)]
        wrong.derivative = lambda t, d=0: np.ones(3)
        primary.backups = [wrong, backup]
        sim.pending = Future()
        sim.pending.set_result((primary, .02, ''))
        with patch.object(sim, 'clear', side_effect=lambda tr,*args: tr is backup) as check:
            self.assertTrue(sim.accept(True))
            self.assertEqual(check.call_count, 2)
        self.assertIs(sim.current, backup)
        self.assertEqual(sim.handovers[0]['backup_index'], 2)
        self.assertIn('discontinuous', sim.events[-1]['reason'])

    def test_lost_braking_reserve_stops_before_handover(self):
        sim = Simulation(self.data, 'clear')
        self.addCleanup(sim.pool.shutdown)
        sim.phase, sim.join, sim.pending = 'REPLAN', 1.4, Future()
        old = sim.pending
        with patch.object(sim, 'brake_duration', side_effect=[None, 2.]):
            sim.advance()
        self.assertTrue(old.cancelled())
        self.assertEqual((sim.phase, sim.brake_time), ('BRAKE', 2.))
        self.assertLess(sim.elapsed, 1.4)
        self.assertIn('reserve', sim.events[-2]['reason'])

    def test_waiting_point_is_rechecked_when_obstacle_approaches(self):
        sim = Simulation(self.data, 'clear')
        self.addCleanup(sim.pool.shutdown)
        sim.phase, sim.pending = 'WAIT', Future()
        with patch('online_sim.observations', side_effect=[
                {0: ([.6,0.,.5],[.2]*3)}, {0: ([.55,0.,.5],[.2]*3)}]):
            sim.advance()
            self.assertEqual(sim.phase, 'WAIT')
            sim.advance()
        self.assertEqual(sim.phase, 'CONFLICT')
        self.assertIn('Waiting point', sim.error)
        self.assertIsNone(sim.pending)
        np.testing.assert_array_equal(sim.trace[-1], sim.trace[0])

    def test_rejected_route_error_survives_failed_brake(self):
        sim = Simulation(self.data, 'clear')
        self.addCleanup(sim.pool.shutdown)
        sim.phase, sim.join, sim.pending = 'REPLAN', 0., Future()
        sim.pending.set_result((None, .1, 'No RRT connection'))
        with patch.object(sim, 'brake_duration', return_value=None):
            sim.advance()
        self.assertEqual(sim.phase, 'CONFLICT')
        self.assertIn('No RRT connection', sim.error)
        self.assertIn('braking', sim.error)

    def test_shorter_stop_only_when_dynamic_limits_allow(self):
        sim = Simulation(self.data, 'clear')
        self.addCleanup(sim.pool.shutdown)
        with patch.object(sim, 'stop_interval_clear', side_effect=lambda a,b,c,d: d < 3.):
            self.assertEqual(sim.brake_duration(5.), 2.)
            sim.current.acceleration_bound = .8
            self.assertIsNone(sim.brake_duration(5.))

    def test_hover_escape_cancel_stale_plan_then_return_to_goal(self):
        sim = Simulation(self.data, 'clear')
        self.addCleanup(sim.pool.shutdown)
        old = Future()
        sim.phase, sim.pending = 'WAIT', old
        with patch('online_sim.observations', side_effect=[
                {0: ([.712,0.,.5],[.2]*3)}, {0: ([.70,0.,.5],[.2]*3)}]):
            sim.advance()
            sim.advance()
        self.assertTrue(old.cancelled())
        self.assertEqual(sim.phase, 'ESCAPE')
        tr = sim.current
        self.assertGreater(tr.rejoin['rrt_nodes'], 2)
        self.assertTrue(sim.clear(tr, 0., tr.total_time, sim.half))
        self.assertLessEqual(tr.velocity_bound, .2)
        self.assertLessEqual(tr.acceleration_bound, .8)
        for t in (0., tr.total_time):
            for d in (1, 2):
                np.testing.assert_allclose(tr.derivative(t, d), np.zeros(3), atol=1e-7)
        for _ in range(650):
            sim.advance()
            if sim.pending:
                sim.pending.result(timeout=10)
            if sim.phase in ('GOAL', 'CONFLICT'):
                break
        self.assertEqual((sim.phase, sim.escapes), ('GOAL', 1))
        np.testing.assert_allclose(sim.trace[-1], [4.,4.,.5], atol=1e-7)
        json.dumps(sim.events, allow_nan=False)

    def test_hover_escape_rejects_unavailable_rrt_route(self):
        sim = Simulation(self.data, 'clear')
        self.addCleanup(sim.pool.shutdown)
        sim.phase = 'HOLD'
        p = Predictor()
        p.box = ([.6,0.,.5], [.2]*3)
        p.velocity = np.array([-.15,0.,0.])
        sim.tracks = {0: p}
        with patch('local_repair.plan', side_effect=RuntimeError('blocked')) as plan:
            sim.hover_step(False)
            self.assertTrue(plan.called)
            self.assertEqual(sim.phase, 'HOLD')
            p.box = ([.43,0.,.5], [.2]*3)
            sim.hover_step(False)
            self.assertEqual(sim.phase, 'CONFLICT')
        self.assertEqual(sim.escapes, 0)

    def test_no_departure_when_approach_is_too_fast(self):
        sim = Simulation(self.data, 'clear')
        self.addCleanup(sim.pool.shutdown)
        sim.phase, sim.pending = 'WAIT', Future()
        with patch('online_sim.observations', side_effect=[
                {0: ([.68,0.,.5],[.2]*3)}, {0: ([.66,0.,.5],[.2]*3)}]):
            sim.advance()
            sim.advance()
        self.assertEqual(sim.escapes, 0)
        self.assertEqual(sim.phase, 'WAIT')
        np.testing.assert_array_equal(sim.trace[0], sim.trace[-1])
