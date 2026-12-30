import sys
import unittest
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'rrt_core'))
from predictive_rrt import HALF, sphere_gap, Tracker, Experiment, conflicts, fit, score_route, solve, needs_refinement, rolling_window
from predictive_world import observations, orbit, swing, DT, SWINGS, LARGE_CASES, LARGE_SWINGS, MIXED_CASES, large_map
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

    def test_circle_tracking(self):
        tracker = Tracker()
        frames = observations('circle',42)
        for i in range(101):
            ball = next(frames)[0]
            obj = tracker.update(ball,30)
            self.assertTrue(obj.sphere)
            self.assertAlmostEqual(np.linalg.norm(obj.path[0]-[1.6,.95,1.05]),.75)
            if i >= 10:
                self.assertEqual(obj.model,'CT')
                np.testing.assert_allclose(obj.path[-1],orbit((i+30)*DT),atol=1e-8)
        np.testing.assert_allclose(obj.path[0],orbit(0.),atol=1e-9)

    def test_three_ball_scenes(self):
        for case,model,motion in [('circles','CT',orbit),('pendulum','PEND',swing)]:
            trackers = [Tracker() for _ in range(3)]
            for i,frame in enumerate(observations(case,42)):
                self.assertEqual(set(frame),{0,1,2})
                for key,ball in frame.items():
                    track = trackers[key].update(ball,30)
                    if case=='pendulum':
                        length = np.linalg.norm(track.path-track.pivot,axis=1)
                        np.testing.assert_allclose(length, SWINGS[key][1], atol=1e-9)
                    if i >= 10:
                        self.assertEqual(track.model,model)
                        np.testing.assert_allclose(track.path[-1],motion((i+30)*DT,key),atol=.002)
                if i==60:
                    break

    def test_large_map(self):
        data = dict(scene=dict(bounds=[-2,6,-2,6], resolution=.1),
                    voxels=[[1.05,2.05,.55],[6.05,1.05,.55]])
        expanded = large_map(data)
        self.assertEqual(data['scene']['bounds'],[-2,6,-2,6])
        self.assertEqual(expanded['scene']['bounds'],[-4,12,-4,12])
        self.assertEqual(expanded['scene']['resolution'],.1)
        np.testing.assert_allclose(expanded['voxels'],
                                   [[x,y,.55] for x in (2.05,2.15) for y in (4.05,4.15)])

    def test_large9_goal_clearance(self):
        goal = np.array([11.,6.,.5])
        for frame in observations('large9',42):
            for ball in frame.values():
                self.assertGreater(sphere_gap(goal-ball.center, HALF, ball.size[0]/2),0.)

    def test_mixed_tracks(self):
        for case, count in [('mixed6',3), ('mixed8',5), ('large6',3), ('large9',6)]:
            with self.subTest(case=case):
                self.check_mixed_tracks(case,count)

    def check_mixed_tracks(self,case,count):
        trackers = [Tracker() for _ in range(count+3)]
        for tick, frame in enumerate(observations(case,42)):
            self.assertEqual(set(frame),set(range(count+3)))
            centers = np.array([o.center for o in frame.values()])
            for i, obs in frame.items():
                if i:
                    self.assertGreater(np.linalg.norm(centers[:i]-centers[i],axis=1).min(),.24)
                if tick > 30:
                    continue
                obj = trackers[i].update(obs,30)
                if tick >= 10:
                    t = (tick+30)*DT
                    swings = LARGE_SWINGS if case in LARGE_CASES else SWINGS
                    expected = orbit(t,i,MIXED_CASES[case]) if i<count else swing(t,i-count,swings)
                    self.assertEqual(obj.model,'CT' if i<count else 'PEND')
                    np.testing.assert_allclose(obj.path[-1],expected,atol=.002)

    def test_rope_blocks_passage_above_ball(self):
        tr = SimpleNamespace(times=[0,1], total_time=1., durations=np.ones(1),
                             coefficients=np.zeros((1,6,3)))
        ball = SimpleNamespace(path=np.array([[0.,0.,-.6],[0.,0.,-.6]]),
                               sphere=True, size=np.array([.24]*3), sigma=np.zeros(2))
        self.assertFalse(conflicts(tr,0.,{0:ball}))
        ball.pivot = np.array([0.,0.,.5])
        self.assertEqual(conflicts(tr,0.,{0:ball}),[(0.,0)])

    def test_sphere_sweep_and_corner_clearance(self):
        tr = SimpleNamespace(times=[0,1], total_time=1., durations=np.ones(1),
                             coefficients=np.zeros((1,6,3)))
        ball = SimpleNamespace(path=np.array([[-1.,0,0],[1.,0,0]]), sphere=True,
                               size=np.array([.24]*3), sigma=np.zeros(2))
        self.assertAlmostEqual(conflicts(tr,0.,{0:ball})[0][0],.02895)
        # Inside the bounding cube at the closest point, outside the ball.
        ball.path[:,1:] = [.40,.325]
        self.assertFalse(conflicts(tr,0.,{0:ball}))
        ball.path[:,1:] = [.38,.305]
        self.assertTrue(conflicts(tr,0.,{0:ball}))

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

    def test_local_and_full_compete_from_moving_state(self):
        scene = VoxelScene(dict(scene=dict(bounds=[-2,6,-2,6], resolution=.1),
                                voxels=[[-1.5,-1.5,.1]]))
        tr = fit(scene, [[0,0,.5],[1,0,.5],[2,0,.5],[3,1,.5],[4,1,.5]],
                 [4.,3.,4.,4.], np.zeros((2,3)))
        sim = Experiment(scene,tr)
        self.addCleanup(sim.pool.shutdown)
        obj = Tracker().update(([2.,4.,.4],[.2,.2,.8]),30)
        routes, _, _ = solve(tr,2.,scene,{0:obj},0,2.,5,7,sim.clearance_tree)
        self.assertEqual({r[1].split('_')[0] for r in routes}, {'LOCAL','FULL'})
        self.assertGreater(np.linalg.norm(tr.derivative(2.,1)),.2)
        for score, name, curve, stats in routes:
            self.assertEqual(score, score_route(curve.metrics))
            for k in range(3):
                np.testing.assert_allclose(curve.derivative(0,k),tr.derivative(2.,k),atol=1e-6)
                np.testing.assert_allclose(curve.derivative(curve.total_time,k),
                                           tr.derivative(tr.total_time,k),atol=1e-6)
            if name.startswith('FULL'):
                np.testing.assert_allclose(stats['route'][-1],[4,1,.5],atol=1e-6)
                self.assertFalse(hasattr(curve,'rejoin'))
            else:
                self.assertLess(curve.rejoin['rejoin_s'],tr.total_time)
        sim.elapsed = 2.
        sim.pending = list(reversed(routes))
        self.assertTrue(sim.commit())
        self.assertEqual(sim.events[-1]['route'],routes[0][1])
        self.assertTrue(sim.selected.startswith('FULL'))

    def test_score_penalizes_each_cost(self):
        m = dict(length_m=5.,backtrack_m=.1,duration_s=12.,mean_jerk_sq=.4,curvature=2.,
                 static_risk=.2,dynamic_risk=.2,compute_ms=20.)
        for key in m:
            worse = dict(m)
            worse[key] *= 2
            self.assertGreater(score_route(worse),score_route(m))

    def test_refinement_keeps_original_candidate(self):
        scene = VoxelScene(dict(scene=dict(bounds=[-2,6,-2,6], resolution=.1),
                                voxels=[[-1.5,-1.5,.1]]))
        curve = fit(scene, [[0,0,.5],[1,0,.5]], [4.], np.zeros((2,3)))
        curve.metrics = dict(length_m=1., curvature=.1, backtrack_m=0.)
        self.assertFalse(needs_refinement(curve))
        for key, value in [('length_m',1.4),('curvature',6.),('backtrack_m',.1)]:
            altered = SimpleNamespace(points=curve.points, metrics=dict(curve.metrics))
            altered.metrics[key] = value
            self.assertTrue(needs_refinement(altered))
        sim = Experiment(scene,curve)
        self.addCleanup(sim.pool.shutdown)
        sim.pending = [(1., 'FULL_LEFT', curve, None)]
        sim.future = Future()
        sim.future.set_result(([], [], .02))
        sim.poll()
        self.assertEqual(sim.phase, 'PENDING')
        self.assertIs(sim.pending[0][2], curve)

    def rolling_sim(self):
        scene = VoxelScene(dict(scene=dict(bounds=[-2,6,-2,6], resolution=.1),
                                voxels=[[-1.5,-1.5,.1]]))
        tr = fit(scene, [[0,0,.5],[1,0,.5],[2,0,.5],[3,0,.5]],
                 [4.,3.,4.], np.zeros((2,3)))
        sim = Experiment(scene,tr)
        self.addCleanup(sim.pool.shutdown)
        return sim

    def test_rolling_prefix(self):
        sim = self.rolling_sim()
        window = rolling_window(sim.tr,0.,None)
        self.assertAlmostEqual(window.length,.8)
        self.assertAlmostEqual(sim.tr.derivative(window.end)[0],2.,places=3)
        later = rolling_window(sim.tr,2.,.6)
        self.assertGreater(later.end,window.end)
        self.assertAlmostEqual(later.safe,2.5)
        self.assertLessEqual(later.length,.8)
        np.testing.assert_allclose(later.guide[-1],sim.tr.derivative(2.5),atol=1e-8)
        self.assertLessEqual(rolling_window(sim.tr,2.,None,1.).safe,3.)

    def test_planner_timeout_uses_reserved_stop(self):
        sim = self.rolling_sim()
        for _ in range(21):
            sim.step({})
        self.assertEqual(sim.attempts,0)
        reserved = sim.backup
        self.assertIsNotNone(reserved)
        late = Future()
        sim.future, sim.deadline = late, sim.tick+1
        # This observation blocks the original motion beyond the braking point.
        sim.step({0: ([1.45,0.,.5],[.2,.2,.8])})
        self.assertTrue(late.cancelled())
        self.assertEqual(sim.phase,'BRAKING')
        self.assertIs(sim.tr,reserved)
        self.assertTrue(sim.events[-1]['prepared'])
        for k in range(3):
            np.testing.assert_allclose(reserved.derivative(0,k),
                                       sim.initial.derivative(sim.tick*.1,k),atol=1e-6)
        for k in (1,2):
            np.testing.assert_allclose(reserved.derivative(reserved.total_time,k),0.,atol=1e-6)

    def test_new_obstacle_invalidates_backup(self):
        sim = self.rolling_sim()
        for _ in range(21):
            sim.step({})
        old = sim.backup
        self.assertIsNotNone(old)
        sim.tick += 1
        sim.elapsed += .1
        self.assertIs(sim.take_backup(),old)
        sim.tracks = {0:Tracker().update((old.points[-1],[.2,.2,.8]),30)}
        self.assertIsNone(sim.take_backup())
        sim.tracks = {}
        sim.tick += 1
        self.assertIsNone(sim.take_backup())

    def waiting_sim(self):
        sim = self.rolling_sim()
        sim.realtime = False
        for frame in observations('blocked',42):
            sim.step(frame)
            if sim.phase == 'WAITING' or sim.done or sim.tick >= 100:
                break
        self.assertEqual(sim.phase,'WAITING')
        for _ in range(10):
            sim.step(frame)
            self.assertEqual(sim.phase,'WAITING')
            np.testing.assert_allclose(sim.trace[-1],sim.trace[-2],atol=1e-8)
        return sim

    def test_resume_after_gap(self):
        sim = self.waiting_sim()
        for _ in range(300):
            sim.step({})
            if sim.done:
                break
        self.assertEqual(sim.phase,'GOAL')
        resume = next(e for e in sim.events if e.get('route') == 'RESUME')
        self.assertLessEqual(max(resume['pva']),1e-6)

    def test_threatened_wait(self):
        sim = self.waiting_sim()
        sim.step({1: (sim.trace[-1],[.2,.2,.8])})
        self.assertTrue(sim.done)
        self.assertEqual(sim.phase,'CONFLICT')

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
