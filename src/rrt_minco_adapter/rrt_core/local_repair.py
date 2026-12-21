"""Local time and space candidates for the RViz simulator only."""
from types import SimpleNamespace
import numpy as np
from local_rrt_core import plan
from moving_minco import MovingTrajectory, splice
from trajectory_backend import build_trajectory


def repair(tr, join, scene, prediction, half, seed):
    # Prediction epoch is the handover instant. Check the shifted suffix too.
    def clear(candidate):
        return prediction.clear(candidate, 0., candidate.total_time, half, rolling=False)

    start = tr.derivative(join)
    head = (tr.derivative(join, 1), tr.derivative(join, 2))
    # Locate the conflict interval for selecting local knots. Only the full
    # Bernstein check, never these samples, can approve a replacement.
    times = np.arange(join, tr.total_time, .2)
    positions = np.array([tr.derivative(t) for t in times])
    center, size = prediction.box
    relative = positions-center-(times-join)[:, None]*prediction.velocity
    margin = (abs(relative)-np.asarray(size)/2-half).max(axis=1)
    hits = times[margin <= .05]
    if not len(hits):
        return None
    indices = np.flatnonzero(tr.times[:-1] > hits[-1]+1.)
    if not len(indices):
        return None
    dynamic = prediction.velocity.any()
    encounter = times[margin.argmin()]-join
    best, best_cost = None, (True, np.inf)
    for attempt in range(3):
        # Try the nearest downstream knot before widening the repair window.
        i = indices[min(attempt, len(indices)-1)]
        end = tr.times[i]
        goal = tr.derivative(end)
        tail = (tr.derivative(end, 1), tr.derivative(end, 2))
        low = np.maximum(scene.low[:2], np.minimum(start[:2], goal[:2])-.65)
        high = np.minimum(scene.high[:2], np.maximum(start[:2], goal[:2])+.65)
        z_min = center[2]+size[2]/2+half[2]+.035
        floor = max(scene.low[2], z_min) if attempt == 0 and z_min < scene.high[2] else scene.low[2]
        domain = (low[0], high[0], low[1], high[1], floor, scene.high[2])

        # Search a crossing route first for a moving box. Its actual passage
        # time must clear the prediction. Also search spatial detours.
        crossing = dynamic and attempt == 0
        box = (np.asarray(center)+prediction.velocity*(encounter+2.*attempt), size)
        local = scene if crossing else scene.with_box(box)
        try:
            route, stats = plan(local.padded(.035), start, goal, seed=seed+attempt,
                                sample_bounds=domain, step=.3 if attempt == 0 else .6,
                                connect=.6 if attempt == 0 else 1.2,
                                line_bias=.45 if attempt == 2 else 0.,
                                timeout=.055, optimization_time=.005)
            guide = build_trajectory(route, local, speed=.2, acceleration=.8,
                                     time_optimization=False, position_speed_weight=1.,
                                     compact_constraints=True, position_ftol=1e-6)
        except (ValueError, RuntimeError, np.linalg.LinAlgError):
            continue

        # Timing changes apply only to knots optimized from this RRT route.
        u = np.clip(np.r_[0., np.cumsum(guide.durations)]/max(.1, hits[0]-join), 0., 1.)
        for delay in ((0., 1., 2., 4., 6., 7., 8.) if crossing else (0.,)):
            timed = SimpleNamespace(optimized_knots=guide.optimized_knots,
                                    durations=guide.durations+delay*np.diff(u*u*(3-2*u)))
            try:
                patch = MovingTrajectory(timed, scene, *head, end_va=tail)
                candidate = splice(patch, tr, i)
            except (ValueError, np.linalg.LinAlgError):
                continue
            if not clear(candidate):
                continue
            # Compare full remaining curves, including the unchanged suffix.
            steps = np.diff(candidate.points, axis=0)
            length = np.linalg.norm(steps, axis=1).sum()
            backtrack = (abs(steps).sum(axis=0)-abs(steps.sum(axis=0))).sum()/2
            # Give one second of remaining time the weight of 2 cm.
            cost = length+backtrack+.02*candidate.total_time
            roomy = not dynamic or prediction.clear(candidate, 0., candidate.total_time,
                                                     half+.035, rolling=False)
            cost = (not roomy, cost)
            if cost < best_cost:
                candidate.rejoin.update(method='rrt_minco', rrt_seed=stats['seed'],
                                        rrt_nodes=stats['nodes'], delay_s=delay,
                                        rrt_route=np.asarray(route).tolist())
                best, best_cost = candidate, cost
            if roomy:
                break
    return best
