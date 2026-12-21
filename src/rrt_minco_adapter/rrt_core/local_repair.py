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
    i = indices[min(len(indices)-1, int(not prediction.velocity.any()))]
    end = tr.times[i]
    tail = (tr.derivative(end, 1), tr.derivative(end, 2))
    if prediction.velocity.any():
        # Add time ahead of the encounter using a smooth clock. Re-solve
        # MINCO with both physical boundary states, not a scaled endpoint.
        grid = np.linspace(join, end, int(np.ceil(end-join))+1)
        u = np.clip((grid-join)/max(.1, hits[0]-join), 0., 1.)
        knots = np.array([tr.derivative(t) for t in grid])
        fallback = None
        for delay in (1., 2., 4., 6., 7., 8.):
            guide = SimpleNamespace(optimized_knots=knots,
                                    durations=np.diff(grid+delay*u*u*(3-2*u)))
            try:
                patch = MovingTrajectory(guide, scene, *head, end_va=tail, heads=(1.,))
                candidate = splice(patch, tr, i)
                if clear(candidate):
                    candidate.rejoin['method'] = 'retime'
                    # Prefer the same interpolation room as the RRT front end.
                    if prediction.clear(candidate, 0., candidate.total_time, half+.035, rolling=False):
                        return candidate
                    if fallback is None:
                        fallback = candidate
            except (ValueError, np.linalg.LinAlgError):
                continue

        if fallback is not None:
            return fallback

    # Guide the original bidirectional RRT* around the predicted encounter,
    # rather than excluding the complete swept volume from every time slice.
    goal = tr.derivative(end)
    low = np.maximum(scene.low[:2], np.minimum(start[:2], goal[:2])-.65)
    high = np.minimum(scene.high[:2], np.maximum(start[:2], goal[:2])+.65)
    domain = (low[0], high[0], low[1], high[1], *scene.bounds[4:])
    encounter = times[margin.argmin()]-join
    for attempt in range(2):
        box = (np.asarray(center)+prediction.velocity*(encounter+attempt*2.), size)
        local = scene.with_box(box)
        try:
            route, _ = plan(local.padded(.035), start, goal, seed=seed+attempt,
                            sample_bounds=domain, step=.6, connect=1.2, line_bias=.45*attempt,
                            timeout=.055, optimization_time=.005)
            guide = build_trajectory(route, local, speed=.2, acceleration=.8,
                                     time_optimization=False, position_speed_weight=1.,
                                     compact_constraints=True, position_ftol=1e-6)
            patch = MovingTrajectory(guide, scene, *head, end_va=tail)
            candidate = splice(patch, tr, i)
            if clear(candidate):
                candidate.rejoin['method'] = 'rrt_minco'
                return candidate
        except (ValueError, RuntimeError, np.linalg.LinAlgError):
            continue
    return None
