"""Local time and space candidates for the RViz simulator only."""
from copy import copy
from functools import lru_cache
from types import SimpleNamespace
import numpy as np
from scipy.optimize import minimize
from scipy.spatial import cKDTree
from minco_trajectory import basis, coefficient_map
from local_rrt_core import plan
from moving_minco import MovingTrajectory, splice
from trajectory_backend import build_trajectory


def curve_cost(candidate):
    """Compare full curves, including changes in heading at the rejoin."""
    steps = np.diff(candidate.points, axis=0)
    lengths = np.linalg.norm(steps, axis=1)
    reversal = (abs(steps).sum(axis=0)-abs(steps.sum(axis=0)))/2
    backtrack = 6*reversal[:2].sum()+reversal[2:].sum()
    moving = lengths > 1e-8  # adjacent pieces repeat their shared endpoint
    tangents = steps[moving]/lengths[moving, None]
    turning = np.linalg.norm(np.diff(tangents, axis=0), axis=1).sum()
    # Equivalent distances: 2 cm per second and 25 cm per unit tangent change.
    return lengths.sum()+backtrack+.02*candidate.total_time+.25*turning, turning


def peak_curvature(points):
    """Three-point curvature on a spatial grid, independent of sample rate."""
    chord = np.r_[0., np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    if chord[-1] < .1:
        return 0.
    grid = np.linspace(0., chord[-1], int(np.ceil(chord[-1]/.02))+1)
    points = np.column_stack([np.interp(grid, chord, axis) for axis in points.T])
    steps = np.diff(points, axis=0)
    unit = steps/np.maximum(np.linalg.norm(steps, axis=1)[:, None], 1e-10)
    span = np.linalg.norm(steps[1:]+steps[:-1], axis=1)
    return float((np.linalg.norm(np.cross(unit[:-1], unit[1:]), axis=1)*2/np.maximum(span, 1e-10)).max())


def sparse_fit(knots):
    chord = np.r_[0., np.cumsum(np.linalg.norm(np.diff(knots, axis=0), axis=1))]
    grid = np.linspace(0., chord[-1], max(3, int(np.ceil(chord[-1]/.8)))+1)
    points = np.column_stack([np.interp(grid, chord, axis) for axis in knots.T])
    return points, np.diff(grid)/.18, (1.,)


_NODES, _WEIGHTS = np.polynomial.legendre.leggauss(3)
_WEIGHTS = _WEIGHTS/2
_JERK = np.array([basis((u+1)/2, 3) for u in _NODES])
_ORDERS = np.arange(1, 6)[:, None]
_FACTORIAL = np.array([1., 2., 6., 24., 120.])[:, None]


def patch_objective(x, knots, durations, head, tail):
    """Minimum-jerk energy with spatial and relative-time trust penalties."""
    n = len(durations)
    points = knots.copy()
    points[1:-1] += x[:-n].reshape(-1, 3)
    dt = durations*(1.+x[-n:])
    boundary = np.vstack((points, *head, *tail))
    coeff = (coefficient_map(dt, True, True)@boundary).reshape(n, 6, 3)
    jerk = _JERK @ coeff
    energy = np.sum((jerk*jerk).sum(axis=2) @ _WEIGHTS / dt**5)
    # Integrating the variation by parts leaves only knot terms (C4).
    # With endpoint PVA fixed, the energy gradient in duration can be
    # evaluated at u=0 using physical derivatives.
    v, a, j, snap, fifth = (coeff[:, 1:]*_FACTORIAL/dt[:, None, None]**_ORDERS).transpose(1, 0, 2)
    dp = -2.*np.diff(fifth, axis=0)
    dt_grad = (2.*(snap*a-fifth*v)-j*j).sum(axis=1)
    # Encourage shorter patches without concentrating delay in one span.
    drift = np.cumsum(dt-durations)
    loss = 2.*energy+.02*dt.sum()+x@x+.1*(drift@drift)
    dt_grad += .1*np.cumsum(drift[::-1])[::-1]
    grad = np.concatenate((2.*dp.ravel(), (2.*dt_grad+.02)*durations))+2.*x
    return loss, grad


def refined_fits(knots, durations, head, tail, old_points, old_times):
    """Warm start at matching arc fractions of the previous MINCO patch."""
    chord = np.r_[0., np.cumsum(np.linalg.norm(np.diff(old_points, axis=0), axis=1))]
    grid = np.r_[0., np.cumsum(np.linalg.norm(np.diff(knots, axis=0), axis=1))]
    if min(chord[-1], grid[-1]) < 1e-8:
        return
    grid *= chord[-1]/grid[-1]
    previous = np.column_stack([np.interp(grid, chord, axis) for axis in old_points.T])
    old_dt = np.diff(np.interp(grid, chord, old_times))
    # Stay local to this RRT branch, including when the old path is blocked.
    warm = np.concatenate(((previous-knots)[1:-1].ravel(), old_dt/durations-1.))
    bounds = [(-.12, .12)]*warm.size
    try:
        result = minimize(patch_objective, np.clip(.25*warm, -.12, .12),
                          args=(knots, durations, head, tail), method='L-BFGS-B',
                          jac=True, bounds=bounds, options={'maxiter': 6, 'maxls': 5})
    except (ValueError, np.linalg.LinAlgError):
        return
    if not result.nit or not np.isfinite(result.x).all():
        return
    n = len(durations)
    for fraction in (1., .5, .25):
        step = fraction*result.x
        points = knots.copy()
        points[1:-1] += step[:-n].reshape(-1, 3)
        yield points, durations*(1.+step[-n:])


def joint_trials(knots, durations, prediction, half, scale, sharp):
    """Direct search in knot and interval space around a certified RRT fit."""
    if len(durations) < 2:
        return
    t = np.r_[0., np.cumsum(durations)]
    center, size = prediction.box
    relative = knots-center-prediction.offset(t)
    gaps = abs(relative)-np.asarray(size)/2-half
    j = 1+np.argmin(gaps[1:-1].max(axis=1))
    # Move the time of closest approach in both directions. Keep positive
    # intervals even if the encounter lies in a short first piece.
    u = np.minimum(t/t[j], 1.)
    weights = np.diff(u*u*(3-2*u))
    shift = scale*min(1., .18*t[j])
    smooth = knots.copy()
    smooth[1:-1] += scale*.22*(knots[:-2]-2*knots[1:-1]+knots[2:])
    # Couple spatial offset to the box motion during the time change.
    # Taper the offset to zero at both fixed boundary states.
    taper = np.minimum(u, (t[-1]-t)/(t[-1]-t[j]))
    if sharp:
        # Long waits concentrated in the first piece can reverse velocity.
        # Move some slack from the entry to subsequent spans.
        lengths = np.linalg.norm(np.diff(smooth, axis=0), axis=1)
        cruise = lengths/.18
        transfer = max(0., durations[0]-cruise[0])
        if transfer > .01:
            for fraction in (.35, .75):
                dt = durations.copy()
                dt[0] -= fraction*transfer
                dt[1:] += fraction*transfer*durations[1:]/durations[1:].sum()
                yield smooth, np.maximum(dt, lengths/.2)
    for delta in (-shift, shift):
        moved = smooth+prediction.offset(t+delta*taper)-prediction.offset(t)
        for points in (smooth, moved):
            lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
            yield points, np.maximum(durations+delta*weights, lengths/.2)


def motion_cost(candidate, reference, tracks, half):
    """Soft costs only. Continuous collision and dynamics checks remain mandatory."""
    # Exact integral of squared jerk via three-point Gauss quadrature.
    c = candidate.coefficients
    jerk = _JERK @ c
    energy = np.sum((jerk*jerk).sum(axis=2) @ _WEIGHTS / candidate.durations**5)
    points = candidate.points.reshape(len(c), -1, 3)
    u = np.linspace(0., 1., points.shape[1])
    times = (candidate.times[:-1, None]+candidate.durations[:, None]*u).ravel()
    risk = 0.
    for p in tracks:
        center, size = p.box
        rel = candidate.points-center-p.offset(times)
        gap = (abs(rel)-np.asarray(size)/2-half).max(axis=1)
        risk += max(0., .1-gap.min())**2
    # Spatial distance to the old path, independent of its time parameter.
    deviation = reference.query(candidate.points[::4])[0].mean()
    return 2.*energy+10.*risk+.4*deviation


def repair(tr, join, scene, prediction, half, seed, others=()):
    # Prediction epoch is the handover instant. Check the shifted suffix too.
    def clear(candidate):
        return (prediction.clear(candidate, 0., candidate.total_time, half, rolling=False)
                and all(p.clear(candidate, 0., candidate.total_time, half) for p in others))

    start = tr.derivative(join)
    head = (tr.derivative(join, 1), tr.derivative(join, 2))
    # Locate the conflict interval for selecting local knots. Only the full
    # Bernstein check, never these samples, can approve a replacement.
    times = np.arange(join, tr.total_time, .2)
    positions = np.array([tr.derivative(t) for t in times])
    center, size = prediction.box
    relative = positions-center-prediction.offset(times-join)
    margin = (abs(relative)-np.asarray(size)/2-half).max(axis=1)
    hits = times[margin <= .05]
    if not len(hits):
        return None
    indices = np.flatnonzero(np.asarray(tr.times) > hits[-1]+1.)
    if not len(indices):
        return None
    dynamic = prediction.moving
    encounter = times[margin.argmin()]-join
    best, best_cost = None, (True, np.inf)
    routes = []
    certified = {}

    def evaluate(path, fit, allow_delay=True):
        nonlocal best, best_cost
        route, stats, _, i, tail, crossing = path
        points, durations, heads = fit
        u = np.clip(np.r_[0., np.cumsum(durations)]/max(.1, hits[0]-join), 0., 1.)
        for delay in ((0., 1., 2., 4., 6., 7., 8.) if crossing and allow_delay else (0.,)):
            timed = SimpleNamespace(optimized_knots=points,
                                    durations=durations+delay*np.diff(u*u*(3-2*u)))
            try:
                patch = MovingTrajectory(timed, scene, *head, end_va=tail, heads=heads)
                candidate = splice(patch, tr, i)
            except (ValueError, np.linalg.LinAlgError):
                continue
            if not clear(candidate):
                continue
            cost, turning = curve_cost(candidate)
            curvature = peak_curvature(candidate.points)
            # Prefer earlier reconnection for otherwise similar routes.
            cost += .08*curvature+.002*(tr.times[i]-tr.times[indices[0]])
            roomy = not dynamic or prediction.clear(candidate, 0., candidate.total_time,
                                                     half+.035, rolling=False)
            cost = (not roomy, cost)
            # Keep the best certified fit per tree, not duplicates of a single route.
            key = stats['seed']
            if key not in certified or cost < certified[key][0]:
                candidate.rejoin.update(method='rrt_minco', rrt_seed=key,
                                        turning=float(turning), curvature=curvature,
                                        keeps_suffix=bool(i < len(tr.durations)),
                                        rrt_nodes=stats['nodes'], delay_s=delay,
                                        rrt_route=np.asarray(route).tolist())
                certified[key] = (cost, candidate)
            if cost < best_cost:
                best, best_cost = candidate, cost
            if roomy:
                break

    for attempt in range(7):
        # Spend two additional high-altitude searches only on severe bends.
        if attempt >= 5 and best is None:
            break
        if attempt >= 3 and best is not None and best.rejoin['turning'] < 1.5*np.pi:
            break
        # Try the nearest downstream knot before widening the repair window.
        i = indices[min(attempt + int(dynamic and bool(others)), len(indices)-1)]
        end = tr.times[i]
        goal = tr.derivative(end)
        tail = (tr.derivative(end, 1), tr.derivative(end, 2))
        low = np.maximum(scene.low[:2], np.minimum(start[:2], goal[:2])-.65)
        high = np.minimum(scene.high[:2], np.maximum(start[:2], goal[:2])+.65)
        z_min = center[2]+size[2]/2+half[2]+.035
        elevated = attempt == 0 or attempt >= 5
        floor = max(scene.low[2], z_min) if elevated and z_min < scene.high[2] else scene.low[2]
        if attempt == 3:
            floor = (scene.low[2]+scene.high[2])/2
        domain = (low[0], high[0], low[1], high[1], floor, scene.high[2])

        # Search a crossing route first for a moving box. Its actual passage
        # time must clear the prediction. Also search spatial detours.
        crossing = dynamic and attempt in (0, 3)
        box = (np.asarray(center)+prediction.offset(encounter+2.*attempt), size)
        local = scene if crossing else scene.with_box(box)
        for other in others:
            if not other.moving or not crossing:
                local = local.with_box(other.forecast(min(encounter, 12.)).box)
        try:
            # Shortcuts repeatedly check identical edges in this immutable snapshot.
            padded = local.padded(.035)
            search = copy(padded)
            search.free = lru_cache(maxsize=2048)(padded.free)
            route, stats = plan(search, tuple(start), tuple(goal), seed=seed+attempt,
                                sample_bounds=domain, step=.3 if elevated else .6,
                                connect=.6 if elevated else 1.2,
                                line_bias=.45 if attempt == 2 else 0.,
                                timeout=.055, optimization_time=.005)
        except (ValueError, RuntimeError, np.linalg.LinAlgError):
            continue
        routes.append((route, stats, local, i, tail, crossing))

        # First solve fixed-knot MINCO directly on each RRT polyline.
        points, durations, heads = sparse_fit(np.asarray(route))
        evaluate(routes[-1], (points, durations, heads))
        # Smooth the RRT knots laterally and test an elevated fit when
        # the box leaves enough overhead room. End states stay fixed.
        if z_min < scene.high[2] and (best is None or best.rejoin['turning'] > 1.5 or best.rejoin['curvature'] > 3.):
            smooth = points.copy()
            smooth[1:-1] = (points[:-2]+6*points[1:-1]+points[2:])/8
            # Keep the RRT altitude as an alternative to climbing.
            if not dynamic:
                dt = np.linalg.norm(np.diff(smooth, axis=0), axis=1)/.18
                evaluate(routes[-1], (smooth, dt, (1.,)), allow_delay=False)
            smooth[1:-1, 2] = np.maximum(smooth[1:-1, 2], min(z_min+.05, scene.high[2]))
            dt = np.linalg.norm(np.diff(smooth, axis=0), axis=1)/.18
            evaluate(routes[-1], (smooth, dt, (1.,)), allow_delay=False)
        if dynamic and others and crossing and (best is None or best.rejoin['curvature'] > 3.):
            # Distribute a crossing delay across shorter spans to avoid
            # stopping and reversing inside one long polynomial piece.
            dense = np.empty((2*len(points)-1, 3))
            dense[::2] = points
            dense[1::2] = (points[:-1]+points[1:])/2
            evaluate(routes[-1], (dense, np.repeat(durations/2, 2), heads))
        if (best is not None and not best_cost[0] and best.rejoin['turning'] < 1.5
                and best.rejoin['curvature'] < 2. and (not dynamic or len(certified) >= 2)):
            break

    # Use corridor-constrained waypoint optimization for difficult turns.
    ranked = sorted(routes, key=lambda r: r[1]['length']-np.linalg.norm(r[0][-1]-start))
    for rank, path in enumerate(ranked):
        if rank >= 1 and best is not None and not best_cost[0] and best.rejoin['curvature'] < 6.:
            break
        if best is not None and best.rejoin['turning'] < 3. and best.rejoin['curvature'] < 4.:
            break
        route, _, local, *_ = path
        try:
            guide = build_trajectory(route, local, speed=.2, acceleration=.8,
                                     time_optimization=False, position_speed_weight=1.,
                                     compact_constraints=True, position_ftol=1e-6)
        except (ValueError, RuntimeError, np.linalg.LinAlgError):
            continue
        evaluate(path, sparse_fit(guide.optimized_knots))
        evaluate(path, (guide.optimized_knots, guide.durations, None))
    if best is None:
        return None
    backups = [c for _, c in sorted(certified.values(), key=lambda entry: entry[0])
               if c is not best][:3]

    # Keep the certified RRT fit unless a revalidated patch improves the score.
    search_scene = scene.padded(.035)
    reference = cKDTree(positions)
    tracks = (prediction, *others)

    def score(candidate):
        cost, turning = curve_cost(candidate)
        curvature = peak_curvature(candidate.points)
        return cost+.08*curvature+motion_cost(candidate, reference, tracks, half), turning, curvature

    initial_cost = score(best)[0]
    value = initial_cost
    i = int(np.searchsorted(tr.times, best.rejoin['rejoin_s']))
    tail = (tr.derivative(tr.times[i], 1), tr.derivative(tr.times[i], 2))
    count = len(best.durations)-(len(tr.durations)-i)
    original_time = best.rejoin['patch_s']
    updates = 0

    def improve(trials, first_only=False):
        nonlocal best, value, updates
        for points, dt in trials:
            guide = SimpleNamespace(optimized_knots=points, durations=dt)
            try:
                patch = MovingTrajectory(guide, search_scene, *head, end_va=tail, heads=(1.,))
                candidate = splice(patch, tr, i)
            except (ValueError, np.linalg.LinAlgError):
                continue
            if not clear(candidate):
                continue
            if dynamic and not best_cost[0] and not prediction.clear(
                    candidate, 0., candidate.total_time, half+.035, rolling=False):
                continue
            cost, turning, curvature = score(candidate)
            if cost < value:
                candidate.rejoin = dict(best.rejoin, **candidate.rejoin)
                candidate.rejoin.update(turning=float(turning), curvature=curvature)
                best, value = candidate, cost
                updates += 1
                if first_only:
                    break

    def patch_knots():
        controls = best.control_points[:count]
        return np.vstack((controls[:, 0], controls[-1, -1]))

    if dynamic:
        for scale in (1., .5):
            if scale < 1. and best.rejoin['curvature'] < 5.:
                break
            improve(joint_trials(patch_knots(), best.durations[:count], prediction, half,
                                 scale, best.rejoin['curvature'] > 5.))

    # Avoid disturbing gentle fits. For a moving threat, preserve the
    # discrete crossing schedule unless there is a sharp bend.
    before_refit = updates
    sharp = best.rejoin['curvature'] >= 3.
    if sharp or (not dynamic and (best.rejoin['turning'] >= 1.5 or best.rejoin['curvature'] >= 2.)):
        knots = patch_knots()
        end = tr.times[i]
        k = np.searchsorted(times, end)
        improve(refined_fits(knots, best.durations[:count], head, tail,
                             np.vstack((positions[:k], knots[-1])), np.r_[times[:k], end]),
                first_only=True)
    best.backups = backups
    best.rejoin.update(continuous=updates > before_refit,
                       joint_before=float(initial_cost), joint_after=float(value),
                       joint_updates=updates, joint_time_change_s=best.rejoin['patch_s']-original_time)
    return best
