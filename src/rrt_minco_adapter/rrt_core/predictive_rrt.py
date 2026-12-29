"""Prediction, asynchronous local RRT*/MINCO and timestamped handovers (simulation only)."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace
from time import perf_counter

import numpy as np
from scipy.spatial import cKDTree
from local_repair import peak_curvature
from local_rrt_core import plan
from moving_minco import MovingTrajectory, splice
from preview_3d import channel_sampler, plan_trajectory
from predictive_world import DT, Sphere, Pendulum

SPEED, ACC = .5, .8
WINDOW_M, GUIDE_M = 2., .8
YIELD_STEPS, WAIT_STEPS = round(6./DT), round(12./DT)
HALF = np.array([.3, .3, .225])


def positions(tr, times):
    t = np.clip(times, 0., tr.total_time)
    idx = np.minimum(np.searchsorted(tr.times, t, side='right')-1, len(tr.durations)-1)
    u = (t-np.asarray(tr.times)[idx])/tr.durations[idx]
    return np.einsum('ij,ijk->ik', u[:, None]**np.arange(6), tr.coefficients[idx])


def predict_swing(history, pivot, steps):
    # Infer the swing plane, length, angle and angular speed from observations.
    relative = np.asarray(history)-pivot
    length = np.linalg.norm(relative[-1])
    horizontal = relative[:, :2]
    axis = horizontal[np.argmax(np.linalg.norm(horizontal,axis=1))]
    axis = axis/max(np.linalg.norm(axis),1e-12)
    angle = np.arctan2(horizontal@axis, -relative[:,2])
    theta = angle[-1]
    g = 9.81/length
    omega = 0.
    if len(angle) >= 2:
        # Correct the secant velocity for the acceleration over the last frame.
        omega = ((theta-angle[-2])/DT-.5*DT*g*np.sin(theta))/(1.-g*np.cos(theta)*DT**2/6)
    angles = [theta]
    h = DT/5
    for _ in range(steps):
        for _ in range(5):
            omega -= .5*h*g*np.sin(theta)
            theta += h*omega
            omega -= .5*h*g*np.sin(theta)
        angles.append(theta)
    return pivot+length*np.c_[np.sin(angles)[:,None]*axis, -np.cos(angles)]


def tether_box(center, pivot):
    # Conservative enclosure of the entire 2 cm thick rope at each frame.
    return (center+pivot)*.5, abs(center-pivot)*.5+.01


class Tracker:
    def __init__(self):
        self.history = deque(maxlen=7)
        self.errors = np.zeros(3)
        self.next = self.orbit = None

    def update(self, box, steps):
        self.orbit = None
        p, size = map(np.asarray, box[:2])
        if self.next is not None and len(self.history) >= 2:
            self.errors = .45*self.errors+.55*np.linalg.norm(p-self.next, axis=1)
        self.history.append(p)
        v = np.diff(self.history, axis=0)/DT
        vel = v[-1] if len(v) else np.zeros(3)
        if isinstance(box, Pendulum):
            pivot = np.asarray(box.pivot)
            path = predict_swing(self.history, pivot, steps)
            padding = .02*DT*np.arange(steps+1)
            return SimpleNamespace(path=path, size=size, sigma=padding, model='PEND',
                                   v=vel, samples=len(v)+1, sphere=True, pivot=pivot)
        acc = np.zeros(3)
        omega = 0.
        if len(v) >= 3:
            a = np.diff(v[-3:], axis=0)/DT
            if np.linalg.norm(a[0]-a[1]) < .25:
                acc = a.mean(axis=0)
            angles = np.unwrap(np.arctan2(v[-3:, 1], v[-3:, 0]))
            rates = np.diff(angles)/DT
            if abs(np.diff(rates)[0]) < .25 and min(np.linalg.norm(v[-3:], axis=1)) > .03:
                omega = np.clip(rates.mean(), -3., 3.)
        t = np.arange(steps+1)[:, None]*DT
        cv = p+t*vel
        ca = cv+.5*t*(t+DT)*acc
        angles = omega*t[1:, 0]
        c, s = np.cos(angles), np.sin(angles)
        ct = cv.copy()
        ct[1:, :2] = p[:2]+DT*np.cumsum(np.c_[c*vel[0]-s*vel[1], s*vel[0]+c*vel[1]], axis=0)
        models = np.array([cv, ca, ct])
        self.next = models[:, 1]
        # Penalize complexity in ties. One-step residuals select the motion model.
        k = int(np.argmin(self.errors+[0., .00001, .000005]))
        sigma = (.012+min(.18, self.errors[k]/DT))*t[:, 0]
        # Longer lookahead only for yielding to an established circular track.
        if k == 2 and isinstance(box, Sphere) and len(v) >= 6 and self.errors[k] < .002:
            u = np.arange(1, WAIT_STEPS+1)*DT
            c,s = np.cos(omega*u), np.sin(omega*u)
            xy = DT*np.cumsum(np.c_[c*vel[0]-s*vel[1], s*vel[0]+c*vel[1]],axis=0)
            path = np.vstack((p,p+np.c_[xy,u*vel[2]]))
            self.orbit = SimpleNamespace(path=path, size=size, sphere=True,
                                         sigma=np.arange(WAIT_STEPS+1)*sigma[1])
        return SimpleNamespace(path=models[k], size=size, sigma=sigma, model=('CV','CA','CT')[k],
                               v=vel, samples=len(v)+1, sphere=isinstance(box, Sphere))


def sphere_gap(relative, half, radius):
    """Signed separation of a ball from an axis-aligned vehicle envelope."""
    return np.linalg.norm(np.maximum(abs(relative)-half, 0.), axis=-1)-radius


def sphere_entry(p, delta, radius):
    # Split the relative chord at the vehicle's six faces. In each interval
    # the squared distance to the box is a quadratic in normalized time.
    cuts = [0., 1.]
    for x, dx, h in zip(p, delta, HALF):
        if abs(dx) > 1e-12:
            cuts.extend(u for u in ((-h-x)/dx, (h-x)/dx) if 0. < u < 1.)
    cuts.sort()
    for lo, hi in zip(cuts, cuts[1:]):
        mid = p+delta*((lo+hi)/2)
        active = abs(mid) > HALF
        offset = (p+delta*lo-np.sign(mid)*HALF)*active
        v = delta*active
        a, b, c = v@v, offset@v, offset@offset-radius**2
        if c <= 1e-12:
            return lo
        disc = b*b-a*c
        if b < 0 and disc >= -1e-14:
            root = c/(-b+np.sqrt(max(0., disc)))
            if root <= hi-lo+1e-12:
                return lo+root
    return None


def box_hits(rel, h):
    delta = np.diff(rel, axis=0)
    still = abs(delta) < 1e-12
    a = (-h-rel[:-1])/np.where(still, 1., delta)
    b = (h-rel[:-1])/np.where(still, 1., delta)
    enter = np.maximum(0., np.where(still, -np.inf, np.minimum(a,b)).max(axis=1))
    leave = np.minimum(1., np.where(still, np.inf, np.maximum(a,b)).min(axis=1))
    hit = np.flatnonzero((enter <= leave) & ~np.any(still & (abs(rel[:-1]) > h), axis=1))
    return hit, enter, delta


def conflicts(tr, start, tracks, delay=0, count=None):
    """Intersect relative chords with inflated boxes, including between samples.
    For bounded acceleration the deviation from a chord is <= a*dt^2/8.
    Box forecasts are piecewise linear, padding grows over each interval.
    """
    result = []
    for key, obj in tracks.items():
        path = obj.path[delay:]
        if count is not None:
            path = path[:count+1]
        if len(path) < 2:
            continue
        rel = positions(tr, start+DT*np.arange(len(path)))-path
        h = HALF+obj.size/2+ACC*DT**2/8+obj.sigma[delay+1:delay+len(path), None]
        hit, enter, delta = box_hits(rel, h)
        if hasattr(obj,'pivot'):
            center, half = tether_box(path, obj.pivot)
            extent = np.maximum(half[:-1],half[1:])+h-obj.size/2
            ids, entry, _ = box_hits(rel+path-center, extent)
            if len(ids):
                result.append(((ids[0]+entry[ids[0]])*DT, key))
        if getattr(obj, 'sphere', False):
            # The bounding box above is only a broad-phase filter.
            for j in hit:
                entry = sphere_entry(rel[j], delta[j], h[j,0]-HALF[0])
                if entry is not None:
                    result.append(((j+entry)*DT, key))
                    break
        elif len(hit):
            result.append(((hit[0]+enter[hit[0]])*DT, key))
    return sorted(result)


def fit(scene, points, dt, head, tail=None):
    guide = SimpleNamespace(optimized_knots=np.asarray(points), durations=np.asarray(dt))
    return MovingTrajectory(guide, scene, *head, end_va=tail, heads=(1.,), max_speed=SPEED)


def rolling_window(tr, elapsed, ttc, forecast_s=np.inf):
    # Chord lengths approximate arc length. These samples only select the
    # search horizon and guide, never replace continuous collision checks.
    ts = np.arange(elapsed, tr.total_time, DT)
    ts = np.r_[ts, tr.total_time]
    points = positions(tr, ts)
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    end = np.interp(WINDOW_M, distance, ts)
    safe = min(np.interp(GUIDE_M, distance, ts), elapsed+forecast_s,
               elapsed+max(0., ttc-DT) if ttc is not None else end)
    return SimpleNamespace(end=end, safe=safe,
                           guide=points[ts <= safe+1e-9],
                           length=np.interp(safe, ts, distance))


def inherited_sampler(base, guide):
    # A soft bias: no mandatory waypoint and no requirement to return to the guide.
    def sample(rng):
        if len(guide) > 1 and rng.random() < .25:
            return tuple(guide[rng.randrange(1,len(guide))])
        return base(rng)
    return sample


def verified_stop(stop, tracks, delay=0):
    if stop is None:
        return False
    if not tracks:
        return True
    steps = int(np.ceil(stop.total_time/DT))+3
    return (all(len(obj.path) > steps+delay for obj in tracks.values())
            and not conflicts(stop, 0., tracks, delay, steps))


def brake(tr, at, scene, tracks, delay=0):
    p, v, a = [tr.derivative(at, k) for k in range(3)]
    for duration in (.65, 1., 1.4, 1.9):
        try:
            stop = fit(scene, [p, p+v*duration/2+a*duration**2/12], [duration], (v,a))
        except ValueError:
            continue
        if verified_stop(stop, tracks, delay):
            return stop
    return None


def spans_workspace(scene, obj, start, goal):
    extent = obj.size/2+HALF
    spans = (obj.path[0]-extent <= scene.low) & (obj.path[0]+extent >= scene.high)
    opposite = (start-obj.path[0])*(goal-obj.path[0]) < 0
    return any(opposite[i] and np.delete(spans, i).all() for i in range(3))


def restart_path(scene, tracks, start, goal, seed):
    began = perf_counter()
    for obj in tracks.values():
        if np.linalg.norm(obj.v) < .01:
            if spans_workspace(scene, obj, start, goal):
                return [], [], perf_counter()-began
            scene = scene.with_box((obj.path[0],obj.size))
    try:
        curve = plan_trajectory({}, seed=seed, start=start, goal=goal, online=True,
                                scene=scene, max_speed=SPEED)
    except (ValueError, RuntimeError, np.linalg.LinAlgError):
        return [], [], perf_counter()-began
    return [(0., 'RESUME', curve, curve.rejoin)], [curve.rejoin], perf_counter()-began


def score_route(metrics):
    # Dimensionless costs, lower is better. Saturate the solve-time term at 100 ms.
    smooth = .5*(metrics['mean_jerk_sq']/4 + metrics['curvature']/4)
    return (.25*(metrics['length_m'] + 2*metrics['backtrack_m'])/6 + .30*metrics['duration_s']/14 +
            .18*smooth + .22*max(metrics['static_risk'], metrics['dynamic_risk']) +
            .05*min(metrics['compute_ms']/100, 1.))


def proximity(gap):
    costs = np.clip(1.-gap/.2, 0., 1.)
    return .5*(costs.max()+costs.mean())


def dynamic_risk(curve, tracks, delay):
    hazard = 0.
    for obj in tracks.values():
        future = obj.path[delay:]
        relative = positions(curve, DT*np.arange(len(future)))-future
        if obj.sphere:
            gap = sphere_gap(relative, HALF, obj.size[0]/2)-obj.sigma[delay:]
        else:
            gap = (abs(relative)-obj.size/2-HALF).max(axis=1)-obj.sigma[delay:]
        if hasattr(obj,'pivot'):
            center, half = tether_box(future, obj.pivot)
            rope_gap = (abs(relative+future-center)-half-HALF).max(axis=1)-obj.sigma[delay:]
            gap = np.minimum(gap, rope_gap)
        hazard = max(hazard, proximity(gap))
        # A swinging ball repeatedly revisits the same opening. Penalize
        # delaying passage into its observed sweep beyond this forecast.
        if hasattr(obj,'pivot') and curve.total_time > (len(future)-1)*DT:
            later = positions(curve, np.linspace((len(future)-1)*DT, curve.total_time, 48))
            separation = abs(later[:,None]-future)-HALF-obj.size/2
            if np.min(separation.max(axis=2)) < 0.:
                hazard = max(hazard, 2.)
        # A nearly stationary obstacle can remain across the path just beyond
        # the prediction window. Penalize postponing the same crossing.
        if np.linalg.norm(obj.v) < .05 and curve.total_time > (len(future)-1)*DT:
            later = positions(curve, np.linspace((len(future)-1)*DT, curve.total_time, 48))
            if obj.sphere:
                residual = sphere_gap(later-future[-1], HALF, obj.size[0]/2).min()
            else:
                residual = (abs(later-future[-1])-obj.size/2-HALF).max(axis=1).min()
            hazard = max(hazard, np.clip(1.-residual/.2,0.,2.))
    return hazard


def needs_refinement(path):
    direct = np.linalg.norm(path.points[-1]-path.points[0])
    return (path.metrics['length_m'] > 1.25*direct or path.metrics['curvature'] > 4.
            or path.metrics['backtrack_m'] > .05)


def evaluate_quality(curve, scene, clearance_tree, tracks, delay, compute_ms):
    # Compare the entire remaining flight, including any unchanged suffix.
    # Exact integral of squared jerk for each normalized quintic.
    c = curve.coefficients
    jerk = c[:, 3:]*np.array([6.,24.,60.])[None,:,None]
    powers = np.arange(3)
    integral = np.einsum('ijk,ilk,jl,i->', jerk, jerk,
                         1./(1+powers[:,None]+powers), curve.durations**-5)
    # Clearance samples only rank trajectories that already passed certification.
    pts = positions(curve, np.linspace(0.,curve.total_time,65))
    # Scaled L-infinity finds the closest inflated voxel. The shortest
    # half-axis converts relative separation to a conservative metre estimate.
    dist = clearance_tree.query(pts/scene.half, p=np.inf)[0]
    static = proximity((dist-1.)*scene.half.min())
    dynamic = dynamic_risk(curve, tracks, delay)
    distances = np.linalg.norm(curve.points-curve.points[-1],axis=1)
    return dict(length_m=np.linalg.norm(np.diff(curve.points,axis=0),axis=1).sum(),
                backtrack_m=np.maximum(np.diff(distances), 0.).sum(),
                duration_s=curve.total_time, mean_jerk_sq=integral/curve.total_time,
                curvature=peak_curvature(curve.points), static_risk=static,
                dynamic_risk=dynamic, compute_ms=compute_ms)


def solve(tr, join, scene, tracks, key, hit, delay, seed, clearance_tree):
    began = perf_counter()
    obj = tracks[key]
    if not obj.v.any() and spans_workspace(scene, obj, tr.derivative(join), tr.derivative(tr.total_time)):
        return [], [], perf_counter()-began
    aim = min(len(obj.path)-1, int(round(hit/DT)))
    start = tr.derivative(join)
    head = (tr.derivative(join, 1), tr.derivative(join, 2))
    window = rolling_window(tr, join, hit-delay*DT, (len(obj.path)-1-delay)*DT)
    # Pick a knot near the moving horizon, beyond the predicted encounter.
    idx = max(np.searchsorted(tr.times, join+max(0., hit-delay*DT)+.5),
              np.searchsorted(tr.times, window.end, side='right')-1)
    idx = min(len(tr.times)-1, idx)
    end = tr.times[idx]
    tail = (tr.derivative(end, 1), tr.derivative(end, 2))
    goal = tr.derivative(end)
    times = np.linspace(join, end, max(4, int((end-join)/.55)+1))
    knots = positions(tr, times)
    destination = tr.derivative(tr.total_time)
    candidates = []
    searches = []

    def evaluate(name, points, durations, stats=None, full=False, search_ms=0.):
        if name == 'LOCAL_TIME' and head[0]@obj.v < -.8*np.linalg.norm(head[0])*np.linalg.norm(obj.v):
            return
        started = perf_counter()
        try:
            if full:
                # Free terminal approach, at rest at the mission goal. No splice.
                candidate = fit(scene, points, durations, head)
            else:
                candidate = splice(fit(scene, points, durations, head, tail), tr, idx)
        except (ValueError, np.linalg.LinAlgError):
            return
        if conflicts(candidate, 0., tracks, delay):
            return
        ms = search_ms + (perf_counter()-started)*1000
        candidate.metrics = evaluate_quality(candidate, scene, clearance_tree, tracks, delay, ms)
        candidates.append((score_route(candidate.metrics), name, candidate, stats))

    # Retiming uses only knots sampled on the original RRT trajectory.
    # Slow earlier on the existing curve, then regain the downstream speed.
    for stretch in (1.4, 2., 2.6):
        # Trapezoidal speed profile with smooth ramps, refit under PVA constraints.
        dt = np.linspace(0., end-join+stretch, 18)
        ramp = 1.3
        rest = stretch/.88-ramp
        def integral(t):
            u = np.clip(t/ramp, 0., 1.)
            return ramp*u**3*(1.-.5*u)+np.maximum(0., t-ramp)
        progress = dt-.88*(integral(dt)-integral(dt-ramp-rest))
        evaluate('LOCAL_TIME', positions(tr,join+progress), np.diff(dt))
    u = np.linspace(0., 1., len(times))
    for extra in (.6, 1.2, 2., 3., 4.):
        evaluate('LOCAL_TIME', knots, np.diff(times+extra*u*u*(3.-2*u)))

    # A short encounter snapshot guides each spatial search. Approval uses
    # all predicted tracks over time, never a union of their entire sweeps.
    local = scene.with_box((obj.path[aim], obj.size)).padded(.015)
    if hasattr(obj,'pivot'):
        center, half = tether_box(obj.path[aim], obj.pivot)
        local = local.with_box((center, 2*half))
    # When the next rejoin knot is the destination the spatial searches coincide.
    targets = [(True, destination)]
    if idx < len(tr.times)-1:
        targets.insert(0, (False, goal))
    for full, target in targets:
        for i, (bias, side) in enumerate((('LEFT',1), ('RIGHT',-1), ('OVER',0))):
            name = ('FULL_' if full else 'LOCAL_')+bias
            began_search = perf_counter()
            try:
                sampler = channel_sampler(local,start,target,side)
                # Preserve independent lateral searches for route diversity.
                if side == 0:
                    sampler = inherited_sampler(sampler, window.guide)
                route, stats = plan(local, start, target, seed=seed+i, iterations=450,
                                    guide_sample=sampler,
                                    timeout=.018, optimization_time=.002, step=.4, connect=.8)
            except (RuntimeError, ValueError):
                searches.append(dict(bias=name, found=False))
                continue
            stats.update(bias=name, found=True, route=np.asarray(route).tolist())
            searches.append(stats)
            ds = np.diff(route, axis=0)
            dt = np.maximum(np.linalg.norm(ds,axis=1)/.43, abs(ds[:,2])/.13)
            search_ms = (perf_counter()-began_search)*1000
            evaluate(name, route, dt, stats, full, search_ms)
            # Redistribute time near the RRT corner. Preserve both endpoint states.
            if full or len(route) > 2:
                dense = np.empty((2*len(route)-1, 3))
                dense[::2] = route
                dense[1::2] = .5*(np.asarray(route[1:])+route[:-1])
                evaluate(name, dense, np.repeat(dt/2, 2), stats, full, search_ms)
    return sorted(candidates, key=lambda x:x[0]), searches, perf_counter()-began


class Experiment:
    """step() receives one timestamped observation. No access to the world generator."""
    def __init__(self, scene, initial, seed=7, horizon=3., realtime=True, reactive=False):
        if not 1 <= horizon <= 3:
            raise ValueError('horizon must be 1..3 s')
        self.scene, self.initial, self.tr = scene, initial, initial
        self.clearance_tree = cKDTree(scene.points/scene.half)
        self.seed, self.steps = seed, round(horizon/DT)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.realtime, self.reactive = realtime, reactive
        self.events, self.costs, self.trace = [], [], []
        self.history, self.tracks = {}, {}
        self.future = self.ttc = self.threat = None
        self.phase, self.elapsed, self.tick = 'TRACKING', 0., -1
        self.switches = self.cancels = self.brakes = self.attempts = 0
        self.pending, self.selected = [], ''
        self.done = False
        self.next_try = 0
        self.orbits = {}
        self.refreshed = False
        self.backup = None
        self.backup_tick = -1
        self.backup_count = 0
        self.window = rolling_window(initial, 0., None)

    def event(self, name, **fields):
        if name in ('HOLD','CONFLICT','TIMEOUT','GOAL'):
            self.backup = None
            self.pending, self.selected = [], ''
            if self.future:
                self.future.cancel()
                self.future = None
        self.phase = name
        self.events.append(dict(t=self.tick*DT, state=name, **fields))

    def discard(self, reason):
        if self.future:
            self.future.cancel()
        self.future = None
        self.pending = []
        self.selected = ''
        self.cancels += 1
        self.event('CANCELLED', reason=reason)

    def start(self, lead, refresh=False):
        self.refreshed = refresh
        self.attempts += 1
        if not refresh:
            self.deadline = self.tick+lead
            self.join = self.elapsed+lead*DT
            self.selected = ''
        self.event('REFINING' if refresh else 'PREPLANNING', ttc=self.ttc,
                   obstacle=self.threat, deadline=self.deadline*DT,
                   window_end=self.window.end, safe_guide_m=self.window.length,
                   predicted_contact_s=self.tick*DT+self.ttc, lead_s=lead*DT)
        self.future = self.pool.submit(solve, self.tr, self.join, self.scene,
                                       self.tracks, self.threat, self.ttc, lead,
                                       self.seed + (3 if refresh else 0), self.clearance_tree)
        self.submitted = self.tick

    def poll(self):
        if not self.future:
            return
        if self.realtime and not self.future.done():
            return
        waiting = self.phase == "WAITING"
        routes, searches, cost = self.future.result()
        if not self.realtime and (self.tick-self.submitted)*DT < cost:
            return
        self.future = None
        self.costs.append(cost*1000)
        # A second search uses newer observations at the same handover.
        # Keep the first solution available even if the refinement fails.
        routes = sorted(self.pending+routes, key=lambda r:r[0])
        self.pending = routes
        if routes and not waiting:
            self.selected = routes[0][1]
        self.event('PENDING' if routes else 'NO_SOLUTION', ms=cost*1000, searches=searches,
                   candidates=[(r[1],r[0]) for r in routes],
                   metrics=[getattr(r[2], 'metrics', None) for r in routes])
        self.next_try = self.tick+(5 if waiting else 2)

    def prepare_backup(self):
        # Reserve a branch from exactly the next command state. Never reuse it
        # across trajectory switches or after its handover tick has passed.
        self.backup = None
        if self.elapsed+DT >= self.tr.total_time or (self.ttc is not None and self.ttc <= DT):
            return
        self.backup = brake(self.tr, self.elapsed+DT, self.scene, self.tracks, 1)
        if self.backup is not None:
            self.backup_tick = self.tick+1
            self.backup_count += 1

    def take_backup(self):
        stop = self.backup
        if stop is None or self.backup_tick != self.tick:
            return None
        if not verified_stop(stop, self.tracks):
            return None
        if any(np.linalg.norm(stop.derivative(0,k)-self.tr.derivative(self.elapsed,k)) > 1e-6
               for k in range(3)):
            return None
        return stop

    def intervene(self, stop, prepared=False):
        if self.pending or self.future:
            self.discard('braking deadline')
        if stop is None:
            self.event('CONFLICT', reason='No verified stop')
            self.done = True
            return
        self.backup = None
        self.tr, self.elapsed = stop, 0.
        self.window = rolling_window(stop, 0., None)
        self.brakes += 1
        self.selected = 'BRAKE'
        self.event('BRAKING', prepared=prepared, duration_s=stop.total_time)

    def commit(self):
        # At handover the forecast now extends beyond the original horizon.
        viable = []
        for score, name, path, stats in self.pending:
            if conflicts(path, 0., self.tracks):
                continue
            if hasattr(path, 'metrics'):
                path.metrics = dict(path.metrics, dynamic_risk=dynamic_risk(path, self.tracks, 0))
                score = score_route(path.metrics)
            viable.append((score, name, path, stats))
        viable.sort(key=lambda r:r[0])
        for score, name, path, stats in viable:
            err = [np.linalg.norm(self.tr.derivative(self.elapsed,k)-path.derivative(0,k))
                   for k in range(3)]
            if max(err) <= 1e-6:
                if self.future:
                    self.future.cancel()
                    self.future = None
                self.tr, self.elapsed = path, 0.
                old_ttc = self.ttc
                self.ttc, self.threat = None, None
                self.window = rolling_window(path, 0., None, self.steps*DT)
                self.prepare_backup()
                self.selected, self.pending = name, []
                self.switches += 1
                self.event('SWITCHING', route=name, pva=err, rrt=stats, ttc=old_ttc,
                           rejoin_pva=getattr(path,'rejoin',{}).get('rejoin_errors'),
                           metrics=getattr(path,'metrics',None), score=score,
                           ranking=[(r[1],r[0]) for r in viable])
                return True
        return False

    def wait_for_gap(self):
        if self.future:
            self.poll()
        # Keep the original departure route and a second RRT option around
        # the predicted blocker. Retest both from rest at the current time.
        forecast = self.orbits.copy()
        if self.pending:
            for key,obj in self.tracks.items():
                if hasattr(obj,'pivot') and obj.samples >= 3:
                    path = predict_swing(self.history[key].history, obj.pivot, WAIT_STEPS)
                    forecast[key] = SimpleNamespace(path=path, pivot=obj.pivot, size=obj.size,
                                                    sphere=True, sigma=.02*DT*np.arange(WAIT_STEPS+1))
        obstacle = None
        for route in self.pending:
            path = route[2]
            hits = conflicts(path,0.,forecast,count=int(np.ceil(path.total_time/DT))+self.steps)
            if not hits:
                hits = conflicts(path,0.,self.tracks)
            if not hits:
                self.pending = [route]
                if self.commit():
                    return
            elif obstacle is None:
                t,key = hits[0]
                obj = forecast.get(key,self.tracks[key])
                obstacle = (obj.path[round(t/DT)],obj.size)
        if not self.future and self.tick >= self.next_try:
            scene = self.scene
            if obstacle is not None:
                scene = scene.with_box(obstacle)
            self.pending = self.pending[:1]
            self.attempts += 1
            self.join = self.elapsed
            self.submitted = self.tick
            self.future = self.pool.submit(restart_path, scene, self.tracks,
                                           self.trace[-1], self.initial.points[-1], self.seed+self.attempts)
        self.phase = 'WAITING'

    def yield_before_orbit(self):
        if not self.orbits or not self.backup or self.backup_tick != self.tick:
            return False
        remaining = int(np.ceil((self.tr.total_time-self.elapsed)/DT))+3
        if not conflicts(self.tr,self.elapsed,self.orbits,count=min(YIELD_STEPS,remaining)):
            return False
        stop = self.take_backup()
        if stop is None or conflicts(stop,0.,self.orbits) or conflicts(stop,0.,self.tracks):
            return False
        # Brake at the last verified waiting position before entering the sweep.
        nxt = brake(self.tr,self.elapsed+DT,self.scene,self.tracks,1)
        if nxt is not None and conflicts(nxt,0.,self.orbits,1):
            self.intervene(stop,True)
            return True
        return False

    def step(self, frame):
        self.tick += 1
        if self.tick:
            self.elapsed = min(self.tr.total_time, self.elapsed+DT)
        self.history = {k:self.history.get(k) or Tracker() for k in frame}
        self.tracks = {k:self.history[k].update(frame[k], self.steps) for k in frame}
        self.orbits = {k:h.orbit for k,h in self.history.items() if h.orbit is not None}
        self.trace.append(self.tr.derivative(self.elapsed))
        hits = conflicts(self.tr, self.elapsed, self.tracks)
        self.ttc, self.threat = hits[0] if hits else (None,None)
        if self.tick >= 650:
            self.event('HOLD' if self.phase == 'WAITING' else 'TIMEOUT')
            self.done = True
            return
        if self.phase in ('BRAKING','WAITING'):
            if hits and self.ttc <= self.tr.total_time-self.elapsed+.3:
                self.event('CONFLICT',reason='waiting position threatened')
                self.done = True
            elif self.elapsed >= self.tr.total_time:
                if self.phase == 'BRAKING':
                    self.selected = ''
                    self.event('WAITING')
                    self.next_try = self.tick
                if any(spans_workspace(self.scene,obj,self.trace[-1],self.initial.points[-1])
                       and np.linalg.norm(obj.v)<.01 for obj in self.tracks.values()):
                    self.pending = []
                    if self.future:
                        self.future.cancel()
                        self.future = None
                else:
                    self.wait_for_gap()
            return
        if self.elapsed >= self.tr.total_time:
            self.event('GOAL' if not hits else 'CONFLICT')
            self.done = True
            return
        self.window = rolling_window(self.tr, self.elapsed, self.ttc, self.steps*DT)
        self.poll()
        if self.yield_before_orbit():
            return
        if not hits:
            self.prepare_backup()
            if self.pending or self.future:
                self.discard('forecast cleared')
            else:
                self.phase = 'PREDICTING' if frame else 'TRACKING'
            return

        obstacle = self.tracks[self.threat]
        v = self.tr.derivative(self.elapsed, 1)
        # Deadline includes an observation tick and a planning budget.
        budget = max(.10, np.percentile(self.costs[-20:], 95)/1000 if self.costs else .1)
        reserve = .35+1.5*np.linalg.norm(v)/ACC+budget
        trigger = min(self.steps*DT, reserve+1.3+np.linalg.norm(v-obstacle.v))
        missed = bool(self.pending or self.future) and self.tick >= self.deadline
        if missed:
            if self.tick == self.deadline and self.commit():
                return
            self.discard('stale or invalid at handover')
        stop = self.take_backup()
        prepared = stop is not None
        self.prepare_backup()
        if stop is None:
            stop = brake(self.tr, self.elapsed, self.scene, self.tracks)
        if (self.ttc <= reserve or ((missed or self.backup is None) and stop is not None)
                or (stop is None and self.ttc < 1.5)):
            self.intervene(stop, prepared)
            return
        if self.pending:
            delay = self.deadline-self.tick
            self.pending = [r for r in self.pending if not conflicts(r[2], 0., self.tracks, delay)]
            if self.pending:
                _, self.selected, path, _ = self.pending[0]
                if not self.refreshed and 2 <= delay <= 3 and needs_refinement(path):
                    self.start(delay, refresh=True)
                return
            if self.future:
                self.selected = ''
                return
            self.discard('updated prediction invalidated candidates')
            return
        if self.future:
            return
        if self.tick < self.next_try:
            return
        # Keep a verified prefix while the planner runs, with at least two
        # ticks of computation time whenever the stopping reserve permits.
        lead = min(7, int((self.window.safe-self.elapsed+1e-9)/DT),
                   int((self.ttc-reserve)/DT))
        if lead < 2 and not self.reactive:
            return
        if self.reactive:
            lead = 1
        if self.ttc <= trigger and self.elapsed+lead*DT < self.tr.total_time:
            self.start(lead)
        else:
            self.phase = 'PREDICTING'
