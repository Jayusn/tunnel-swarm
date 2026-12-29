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
from predictive_world import DT

SPEED, ACC = .5, .8
HALF = np.array([.3, .3, .225])


def positions(tr, times):
    t = np.clip(times, 0., tr.total_time)
    idx = np.minimum(np.searchsorted(tr.times, t, side='right')-1, len(tr.durations)-1)
    u = (t-np.asarray(tr.times)[idx])/tr.durations[idx]
    return np.einsum('ij,ijk->ik', u[:, None]**np.arange(6), tr.coefficients[idx])


class Tracker:
    def __init__(self):
        self.history = deque(maxlen=7)
        self.errors = np.zeros(3)
        self.next = None

    def update(self, box, steps):
        p, size = map(np.asarray, box)
        if self.next is not None and len(self.history) >= 2:
            self.errors = .45*self.errors+.55*np.linalg.norm(p-self.next, axis=1)
        self.history.append(p)
        v = np.diff(self.history, axis=0)/DT
        vel = v[-1] if len(v) else np.zeros(3)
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
        return SimpleNamespace(path=models[k], size=size, sigma=sigma, model=('CV','CA','CT')[k],
                               v=vel, samples=len(v)+1)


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
        delta = np.diff(rel, axis=0)
        still = abs(delta) < 1e-12
        a = (-h-rel[:-1])/np.where(still, 1., delta)
        b = (h-rel[:-1])/np.where(still, 1., delta)
        enter = np.maximum(0., np.where(still, -np.inf, np.minimum(a,b)).max(axis=1))
        leave = np.minimum(1., np.where(still, np.inf, np.maximum(a,b)).min(axis=1))
        hit = np.flatnonzero((enter <= leave) & ~np.any(still & (abs(rel[:-1]) > h), axis=1))
        if len(hit):
            result.append(((hit[0]+enter[hit[0]])*DT, key))
    return sorted(result)


def fit(scene, points, dt, head, tail=None):
    guide = SimpleNamespace(optimized_knots=np.asarray(points), durations=np.asarray(dt))
    return MovingTrajectory(guide, scene, *head, end_va=tail, heads=(1.,), max_speed=SPEED)


def brake(tr, at, scene, tracks, delay=0):
    p, v, a = [tr.derivative(at, k) for k in range(3)]
    for duration in (.65, 1., 1.4, 1.9):
        try:
            stop = fit(scene, [p, p+v*duration/2+a*duration**2/12], [duration], (v,a))
        except ValueError:
            continue
        if (not tracks or (stop.total_time+.2 <= (len(next(iter(tracks.values())).path)-1-delay)*DT
                           and not conflicts(stop, 0., tracks, delay, int(np.ceil(stop.total_time/DT))+3))):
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


def solve(tr, join, scene, tracks, key, hit, delay, seed):
    began = perf_counter()
    obj = tracks[key]
    if not obj.v.any() and spans_workspace(scene, obj, tr.derivative(join), tr.derivative(tr.total_time)):
        return [], [], perf_counter()-began
    aim = min(len(obj.path)-1, int(round(hit/DT)))
    start = tr.derivative(join)
    head = (tr.derivative(join, 1), tr.derivative(join, 2))
    idx = min(len(tr.times)-1, np.searchsorted(tr.times, join+max(3., hit-delay*DT+1.6)))
    end = tr.times[idx]
    tail = (tr.derivative(end, 1), tr.derivative(end, 2))
    goal = tr.derivative(end)
    times = np.linspace(join, end, max(4, int((end-join)/.55)+1))
    knots = positions(tr, times)
    tree = cKDTree(positions(tr, np.linspace(join, tr.total_time, 180)))
    candidates = []
    searches = []

    def evaluate(name, points, durations, stats=None):
        try:
            patch = fit(scene, points, durations, head, tail)
            candidate = splice(patch, tr, idx)
        except (ValueError, np.linalg.LinAlgError):
            return
        if name == 'TIME' and head[0]@obj.v < -.8*np.linalg.norm(head[0])*np.linalg.norm(obj.v):
            return  # Slowing down on the same line cannot resolve a head-on encounter.
        if conflicts(candidate, 0., tracks, delay):
            return
        path = candidate.points
        length = np.linalg.norm(np.diff(path, axis=0), axis=1).sum()
        deviation = tree.query(path)[0].mean()
        jerk = np.mean([np.linalg.norm(candidate.derivative(t, 3))**2
                        for t in np.linspace(0, candidate.total_time, 32)])
        risk = 0.
        for other in tracks.values():
            future = other.path[delay:]
            margin = (abs(positions(candidate, DT*np.arange(len(future)))-future)
                      -other.size/2-HALF-other.sigma[delay:, None]).max(axis=1)
            risk = max(risk, np.maximum(0., 1.-margin/.2).mean())
        terms = np.array([length/6, candidate.total_time/14, jerk/4,
                          peak_curvature(path)/4, risk, deviation/.5])
        score = float(terms @ [.25,.30,.06,.09,.16,.14])
        candidates.append((score, name, candidate, stats))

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
        evaluate('TIME', positions(tr,join+progress), np.diff(dt))
    u = np.linspace(0., 1., len(times))
    for extra in (.6, 1.2, 2., 3., 4.):
        evaluate('TIME', knots, np.diff(times+extra*u*u*(3.-2*u)))

    # A short encounter snapshot guides each spatial search. Approval uses
    # all predicted tracks over time, never a union of their entire sweeps.
    local = scene.with_box((obj.path[aim], obj.size)).padded(.015)
    for i, (name, side) in enumerate((('LEFT',1), ('RIGHT',-1), ('OVER',0))):
        try:
            route, stats = plan(local, start, goal, seed=seed+i, iterations=450,
                                guide_sample=channel_sampler(local,start,goal,side),
                                timeout=.018, optimization_time=.002, step=.4, connect=.8)
        except (RuntimeError, ValueError):
            searches.append(dict(bias=name, found=False))
            continue
        stats.update(bias=name, found=True, route=np.asarray(route).tolist())
        searches.append(stats)
        ds = np.diff(route, axis=0)
        dt = np.maximum(np.linalg.norm(ds,axis=1)/.43, abs(ds[:,2])/.13)
        evaluate(name, route, dt, stats)
        # Redistribute time near the RRT corner. Preserve both endpoint states.
        if len(route) > 2:
            dense = np.empty((2*len(route)-1, 3))
            dense[::2] = route
            dense[1::2] = .5*(np.asarray(route[1:])+route[:-1])
            evaluate(name, dense, np.repeat(dt/2, 2), stats)
    return sorted(candidates, key=lambda x:x[0]), searches, perf_counter()-began


class Experiment:
    """step() receives one timestamped observation. No access to the world generator."""
    def __init__(self, scene, initial, seed=7, horizon=3., realtime=True, reactive=False):
        if not 1 <= horizon <= 3:
            raise ValueError('horizon must be 1..3 s')
        self.scene, self.initial, self.tr = scene, initial, initial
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

    def event(self, name, **fields):
        if name in ('HOLD','CONFLICT','TIMEOUT','GOAL'):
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

    def start(self, lead):
        self.deadline = self.tick+lead
        self.join = self.elapsed+lead*DT
        self.attempts += 1
        self.selected = ''
        self.event('PREPLANNING', ttc=self.ttc, obstacle=self.threat, deadline=self.deadline*DT,
                   predicted_contact_s=self.tick*DT+self.ttc, lead_s=lead*DT)
        self.future = self.pool.submit(solve, self.tr, self.join, self.scene,
                                       self.tracks, self.threat, self.ttc, lead, self.seed)
        self.submitted = self.tick

    def poll(self):
        if not self.future:
            return
        if self.realtime and not self.future.done():
            return
        routes, searches, cost = self.future.result()
        if not self.realtime and (self.tick-self.submitted)*DT < cost:
            return
        self.future = None
        self.costs.append(cost*1000)
        self.pending = routes
        if routes:
            self.selected = routes[0][1]
        self.event('PENDING' if routes else 'NO_SOLUTION', ms=cost*1000, searches=searches,
                   candidates=[(r[1],r[0]) for r in routes])
        self.next_try = self.tick+2

    def intervene(self, stop):
        if self.pending or self.future:
            self.discard('braking deadline')
        if stop is None:
            self.event('CONFLICT', reason='No verified stop')
            self.done = True
            return
        self.tr, self.elapsed = stop, 0.
        self.brakes += 1
        self.selected = 'BRAKE'
        self.event('BRAKING')

    def commit(self):
        for score, name, path, stats in self.pending:
            err = [np.linalg.norm(self.tr.derivative(self.elapsed,k)-path.derivative(0,k))
                   for k in range(3)]
            if max(err) <= 1e-6 and not conflicts(path, 0., self.tracks):
                self.tr, self.elapsed = path, 0.
                self.selected, self.pending = name, []
                self.switches += 1
                self.event('SWITCHING', route=name, pva=err, rrt=stats, ttc=self.ttc,
                           rejoin_pva=path.rejoin.get('rejoin_errors'), score=score)
                return True
        return False

    def step(self, frame):
        self.tick += 1
        if self.tick:
            self.elapsed = min(self.tr.total_time, self.elapsed+DT)
        self.history = {k:self.history.get(k) or Tracker() for k in frame}
        self.tracks = {k:self.history[k].update(frame[k], self.steps) for k in frame}
        self.trace.append(self.tr.derivative(self.elapsed))
        hits = conflicts(self.tr, self.elapsed, self.tracks)
        self.ttc, self.threat = hits[0] if hits else (None,None)
        if self.tick >= 650:
            self.event('TIMEOUT')
            self.done = True
            return
        if self.phase in ('BRAKING','STOPPED'):
            if hits and self.ttc <= self.tr.total_time-self.elapsed+.3:
                if self.future:
                    self.discard('waiting position threatened')
                self.event('CONFLICT')
                self.done = True
            elif self.elapsed >= self.tr.total_time:
                if self.phase == 'BRAKING':
                    self.event('STOPPED', action='restart search')
                    self.attempts += 1
                    self.join = self.elapsed
                    self.submitted = self.tick
                    self.future = self.pool.submit(restart_path, self.scene, self.tracks,
                                                   self.trace[-1], self.initial.points[-1], self.seed)
                else:
                    self.poll()
                    if not self.future and not self.commit():
                        self.event('CONFLICT' if hits else 'HOLD', ttc=self.ttc,
                                   reason='No valid restart trajectory')
                        self.done = True
            return
        if self.elapsed >= self.tr.total_time:
            self.event('GOAL' if not hits else 'CONFLICT')
            self.done = True
            return
        self.poll()
        if not hits:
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
        stop = brake(self.tr, self.elapsed, self.scene, self.tracks)
        if (self.pending or self.future) and self.tick >= self.deadline:
            if self.tick == self.deadline and self.commit():
                return
            self.discard('stale or invalid at handover')
        if stop and self.ttc < 2. and brake(
                self.tr, self.elapsed+DT, self.scene, self.tracks, 1) is None:
            self.intervene(stop)
            return
        if self.ttc <= reserve or (stop is None and self.ttc < 1.5):
            self.intervene(stop)
            return
        if self.pending:
            delay = self.deadline-self.tick
            self.pending = [r for r in self.pending if not conflicts(r[2], 0., self.tracks, delay)]
            if self.pending:
                self.selected = self.pending[0][1]
                return
            self.discard('updated prediction invalidated candidates')
            return
        if self.future:
            return
        if self.tick < self.next_try:
            return
        lead = max(1, int(min(.7, self.ttc-reserve)*10))
        if self.reactive:
            lead = 1
        if self.ttc <= trigger and self.elapsed+lead*DT < self.tr.total_time:
            self.start(lead)
        else:
            self.phase = 'PREDICTING'
