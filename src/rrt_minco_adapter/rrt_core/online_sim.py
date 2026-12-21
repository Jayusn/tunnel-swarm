"""Deterministic virtual clock and ideal obstacle observations, no flight I/O."""
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from local_repair import repair, hover_escape
from random_obstacles import RandomObstacles, RANDOM_CASES
from preview_3d import VoxelScene, plan_trajectory

SCENARIOS = ('clear', 'box', 'low', 'blocked', 'remove', 'moving', 'multi', 'successive',
             'accelerate', 'stop', 'turn', 'variable') + RANDOM_CASES
DT = .1
BRAKE = 3.
WAIT_LOOKAHEAD = .5
ESCAPE_LOOKAHEAD = 3.
LEAD_TICKS = 14
HORIZON = 12.
REPLAN_WINDOW = 9.  # Nominal trigger at 0.2 m/s with a stationary obstacle.
SIM_XY_CLEARANCE = .28  # Total centre-to-surface distance, before RRT padding.


def simulation_scene(data):
    scene = VoxelScene(data)
    scene.half[:2] = SIM_XY_CLEARANCE + scene.resolution/2
    return scene


def obstacle(case, tick):
    """Simulated sensor measurement only. The planner has no future samples."""
    if case == 'clear' or tick < 60 or (case == 'remove' and tick >= 200):
        return None
    if case in ('blocked', 'remove'):
        return ([2.15, 2., .75], [.3, 8.4, 1.5])
    width, height = (.4, .6) if case == 'low' else (.2, .8)
    y = 3.45
    if case == 'moving':
        if tick >= 360:
            return None
        y = 2.45 + 2.*(tick-60)/300.
    return ([2.15, y, height/2], [width, width, height])


def observations(case, tick):
    """Ideal sensor with stable object IDs. Only this frame reaches the planner."""
    if case in ('accelerate', 'stop', 'turn', 'variable'):
        boxes = {}
        if 60 <= tick < 360:
            t = (tick-60)*DT
            # Accelerate for 8 s and then cruise. A second profile brakes
            # from 0.12 m/s to rest over 4 s, then starts again.
            u = min(t, 8.)
            if case in ('accelerate', 'variable'):
                a = .012 if case == 'accelerate' else .02
                boxes[0] = ([2.15, 1.95+a*u*(t-.5*u), .4], [.2,.2,.8])
            if case in ('stop', 'variable'):
                b = np.clip(t-6., 0., 4.)
                y = 2.45+.12*min(t, 10.)-.015*b*b+.09*max(t-17., 0.)
                boxes[1] = ([2.15 if case == 'stop' else 3.45, y, .4], [.2,.2,.8])
            if case in ('turn', 'variable'):
                # Quarter circle with continuous tangential velocity.
                angle = np.clip((t-6.)*.2, 0., np.pi/2)
                x = 1.45+.1*min(t, 6.)+.5*np.sin(angle)
                y = (2.45 if case == 'turn' else 2.95)+.5*(1-np.cos(angle))+.1*max(t-6.-np.pi/.4, 0.)
                boxes[2] = ([float(x), float(y), .4], [.2,.2,.8])
        return boxes
    if case not in ('multi', 'successive'):
        box = obstacle(case, tick)
        return {} if box is None else {0: box}
    boxes = {}
    if 30 <= tick < 260:
        # Two alternative passages through the saved map.
        for key, x, y in ((0, 1.06, 2.32), (1, 2.04, 1.42)):
            dx = (tick-150)*DT*.065 if case == 'multi' else 0.
            boxes[key] = ([x+dx, y, .4], [.2, .2, .8])
    if (80 if case == 'multi' else 205) <= tick < 450:
        dy = (tick-300)*DT*.055 if case == 'multi' else 0.
        boxes[2] = ([3.42, 3.58-dy, .4], [.2, .2, .8])
    return boxes


def trigger_window(velocity, obstacle_velocity):
    # Keep the handover and braking time. Scale the remaining lookahead
    # with vehicle speed and relative speed, capped by prediction validity.
    reserve = LEAD_TICKS*DT+BRAKE
    speed = (np.linalg.norm(velocity)+np.linalg.norm(velocity-obstacle_velocity))/2
    return min(HORIZON, reserve+(REPLAN_WINDOW-reserve)*speed/.2)


def braking_progress(seconds, duration=BRAKE):
    u = min(1., seconds/duration)
    return duration*(u-u**3+.5*u**4)


def interval_free(traj, scene, begin, end):
    """Clip Bernstein segments to the time interval before testing their hulls."""
    def split(c, u):
        left, right = [c[0]], [c[-1]]
        while len(c) > 1:
            c = (1-u)*c[:-1]+u*c[1:]
            left.append(c[0])
            right.append(c[-1])
        return np.array(left), np.array(right[::-1])

    for c, t, dt in zip(traj.control_points, traj.times, traj.durations):
        lo, hi = max(0., (begin-t)/dt), min(1., (end-t)/dt)
        if lo >= hi:
            continue
        if hi < 1:
            c = split(c, hi)[0]
        if lo > 0:
            c = split(c, lo/hi)[1]
        if not scene.certified(c):
            return False
    return True


class Predictor:
    """Short constant-acceleration arc followed by tangential cruise."""
    def __init__(self):
        self.samples = deque(maxlen=6)
        self.velocity = np.zeros(3)
        self.acceleration = np.zeros(3)
        self.arc = 0.
        self.box = None

    @property
    def moving(self):
        return self.arc > 0. or self.velocity.any()

    def observe(self, tick, box):
        if box is None or (self.samples and tick*DT <= self.samples[-1][0]):
            self.samples.clear()
        self.box = box
        self.velocity = np.zeros(3)
        self.acceleration = np.zeros(3)
        self.arc = 0.
        if box is None:
            return None
        self.samples.append((tick*DT, np.array(box[0], float)))
        if len(self.samples) >= 2:
            t, points = zip(*self.samples)
            dt = np.diff(t)
            v = np.diff(points, axis=0)/dt[:, None]
            self.velocity = v[-1].copy()
            # Secants estimate velocity at interval midpoints. Only extrapolate
            # acceleration when recent changes agree; abrupt stops reset to CV.
            if len(v) >= 3 and np.linalg.norm(v[-1]) > 1e-6:
                a = 2*np.diff(v, axis=0)/(dt[:-1]+dt[1:])[:, None]
                mean = a.mean(axis=0)
                norm = np.linalg.norm(mean)
                if norm > 1e-5 and np.linalg.norm(a-mean, axis=1).max() < .2*norm:
                    self.acceleration = mean
                    self.velocity += .5*dt[-1]*mean
                    self.arc = 2.
                    # Do not predict a reversal during straight-line braking.
                    dot = self.velocity@mean
                    if dot < 0 and -dot >= .99*np.linalg.norm(self.velocity)*norm:
                        self.arc = min(self.arc, -dot/norm**2)
            self.velocity[abs(self.velocity) < 1e-6] = 0.
        return self.sweep(0., HORIZON)

    def offset(self, seconds):
        t = np.asarray(seconds)[..., None]
        if not self.arc:
            return t*self.velocity
        u = np.minimum(t, self.arc)
        return t*self.velocity+u*(t-.5*u)*self.acceleration

    def sweep(self, begin, end):
        center, size = self.box
        first, last = self.offset(begin), self.offset(end)
        low, high = np.minimum(first, last), np.maximum(first, last)
        if self.arc > begin:
            # Include each axis extremum even if it lies between observations.
            a = self.acceleration
            roots = np.divide(-self.velocity, a, out=np.zeros(3), where=a != 0.)
            u = np.clip(roots, begin, min(self.arc, end))
            peak = u*(self.velocity+.5*u*a)
            low, high = np.minimum(low, peak), np.maximum(high, peak)
        return ((center+(low+high)/2).tolist(), (size+(high-low)).tolist())

    def forecast(self, seconds):
        snapshot = Predictor()
        snapshot.velocity = self.velocity+min(seconds, self.arc)*self.acceleration
        snapshot.velocity[abs(snapshot.velocity) < 1e-10] = 0.
        snapshot.arc = max(0., self.arc-seconds)
        if snapshot.arc:
            snapshot.acceleration = self.acceleration.copy()
        if self.box is not None:
            center, size = self.box
            snapshot.box = (center+self.offset(seconds), np.array(size))
        return snapshot

    def clear(self, traj, begin, end, half, rolling=True):
        """Subtract exact degree-elevated obstacle motion on each time interval."""
        if self.box is None:
            return True
        center, size = self.box
        extent = np.asarray(size)/2+half
        if rolling and self.moving:
            end = min(end, begin+HORIZON)
        for c, t, dt in zip(traj.control_points, traj.times, traj.durations):
            lo, hi = max(0., (begin-t)/dt), min(1., (end-t)/dt)
            if lo >= hi:
                continue
            times = t-begin+np.linspace(0., dt, len(c))
            relative = c-center-times[:, None]*self.velocity
            if not self.arc:
                if not separated(relative, extent, lo, hi):
                    return False
                continue
            split = (begin+self.arc-t)/dt
            if lo < split:
                # Bernstein coefficients of (t0 + dt*u)^2 are not samples.
                u = np.linspace(0., 1., len(c))
                square = times**2-dt**2*u*(1-u)/(len(c)-2)
                arc = relative-.5*square[:, None]*self.acceleration
                if not separated(arc, extent, lo, min(hi, split)):
                    return False
            if hi > split:
                cruise = relative-self.arc*(times[:, None]-.5*self.arc)*self.acceleration
                if not separated(cruise, extent, max(lo, split), hi):
                    return False
        return True


def separated(c, extent, lo=0., hi=1., depth=0):
    if np.any((c.min(axis=0) > extent) | (c.max(axis=0) < -extent)):
        return True
    if depth >= 12:
        return False
    left, right = [c[0]], [c[-1]]
    while len(c) > 1:
        c = (c[:-1]+c[1:])/2
        left.append(c[0])
        right.append(c[-1])
    return ((lo >= .5 or separated(np.array(left), extent, lo*2, min(1., hi*2), depth+1))
            and (hi <= .5 or separated(np.array(right[::-1]), extent, max(0., lo*2-1), hi*2-1, depth+1)))


class Simulation:
    def __init__(self, data, case, seed=7, obstacle_seed=42, obstacle_count=3):
        self.obstacle_seed, self.obstacle_count = obstacle_seed, obstacle_count
        if case not in SCENARIOS:
            raise ValueError('Unknown scenario: '+case)
        self.data, self.case, self.seed = data, case, seed
        self.base = simulation_scene(data)
        self.half = self.base.half-data['scene']['resolution']/2
        self.initial = plan_trajectory(data, seed=seed, scene=self.base)
        # Before the clock starts, compare one more original full-map plan
        # if the first tree already went the long way around the site.
        direct = np.linalg.norm(self.initial.derivative(self.initial.total_time)-self.initial.derivative(0.))
        if self.initial.s[-1] > 1.3*direct:
            try:
                alternative = plan_trajectory(data, seed=seed+1, scene=self.base)
            except (ValueError, RuntimeError, np.linalg.LinAlgError):
                alternative = None
            if alternative is not None and alternative.s[-1] < self.initial.s[-1]:
                self.initial = alternative
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.reset()

    def reset(self):
        if getattr(self, 'pending', None) is not None:
            self.pending.cancel()
        self.random_world = (RandomObstacles(self.case, self.obstacle_seed, self.obstacle_count,
                                             self.base, self.initial, DT)
                             if self.case in RANDOM_CASES else None)
        self.current = self.initial
        self.pending = None
        self.visible, self.reserved, self.tracks = {}, {}, {}
        self.threat, self.window = None, 0.
        self.tick = self.attempts = self.switches = 0
        self.phase, self.elapsed = 'TRACK', 0.
        self.trace = [self.current.derivative(0)]
        self.costs, self.error = [], ''
        self.handovers = []
        self.peak_obstacle_speed = 0.
        self.brakes = 0
        self.events = []
        self.escapes = 0

    def request(self, moving):
        self.attempts += 1
        self.join = self.elapsed+LEAD_TICKS*DT if moving else self.stop
        point = tuple(self.current.derivative(self.join))
        velocity = self.current.derivative(self.join, 1)
        acceleration = self.current.derivative(self.join, 2)
        predictions = {key: p.forecast(LEAD_TICKS*DT if moving else 0.)
                       for key, p in self.tracks.items()}
        dynamic = any(p.moving for p in predictions.values())
        threat = self.threat
        tr, join = self.current, self.join
        goal = self.initial.derivative(self.initial.total_time)
        boxes = self.reserved.copy()

        def compute():
            start = time.monotonic()
            try:
                scene = self.base
                for key, box in boxes.items():
                    if not predictions[key].moving:
                        # A wall spanning both transverse axes separates the
                        # whole bounded workspace. No random search can cross.
                        center, size = map(np.asarray, box)
                        extent = size/2+self.half
                        spans = (center-extent <= scene.low) & (center+extent >= scene.high)
                        opposite = (point-center)*(goal-center) < 0
                        if any(opposite[k] and np.delete(spans, k).all() for k in range(3)):
                            raise ValueError('Obstacle spans workspace')
                if moving and threat in predictions:
                    others = [p for key, p in predictions.items() if key != threat]
                    result = repair(tr, join, scene, predictions[threat], self.half, self.seed, others)
                    if result is not None:
                        return result, time.monotonic()-start, ''
                for box in boxes.values():
                    scene = scene.with_box(box)
                result = plan_trajectory(self.data, seed=self.seed, start=point, online=True,
                                         initial_va=(velocity, acceleration) if moving else None,
                                         dynamic=dynamic, scene=scene)
                return result, time.monotonic()-start, ''
            except (ValueError, RuntimeError, np.linalg.LinAlgError) as error:
                return None, time.monotonic()-start, str(error)
        self.pending = self.pool.submit(compute)

    def wait_clear(self, point, delay=0., horizon=WAIT_LOOKAHEAD):
        # The vehicle is stationary. Recheck the entire short waiting interval
        # against each swept box, including motion between observation ticks.
        for p in self.tracks.values():
            center, size = p.sweep(delay, delay+horizon)
            if np.all(abs(point-center) <= np.asarray(size)/2+self.half):
                return False
        return True

    def brake_duration(self, begin):
        delay = begin-self.elapsed
        for duration in (BRAKE, 2., 1.):
            stop = begin+duration/2
            if stop >= self.current.total_time:
                continue
            if self.current.acceleration_bound+1.5*self.current.velocity_bound/duration > .8:
                continue
            if (self.stop_interval_clear(begin, 0., delay, duration)
                    and self.wait_clear(self.current.derivative(stop), delay+duration)):
                return duration
        return None

    def stop_interval_clear(self, start, spent, delay, duration=BRAKE):
        # Bound each portion of the braking curve against the box swept
        # during that same time interval, including any handover delay.
        def check(p, t, end):
            sweep = Predictor()
            sweep.box = p.sweep(delay+t-spent, delay+end-spent)
            if sweep.clear(self.current, start+braking_progress(t, duration),
                           start+braking_progress(end, duration), self.half):
                return True
            # Refine overlapping swept boxes only. Both halves must clear.
            if not p.moving or end-t <= .05:
                return False
            mid = (t+end)/2
            return check(p, t, mid) and check(p, mid, end)

        for p in self.tracks.values():
            if not check(p, spent, duration):
                return False
        return True

    def clear(self, tr, begin, end, half):
        return all(p.clear(tr, begin, end, half) for p in self.tracks.values())

    def conflict(self):
        tr, t = self.current, self.elapsed
        velocity = tr.derivative(t, 1)
        conflicts = []
        for key, p in self.tracks.items():
            window = trigger_window(velocity, p.velocity)
            # With one observation only, decide immediate conflicts now,
            # and wait one tick for a velocity estimate for distant ones.
            if len(p.samples) == 1:
                window = min(window, LEAD_TICKS*DT+BRAKE+DT)
            if not p.clear(tr, t, t+window, self.half):
                conflicts.append((key, window))
        if len(conflicts) > 1:
            # Rank simultaneous threats by first contact, not track ID.
            def contact(item):
                key, hi = item
                lo = 0.
                for _ in range(7):
                    mid = (lo+hi)/2
                    if self.tracks[key].clear(tr, t, t+mid, self.half):
                        lo = mid
                    else:
                        hi = mid
                return hi
            return min(conflicts, key=contact)
        return conflicts[0] if conflicts else (None, 0.)

    def event(self, reason):
        self.events.append(dict(time_s=round(self.tick*DT, 2), reason=reason))

    def conflict_stop(self, reason):
        if self.pending:
            self.pending.cancel()
            self.pending = None
        self.event(reason)
        self.phase, self.error = 'CONFLICT', reason

    def brake(self, reason):
        if self.pending:
            self.pending.cancel()
            self.pending = None
        self.error = reason
        self.event(reason)
        duration = self.brake_duration(self.elapsed)
        if duration is None:
            self.conflict_stop(reason+'; no certified braking and waiting interval')
            return
        self.event('Braking for %.1f s' % duration)
        self.brakes += 1
        self.phase = 'BRAKE'
        self.brake_start, self.brake_tick = self.elapsed, self.tick
        self.brake_time = duration
        self.stop = self.elapsed+duration/2
        self.request(False)

    def accept(self, moving):
        new, cost, self.error = self.pending.result()
        self.pending = None
        self.costs.append(cost)
        if new is None:
            return False
        # All alternatives share this handover epoch. Never reuse a stale
        # candidate after braking or at a different position/velocity.
        rejected = []
        for index, candidate in enumerate((new, *getattr(new, 'backups', ()))):
            errors = [np.linalg.norm(candidate.derivative(0, d) -
                      (self.current.derivative(self.elapsed, d) if moving or d == 0 else 0.))
                      for d in range(3)]
            if not np.isfinite(errors).all() or max(errors) > 1e-6:
                rejected.append('discontinuous')
                continue
            if not self.clear(candidate, 0., candidate.total_time, self.half):
                rejected.append('predicted collision')
                continue
            if index:
                self.event('Selected backup %d after %s' % (index, ', '.join(rejected)))
            self.handovers.append(dict(time_s=self.tick*DT, backup_index=index,
                                       speed_mps=float(np.linalg.norm(candidate.derivative(0,1))),
                                       threat=self.threat, window_s=self.window,
                                       pva_errors=list(map(float, errors)), **getattr(candidate, "rejoin", {})))
            self.current, self.elapsed, self.phase = candidate, 0., 'TRACK'
            self.switches += 1
            return True
        self.error = 'Rejected replacement(s): '+', '.join(rejected)
        return False

    def hover_step(self, changed):
        point = self.current.derivative(self.elapsed)
        threatened = not self.wait_clear(point, horizon=ESCAPE_LOOKAHEAD)
        if self.phase == 'HOLD' and changed and not threatened:
            self.request(False)
            self.phase = 'WAIT'
        # Prefer a ready, validated route all the way to the mission goal.
        if self.phase == 'WAIT' and self.pending.done() and self.wait_clear(point):
            if self.accept(False):
                return
            self.phase = 'HOLD'
        if threatened:
            began = time.monotonic()
            escape = hover_escape(point, self.base, list(self.tracks.values()), self.half, self.seed)
            elapsed = time.monotonic()-began
            self.costs.append(elapsed)
            self.attempts += 1
            if escape is not None:
                if self.pending:
                    self.pending.cancel()
                    self.pending = None
                self.current, self.elapsed, self.phase = escape, 0., 'ESCAPE'
                self.error = ''
                self.escapes += 1
                self.event('Leaving threatened hover')
                self.events[-1].update(escape.rejoin, solve_ms=elapsed*1000, duration_s=escape.total_time)
                return
            if not self.wait_clear(point):
                self.conflict_stop((self.error+'; ' if self.error else '')+
                                   'Waiting point threatened; no certified escape')
                return

    def frame(self, tick):
        if self.random_world is not None:
            return self.random_world.frame(tick)
        return observations(self.case, tick)

    def advance(self):
        if self.phase in ('GOAL', 'CONFLICT'):
            return
        old = self.visible
        self.visible = self.frame(self.tick)
        self.tracks = {key: self.tracks[key] if key in self.tracks else Predictor()
                       for key in self.visible}
        self.reserved = {key: self.tracks[key].observe(self.tick, box)
                         for key, box in self.visible.items()}
        for track in self.tracks.values():
            self.peak_obstacle_speed = max(self.peak_obstacle_speed, float(np.linalg.norm(track.velocity)))
        changed = old != self.visible
        clear = self.clear
        tr = self.current
        if self.phase == 'TRACK' and self.visible:
            self.threat, self.window = self.conflict()
            if self.threat is not None:
                join = self.elapsed+LEAD_TICKS*DT
                if clear(tr, self.elapsed, join, self.half) and self.brake_duration(join) is not None:
                    self.request(True)
                    self.phase = 'REPLAN'
                else:
                    self.brake('Unsafe approach or braking at planned handover')
        elif self.phase == 'REPLAN':
            if self.elapsed >= self.join-1e-8:
                if not self.pending.done():
                    self.brake('Missed moving handover deadline')
                elif not self.accept(True):
                    self.brake(self.error)
            elif not clear(tr, self.elapsed, self.join, self.half):
                self.brake('Approach to handover obstructed')
            elif self.brake_duration(self.join) is None:
                self.brake('Braking reserve lost at future handover')
        elif self.phase == 'ESCAPE':
            if not clear(tr, self.elapsed, tr.total_time, self.half):
                self.brake('Escape route obstructed')
        elif self.phase == 'BRAKE':
            spent = (self.tick-self.brake_tick)*DT
            if not self.stop_interval_clear(self.brake_start, spent, 0., self.brake_time):
                self.conflict_stop('Stopping path obstructed')
                return
        if self.phase == 'CONFLICT':
            return
        hovering = self.phase in ('WAIT', 'HOLD')
        if self.phase == 'BRAKE':
            spent = (self.tick-self.brake_tick+1)*DT
            self.elapsed = self.brake_start+braking_progress(spent, self.brake_time)
            if spent >= self.brake_time:
                self.phase = 'WAIT' if self.pending else 'HOLD'
        elif hovering:
            self.hover_step(changed)
            if self.phase == 'CONFLICT':
                return
        if self.phase == 'ESCAPE':
            self.elapsed = min(self.elapsed+DT, self.current.total_time)
            if self.elapsed >= self.current.total_time:
                self.stop = self.elapsed
                self.event('Escape complete; replanning to original goal')
                self.request(False)
                self.phase = 'WAIT'
        elif not hovering and self.phase in ('TRACK', 'REPLAN'):
            self.elapsed = min(self.elapsed+DT, self.current.total_time)
            if self.elapsed >= self.current.total_time:
                self.phase = 'GOAL'
        self.tick += 1
        self.trace.append(self.current.derivative(self.elapsed))
