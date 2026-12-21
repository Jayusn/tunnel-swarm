"""Deterministic virtual clock and ideal obstacle observations, no flight I/O."""
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from local_repair import repair
from preview_3d import VoxelScene, plan_trajectory

SCENARIOS = ('clear', 'box', 'low', 'blocked', 'remove', 'moving', 'multi', 'successive')
DT = .1
BRAKE = 3.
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


def braking_progress(seconds):
    u = min(1., seconds/BRAKE)
    return BRAKE*(u-u**3+.5*u**4)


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
    """Least-squares constant velocity from the last second of observations."""
    def __init__(self):
        self.samples = deque(maxlen=11)
        self.velocity = np.zeros(3)
        self.box = None

    def observe(self, tick, box):
        self.box = box
        if box is None:
            self.samples.clear()
            self.velocity[:] = 0.
            return None
        center, size = np.asarray(box[0]), np.asarray(box[1])
        self.samples.append((tick*DT, center))
        if len(self.samples) >= 2:
            t, points = zip(*self.samples)
            delta = np.array(t)-np.mean(t)
            self.velocity = delta@np.array(points)/(delta@delta)
            self.velocity[abs(self.velocity) < 1e-6] = 0.
        offset = self.velocity*HORIZON
        return ((center+offset/2).tolist(), (size+abs(offset)).tolist())

    def forecast(self, seconds):
        snapshot = Predictor()
        snapshot.velocity = self.velocity.copy()
        if self.box is not None:
            center, size = self.box
            snapshot.box = (np.asarray(center)+seconds*self.velocity, size)
        return snapshot

    def clear(self, traj, begin, end, half, rolling=True):
        """Check relative Bernstein hulls against the inflated moving box.

        Linear translation is exact at equally spaced Bernstein control indices.
        Static measurements cover the remaining trajectory, moving ones roll.
        """
        if self.box is None:
            return True
        center, size = self.box
        extent = np.asarray(size)/2+half
        if rolling and self.velocity.any():
            end = min(end, begin+HORIZON)
        for c, t, dt in zip(traj.control_points, traj.times, traj.durations):
            lo, hi = max(0., (begin-t)/dt), min(1., (end-t)/dt)
            if lo >= hi:
                continue
            times = t-begin+np.linspace(0., dt, len(c))
            relative = c-center-times[:, None]*self.velocity
            if not separated(relative, extent, lo, hi):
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
    def __init__(self, data, case, seed=7):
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

    def request(self, moving):
        self.attempts += 1
        self.join = self.elapsed+LEAD_TICKS*DT if moving else self.stop
        point = tuple(self.current.derivative(self.join))
        velocity = self.current.derivative(self.join, 1)
        acceleration = self.current.derivative(self.join, 2)
        predictions = {key: p.forecast(LEAD_TICKS*DT if moving else 0.)
                       for key, p in self.tracks.items()}
        dynamic = any(p.velocity.any() for p in predictions.values())
        threat = self.threat
        tr, join = self.current, self.join
        boxes = self.reserved.copy()

        def compute():
            start = time.monotonic()
            try:
                scene = self.base
                for key, box in boxes.items():
                    if not predictions[key].velocity.any():
                        # A wall spanning both transverse axes separates the
                        # whole bounded workspace. No random search can cross.
                        center, size = map(np.asarray, box)
                        extent = size/2+self.half
                        spans = (center-extent <= scene.low) & (center+extent >= scene.high)
                        goal = tr.derivative(tr.total_time)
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

    def brake_clear(self, begin):
        if begin+BRAKE/2 >= self.current.total_time:
            return False
        if self.current.acceleration_bound+1.5*self.current.velocity_bound/BRAKE > .8:
            return False
        return self.stop_interval_clear(begin, 0., begin-self.elapsed)

    def stop_interval_clear(self, start, spent, delay):
        # Bound each portion of the braking curve against the box swept
        # during that same time interval, including any handover delay.
        for p in self.tracks.values():
            center, size = map(np.asarray, p.box)
            step = .25 if p.velocity.any() else BRAKE
            for t in np.arange(spent, BRAKE, step):
                end = min(t+step, BRAKE)
                sweep = Predictor()
                sweep.box = (center+p.velocity*(delay+(t+end)/2-spent),
                             size+abs(p.velocity)*(end-t))
                if not sweep.clear(self.current, start+braking_progress(t),
                                   start+braking_progress(end), self.half):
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

    def brake(self):
        if self.pending:
            self.pending.cancel()
            self.pending = None
        if not self.brake_clear(self.elapsed):
            self.phase, self.error = 'CONFLICT', 'No certified stopping prefix'
            return
        self.brakes += 1
        self.phase = 'BRAKE'
        self.brake_start, self.brake_tick = self.elapsed, self.tick
        self.stop = self.elapsed+BRAKE/2
        self.request(False)

    def accept(self, moving):
        new, cost, self.error = self.pending.result()
        self.pending = None
        self.costs.append(cost)
        if new is None:
            return False
        # Validate the latest observation, even when it changed during the solve.
        errors = [np.linalg.norm(new.derivative(0, d) -
                  (self.current.derivative(self.elapsed, d) if moving or d == 0 else 0.))
                  for d in range(3)]
        if max(errors) > 1e-6 or not self.clear(new, 0., new.total_time, self.half):
            self.error = 'Rejected stale or discontinuous replacement'
            return False
        self.handovers.append(dict(time_s=self.tick*DT, speed_mps=float(np.linalg.norm(new.derivative(0,1))),
                                   threat=self.threat, window_s=self.window,
                                   pva_errors=list(map(float, errors)), **getattr(new, "rejoin", {})))
        self.current, self.elapsed, self.phase = new, 0., 'TRACK'
        self.switches += 1
        return True

    def advance(self):
        if self.phase in ('GOAL', 'CONFLICT'):
            return
        old = self.visible
        self.visible = observations(self.case, self.tick)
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
                if clear(tr, self.elapsed, join, self.half) and self.brake_clear(join):
                    self.request(True)
                    self.phase = 'REPLAN'
                else:
                    self.brake()
        elif self.phase == 'REPLAN':
            if not clear(tr, self.elapsed, self.join, self.half):
                self.brake()
            elif self.elapsed >= self.join-1e-8:
                if not self.pending.done():
                    self.error = 'Missed moving handover deadline'
                    self.brake()
                elif not self.accept(True):
                    self.brake()
        elif self.phase in ('HOLD', 'WAIT', 'BRAKE') and changed:
            if self.phase == 'BRAKE':
                if not self.stop_interval_clear(self.brake_start, (self.tick-self.brake_tick)*DT, 0.):
                    self.phase, self.error = 'CONFLICT', 'Stopping path obstructed'
                    return
            if self.phase == 'HOLD' or not self.visible:
                if self.pending:
                    self.pending.cancel()
                self.request(False)
                if self.phase == 'HOLD':
                    self.phase = 'WAIT'
        if self.phase == 'BRAKE':
            spent = (self.tick-self.brake_tick+1)*DT
            self.elapsed = self.brake_start+braking_progress(spent)
            if spent >= BRAKE:
                self.phase = 'WAIT' if self.pending else 'HOLD'
        elif self.phase == 'WAIT' and self.pending.done():
            if not self.accept(False):
                self.phase = 'HOLD'
        elif self.phase in ('TRACK', 'REPLAN'):
            self.elapsed = min(self.elapsed+DT, self.current.total_time)
            if self.elapsed >= self.current.total_time:
                self.phase = 'GOAL'
        self.tick += 1
        self.trace.append(self.current.derivative(self.elapsed))
