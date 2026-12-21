"""Deterministic virtual clock and ideal obstacle observations, no flight I/O."""
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from local_repair import repair
from preview_3d import VoxelScene, plan_trajectory

SCENARIOS = ('clear', 'box', 'low', 'blocked', 'remove', 'moving')
DT = .1
BRAKE = 3.
LEAD_TICKS = 14
HORIZON = 12.


def obstacle(case, tick):
    """Simulated sensor measurement only. The planner has no future samples."""
    if case == 'clear' or tick < 60 or (case == 'remove' and tick >= 200):
        return None
    if case in ('blocked', 'remove'):
        box = ([2.15, 2., .75], [.3, 8.4, 1.5])
    elif case == 'moving':
        if tick >= 360:
            return None
        y = 2.45 + 2.*(tick-60)/300.
        return ([2.15, y, .75], [.5, .5, 1.5])
    else:
        height = .6 if case == 'low' else 1.5
        box = ([2.15, 3.45, height/2], [.5, .5, height])
    return box


def voxelize(box, resolution):
    center, size = map(np.asarray, box)
    count = np.ceil(size/resolution).astype(int)
    grid = np.indices(count).reshape(3, -1).T
    return center+(grid-(count-1)/2)*resolution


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
        self.base = VoxelScene(data)
        self.half = self.base.half-data['scene']['resolution']/2
        self.initial = plan_trajectory(data, seed=seed)
        # Before the clock starts, compare one more original full-map plan
        # if the first tree already went the long way around the site.
        direct = np.linalg.norm(self.initial.derivative(self.initial.total_time)-self.initial.derivative(0.))
        if self.initial.s[-1] > 1.3*direct:
            try:
                alternative = plan_trajectory(data, seed=seed+1)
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
        self.pending = self.visible = self.reserved = None
        self.predictor = Predictor()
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
        prediction = self.predictor.forecast(LEAD_TICKS*DT if moving else 0.)
        dynamic = bool(prediction.velocity.any())
        tr, join = self.current, self.join
        box = self.reserved

        def compute():
            start = time.monotonic()
            try:
                scene = self.base
                if box is not None:
                    if not dynamic:
                        # A wall spanning both transverse axes separates the
                        # whole bounded workspace. No random search can cross.
                        center, size = map(np.asarray, box)
                        extent = size/2+self.half
                        spans = (center-extent <= scene.low) & (center+extent >= scene.high)
                        goal = tr.derivative(tr.total_time)
                        opposite = (point-center)*(goal-center) < 0
                        if any(opposite[k] and np.delete(spans, k).all() for k in range(3)):
                            raise ValueError('Obstacle spans workspace')
                    if moving:
                        result = repair(tr, join, scene, prediction, self.half, self.seed)
                        if result is not None:
                            return result, time.monotonic()-start, ''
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
        if self.reserved is None:
            return True
        extra = VoxelScene(dict(scene=self.data['scene'],
                                voxels=voxelize(self.reserved, self.data['scene']['resolution'])))
        return interval_free(self.current, extra, begin, begin+BRAKE/2)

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
        if max(errors) > 1e-6 or not self.predictor.clear(new, 0., new.total_time, self.half):
            self.error = 'Rejected stale or discontinuous replacement'
            return False
        self.handovers.append(dict(time_s=self.tick*DT, speed_mps=float(np.linalg.norm(new.derivative(0,1))),
                                   pva_errors=list(map(float, errors)), **getattr(new, "rejoin", {})))
        self.current, self.elapsed, self.phase = new, 0., 'TRACK'
        self.switches += 1
        return True

    def advance(self):
        if self.phase in ('GOAL', 'CONFLICT'):
            return
        old = self.visible
        self.visible = obstacle(self.case, self.tick)
        self.reserved = self.predictor.observe(self.tick, self.visible)
        self.peak_obstacle_speed = max(self.peak_obstacle_speed, float(np.linalg.norm(self.predictor.velocity)))
        changed = old != self.visible
        clear = self.predictor.clear
        tr = self.current
        if self.phase == 'TRACK' and (changed or len(self.predictor.samples) == 2 or self.predictor.velocity.any()):
            # One frame cannot distinguish a distant static obstruction from
            # a crossing one. Check the near horizon immediately, then use CV.
            end = self.elapsed+HORIZON if len(self.predictor.samples) == 1 else tr.total_time
            if not clear(tr, self.elapsed, end, self.half):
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
            if self.phase == 'BRAKE' and self.reserved is not None:
                extra = VoxelScene(dict(scene=self.data['scene'],
                    voxels=voxelize(self.reserved, self.data['scene']['resolution'])))
                if not interval_free(tr, extra, self.elapsed, self.stop):
                    self.phase, self.error = 'CONFLICT', 'Stopping path obstructed'
                    return
            if self.phase == 'HOLD' or self.visible is None:
                if self.pending:
                    self.pending.cancel()
                self.request(False)
                if self.phase == 'HOLD':
                    self.phase = 'WAIT'
        if self.phase == 'BRAKE':
            u = min(1., (self.tick-self.brake_tick+1)*DT/BRAKE)
            self.elapsed = self.brake_start+BRAKE*(u-u**3+.5*u**4)
            if u >= 1:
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
