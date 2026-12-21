"""Deterministic virtual clock and ideal obstacle observations, no flight I/O."""
import time
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from preview_3d import VoxelScene, plan_trajectory

SCENARIOS = ('clear', 'box', 'low', 'blocked', 'remove', 'moving')
DT = .1
BRAKE = 3.


def obstacle(case, tick):
    """Return visible and reserved boxes (centre, dimensions), in map metres."""
    if case == 'clear' or tick < 60 or (case == 'remove' and tick >= 200):
        return None, None
    if case in ('blocked', 'remove'):
        box = ([2.15, 2., .75], [.3, 8.4, 1.5])
    elif case == 'moving':
        # Known crossing motion; reserve the entire swept volume until it leaves.
        if tick >= 360:
            return None, None
        y = 2.45 + 2.*(tick-60)/300.
        return ([2.15, y, .75], [.5, .5, 1.5]), ([2.15, 3.45, .75], [.5, 2.5, 1.5])
    else:
        height = .6 if case == 'low' else 1.5
        box = ([2.15, 3.45, height/2], [.5, .5, height])
    return box, box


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


class Simulation:
    def __init__(self, data, case, seed=7):
        if case not in SCENARIOS:
            raise ValueError('Unknown scenario: '+case)
        self.data, self.case, self.seed = data, case, seed
        self.base = VoxelScene(data)
        self.initial = plan_trajectory(data, seed=seed)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.reset()

    def reset(self):
        if getattr(self, 'pending', None) is not None:
            self.pending.cancel()
        self.current = self.initial
        self.pending = self.visible = self.reserved = self.extra = None
        self.tick = self.attempts = self.switches = 0
        self.phase, self.elapsed = 'TRACK', 0.
        self.trace = [self.current.derivative(0)]
        self.costs, self.error = [], ''
        self.revision = 0

    def request(self):
        self.attempts += 1
        revision = self.revision
        box = self.reserved
        point = tuple(self.current.derivative(self.stop))
        data = self.data
        if box is not None:
            data = dict(data, voxels=data['voxels']+self.extra.points.tolist())

        def compute():
            start = time.monotonic()
            try:
                result = plan_trajectory(data, seed=self.seed, start=point)
                return revision, result, time.monotonic()-start, ''
            except (ValueError, RuntimeError, np.linalg.LinAlgError) as error:
                return revision, None, time.monotonic()-start, str(error)
        self.pending = self.pool.submit(compute)

    def advance(self):
        if self.phase in ('GOAL', 'CONFLICT'):
            return
        self.tick += 1
        self.visible, box = obstacle(self.case, self.tick)
        changed = box != self.reserved
        if changed:
            self.revision += 1
            self.reserved = box
            self.extra = None if box is None else VoxelScene(dict(
                scene=self.data['scene'], voxels=voxelize(box, self.data['scene']['resolution'])))
        # The base map is certified by MINCO. Recheck only changed occupancy.
        if self.phase == 'TRACK' and changed and self.extra is not None:
            if not interval_free(self.current, self.extra, self.elapsed, self.current.total_time):
                self.brake_start = self.elapsed
                self.brake_tick = self.tick
                self.stop = self.elapsed+BRAKE/2
                # Smoothstep clock rate 1 -> 0. Peak additional acceleration <= 1.5*v/T.
                if (self.stop >= self.current.total_time or
                        self.current.acceleration_bound+1.5*self.current.velocity_bound/BRAKE > .8 or
                        not interval_free(self.current, self.extra, self.elapsed, self.stop)):
                    self.phase, self.error = 'CONFLICT', 'No certified stopping prefix'
                    return
                self.phase = 'BRAKE'
                self.request()
        elif changed and self.phase in ('BRAKE', 'WAIT', 'HOLD'):
            if self.extra is not None and not interval_free(self.current, self.extra, self.elapsed, self.stop):
                self.phase, self.error = 'CONFLICT', 'Stopping path obstructed'
                return
            if self.pending:
                self.pending.cancel()
            self.request()
            self.error = ''
            if self.phase == 'HOLD':
                self.phase = 'WAIT'
        if self.phase == 'BRAKE':
            u = min(1., (self.tick-self.brake_tick+1)*DT/BRAKE)
            self.elapsed = self.brake_start+BRAKE*(u-u**3+.5*u**4)
            if u >= 1:
                self.phase = 'WAIT'
        elif self.phase == 'WAIT' and self.pending.done():
            revision, new, cost, self.error = self.pending.result()
            self.pending = None
            self.costs.append(cost)
            if new is None:
                self.phase = 'HOLD'
            elif (revision != self.revision or np.linalg.norm(new.derivative(0)-self.trace[-1]) > 1e-6
                  or (self.extra and not interval_free(new, self.extra, 0., new.total_time))):
                self.phase, self.error = 'HOLD', 'Replacement rejected'
            else:
                self.current, self.elapsed, self.phase = new, 0., 'TRACK'
                self.switches += 1
        elif self.phase == 'TRACK':
            self.elapsed = min(self.elapsed+DT, self.current.total_time)
            if self.elapsed >= self.current.total_time:
                self.phase = 'GOAL'
        self.trace.append(self.current.derivative(self.elapsed))
