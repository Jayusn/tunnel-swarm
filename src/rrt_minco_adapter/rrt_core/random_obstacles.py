"""Seeded ground obstacle motion for the isolated 3D simulator."""
from copy import copy
import numpy as np

RANDOM_CASES = ('random', 'random_multi', 'random_cross')
SIZE = np.array([.2, .2, .8])
MAX_ACCEL = .12  # m/s², smoothstep peak acceleration is 6*distance/duration².


class RandomObstacles:
    """Reserve complete straight segments, then traverse them with zero end speeds."""
    def __init__(self, case, seed, count, scene, initial, dt):
        if not 1 <= count <= 5:
            raise ValueError('obstacle_count must be between 1 and 5')
        self.dt = dt
        count = count if case == 'random_multi' else 1
        self.rng = [np.random.default_rng([seed, k]) for k in range(count)]
        # Reuse the map tree, checking the box footprint rather than UAV padding.
        self.world = copy(scene)
        self.world.half = SIZE/2+scene.resolution/2
        self.world.low = scene.low+[.1,.1,0.]
        self.world.high = scene.high-[.1,.1,0.]
        self.start = initial.derivative(0.)[:2]
        self.goal = initial.derivative(initial.total_time)[:2]
        self.segments = {}
        self.frames = []
        for k, rng in enumerate(self.rng):
            if case == 'random_cross':
                self.cross(initial, rng)
                break
            for _ in range(300):
                u = rng.uniform(.18, .82)
                xy = (1-u)*self.start+u*self.goal+rng.uniform(-1., 1., 2)
                p = np.r_[xy, .4]
                if self.free(k, p, p):
                    self.segments[k] = (p, p, 0, 0)
                    break
            else:
                raise ValueError('No free spawn for random obstacle %d' % k)

    def free(self, key, a, b):
        if not self.world.free(a, b):
            return False
        lo, hi = np.minimum(a,b), np.maximum(a,b)
        # Keep the start and destination clear, and reject intersecting swept
        # boxes even when two agents choose new destinations in the same tick.
        for point in (self.start, self.goal):
            if np.all((lo[:2] <= point+.5) & (hi[:2] >= point-.5)):
                return False
        for j, (p,q,_,_) in self.segments.items():
            if j != key and np.all((lo <= np.maximum(p,q)+SIZE) & (hi >= np.minimum(p,q)-SIZE)):
                return False
        return True

    def cross(self, initial, rng):
        # Aim across the initial reference, never track the replanned vehicle.
        for _ in range(300):
            t = rng.uniform(.28, .75)*initial.total_time
            v = initial.derivative(t, 1)
            speed = np.linalg.norm(v[:2])
            if speed < .01:
                continue
            p = np.r_[initial.derivative(t)[:2], .4]
            normal = np.array([-v[1], v[0], 0.])/speed
            offset = normal*rng.choice([-1,1])*rng.uniform(.36, .7)
            a, b = p-offset, p+offset
            if self.free(0, a, b):
                mid = round(t/self.dt)
                length = np.linalg.norm(offset)
                duration = max(1.5*length/rng.uniform(.07, .16), np.sqrt(3*length/MAX_ACCEL))
                half = int(np.ceil(duration/self.dt))
                if half <= mid:
                    self.segments[0] = (a, b, mid-half, mid+half)
                    return
        raise ValueError('No unobstructed crossing of the initial path')

    def choose(self, k, a, tick):
        rng = self.rng[k]
        for _ in range(32):
            angle = rng.uniform(0., 2*np.pi)
            steps = int(rng.integers(20, 51))
            # Smoothstep reaches 1.5 times the mean speed at its midpoint.
            duration = steps*self.dt
            distance = min(rng.uniform(.08, .3)*duration/1.5, MAX_ACCEL*duration**2/6)
            b = a+distance*np.array([np.cos(angle), np.sin(angle), 0.])
            if self.free(k, a, b):
                pause = int(rng.integers(10, 31)) if rng.random() < .25 else 0
                return a, b, tick+pause, tick+pause+steps
        return a, a, tick, tick+10

    def frame(self, tick):
        # Telemetry can read past frames without advancing the random streams.
        while len(self.frames) <= tick:
            now = len(self.frames)
            boxes = {}
            for k, (a,b,start,end) in self.segments.items():
                if now >= end:
                    a,b,start,end = self.segments[k] = self.choose(k, b, now)
                u = max(0., (now-start)/(end-start))
                boxes[k] = ((a+(b-a)*u*u*(3-2*u)).tolist(), SIZE.tolist())
            self.frames.append(boxes)
        return self.frames[tick]
