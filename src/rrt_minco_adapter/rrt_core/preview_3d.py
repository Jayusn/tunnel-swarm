"""Offline occupied-voxel preview. Unobserved space is not certified free."""
import math
import numpy as np
from scipy.spatial import cKDTree

from local_rrt_core import plan
from minco_trajectory import coefficient_map, bernstein_map, bernstein_norm_bound, basis


class VoxelScene:
    def __init__(self, data, z_max=1.2, padding=0.):
        meta = data['scene']
        self.points = np.asarray(data['voxels'], dtype=float)
        resolution = float(meta['resolution'])
        if (self.points.ndim != 2 or self.points.shape[1] != 3 or not len(self.points)
                or not np.isfinite(self.points).all() or not 0 < resolution < math.inf
                or not .5 <= z_max <= 2.):
            raise ValueError('Invalid 3D map or altitude range')
        self.tree = cKDTree(self.points)
        # Level vehicle, reference at geometric centre, 10 cm tracking allowance.
        xy = math.hypot(.37, .37)/2 + .10
        vertical = .25/2 + .10
        self.half = np.array([xy, xy, vertical]) + resolution/2 + padding
        self.bounds = (*meta['bounds'], .4, min(z_max, 2.-vertical))
        self.low, self.high = np.array(self.bounds).reshape(3, 2).T
        if not np.isfinite(self.bounds).all() or np.any(self.low >= self.high):
            raise ValueError('Invalid bounds')

    def nearby(self, low, high):
        radius = np.linalg.norm((high-low)/2 + self.half)
        ids = self.tree.query_ball_point((low+high)/2, radius+1e-9)
        pts = self.points[ids]
        return pts[((pts >= low-self.half) & (pts <= high+self.half)).all(axis=1)]

    def free(self, a, b):
        a, b = np.asarray(a), np.asarray(b)
        low, high = np.minimum(a, b), np.maximum(a, b)
        if not np.all((low >= self.low) & (high <= self.high)):
            return False
        pts = self.nearby(low, high)
        if not len(pts):
            return True
        # Slab intersection. Parallel axes already overlap after nearby().
        moving = b != a
        if not moving.any():
            return False
        t = (pts[:, moving]-a[moving])/(b-a)[moving]
        dt = self.half[moving]/abs((b-a)[moving])
        enter = np.maximum(0., (t-dt).max(axis=1))
        leave = np.minimum(1., (t+dt).min(axis=1))
        return not np.any(enter <= leave+1e-12)

    def certified(self, controls, depth=0):
        low, high = controls.min(axis=0), controls.max(axis=0)
        if (np.all(low >= self.low) and np.all(high <= self.high)
                and not len(self.nearby(low, high))):
            return True
        if depth >= 14:
            return False
        left, right = [controls[0]], [controls[-1]]
        while len(controls) > 1:
            controls = (controls[1:]+controls[:-1])/2
            left.append(controls[0])
            right.append(controls[-1])
        return self.certified(np.array(left), depth+1) and self.certified(np.array(right[::-1]), depth+1)


def solve(data, z_max=1.2, seed=7):
    scene = VoxelScene(data, z_max)
    start, goal = (0., 0., .5), (4., 4., .5)
    # Leave interpolation room around the polyline. Check the actual curve separately.
    search = VoxelScene(data, z_max, padding=.035)
    route, _ = plan(search, start, goal, seed=seed, iterations=6000, optimization_time=.35)
    route = [route[0]] + [b for a, b in zip(route, route[1:]) if math.dist(a, b) > 1e-8]
    # Fixed-knot MINCO-S3 in XYZ. Refine the guide if smoothing cuts a corner.
    for subdivisions in (1, 2, 4, 8, 16):
        knots = np.vstack([np.linspace(a, b, subdivisions, endpoint=False)
                           for a, b in zip(route, route[1:])] + [goal])
        times = np.linalg.norm(np.diff(knots, axis=0), axis=1)/.2
        coeff = (coefficient_map(times) @ knots).reshape(-1, 6, 3)
        controls = bernstein_map() @ coeff
        if all(scene.certified(c) for c in controls):
            scale = 1.
            for c, dt in zip(controls, times):
                v = 5*np.diff(c, axis=0)/dt
                acc = 4*np.diff(v, axis=0)/dt
                scale = max(scale, bernstein_norm_bound(v)/.2,
                            bernstein_norm_bound(v[:, 2:])/.15,
                            math.sqrt(bernstein_norm_bound(acc)/.8))
            times *= scale*1.001
            samples = np.vstack([np.array([basis(u) for u in np.linspace(0, 1, max(2, math.ceil(t/.05)+1))]) @ c
                                 for c, t in zip(coeff, times)])
            return samples, times.sum()
    raise RuntimeError('3D MINCO curve could not be certified against occupied voxels and bounds')
