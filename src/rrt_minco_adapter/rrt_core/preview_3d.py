"""Offline occupied-voxel preview. Unobserved space is not certified free."""
import math
from copy import copy
import numpy as np
from scipy.spatial import cKDTree

from local_rrt_core import plan
from trajectory_backend import build_trajectory


class VoxelScene:
    vertical_limit = .15

    def __init__(self, data, z_max=1.2, padding=0.):
        meta = data['scene']
        self.points = np.asarray(data['voxels'], dtype=float)
        resolution = float(meta['resolution'])
        if (self.points.ndim != 2 or self.points.shape[1] != 3 or not len(self.points)
                or not np.isfinite(self.points).all() or not 0 < resolution < math.inf
                or not .5 <= z_max <= 2.):
            raise ValueError('Invalid 3D map or altitude range')
        self.resolution = resolution
        self.extra = None
        self.slabs = ()
        self.tree = cKDTree(self.points)
        # Level vehicle, reference at geometric centre, 10 cm tracking allowance.
        xy = math.hypot(.37, .37)/2 + .10
        vertical = .25/2 + .10
        self.half = np.array([xy, xy, vertical]) + resolution/2 + padding
        self.bounds = (*meta['bounds'], .4, min(z_max, 2.-vertical))
        self.low, self.high = np.array(self.bounds).reshape(3, 2).T
        if not np.isfinite(self.bounds).all() or np.any(self.low >= self.high):
            raise ValueError('Invalid bounds')

    def padded(self, padding):
        # Occupied centres are immutable. Only the query radius changes.
        search = copy(self)
        search.half = self.half+padding
        return search

    def with_box(self, box):
        # Reuse the static KD-tree. Tile the box with overlapping voxel cubes.
        scene = copy(self)
        center, size = map(np.asarray, box)
        r = self.resolution
        axes = [np.linspace(-max(0., d-r)/2, max(0., d-r)/2, int(np.ceil(d/r)))
                for d in size]
        scene.extra = np.stack(np.meshgrid(*axes), axis=-1).reshape(-1, 3)+center
        scene.slabs = self.slabs+((scene.extra.min(axis=0), scene.extra.max(axis=0)),)
        if self.extra is not None:
            scene.extra = np.vstack((self.extra, scene.extra))
        return scene

    def nearby(self, low, high, static_only=False):
        radius = np.linalg.norm((high-low)/2 + self.half)
        ids = self.tree.query_ball_point((low+high)/2, radius+1e-9)
        pts = self.points[ids]
        if not static_only and self.extra is not None:
            pts = np.vstack((pts, self.extra))
        return pts[((pts >= low-self.half) & (pts <= high+self.half)).all(axis=1)]

    def free(self, a, b):
        a, b = np.asarray(a), np.asarray(b)
        low, high = np.minimum(a, b), np.maximum(a, b)
        if not np.all((low >= self.low) & (high <= self.high)):
            return False
        # Overlapping tiles form a solid box. One slab test is sufficient
        # for an RRT edge, even when the overlay contains hundreds of cubes.
        for box_min, box_max in self.slabs:
            enter, leave = 0., 1.
            for x, y, l, h, r in zip(a, b, box_min, box_max, self.half):
                if max(x, y) < l-r or min(x, y) > h+r:
                    break
                if x != y:
                    t0, t1 = (l-r-x)/(y-x), (h+r-x)/(y-x)
                    enter, leave = max(enter, min(t0, t1)), min(leave, max(t0, t1))
                    if enter > leave+1e-12:
                        break
            else:
                return False
        pts = self.nearby(low, high, static_only=True)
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

    def corridor(self, a, b):
        """Separate the edge from inflated voxels using the segment/AABB SAT axes."""
        a, b = np.asarray(a), np.asarray(b)
        if not self.free(a, b):
            raise ValueError('MINCO input edge collides')
        # Bound the corridor first. Voxels outside this box cannot constrain it.
        low = np.maximum(self.low, np.minimum(a, b)-.7)
        high = np.minimum(self.high, np.maximum(a, b)+.7)
        normals = np.vstack((np.eye(3), -np.eye(3)))
        limits = np.r_[high, -low]
        pts = self.nearby(low, high)
        if not len(pts):
            return normals, limits
        # In addition to box faces, test edge x box axes for diagonal passes.
        cross = np.cross(b-a, np.eye(3))
        lengths = np.linalg.norm(cross, axis=1)
        cross = cross[lengths > 1e-12]/lengths[lengths > 1e-12, None]
        axes = np.vstack((normals, cross, -cross))
        edge_max = np.maximum(axes@a, axes@b)
        voxel_min = pts@axes.T - np.abs(axes)@self.half
        gaps = voxel_min-edge_max
        chosen = gaps.argmax(axis=1)
        if np.any(gaps.max(axis=1) <= 1e-10):
            raise ValueError('No separating plane for 3D MINCO corridor')
        # Keep the tightest plane per direction and reserve 10% of the gap.
        indices = np.unique(chosen)
        offsets = [edge_max[i]+.9*gaps[chosen == i, i].min() for i in indices]
        return np.vstack((normals, axes[indices])), np.r_[limits, offsets]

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


def plan_trajectory(data, z_max=1.2, seed=7, start=(0., 0., .5),
                    online=False, initial_va=None, dynamic=False, scene=None):
    if scene is None:
        scene = VoxelScene(data, z_max)
    goal = (4., 4., .5)
    # Leave interpolation room around the polyline. Check the actual curve separately.
    search = scene.padded(.035)
    def fit(route, stats):
        guide = build_trajectory(route, scene, speed=.2, acceleration=.8,
                                 position_length_weight=1., position_speed_weight=1.,
                                 time_optimization=not online, pair_search=not online)
        if initial_va is not None:
            from moving_minco import MovingTrajectory
            guide = MovingTrajectory(guide, scene, *initial_va)
        if online:
            guide.rejoin = dict(method='rrt_minco', rrt_seed=stats['seed'],
                                rrt_nodes=stats['nodes'], rrt_route=np.asarray(route).tolist())
        return guide

    if online and dynamic:
        # Reuse the original bidirectional RRT* sampler in two local domains.
        # Restrict random draws only. All edges and curves use full-map checks.
        best, best_length = None, math.inf
        alternatives = []
        direct = math.dist(start, goal)
        for attempt, margin in enumerate((.6, 1.2, .6, 1.2)):
            # A detour above 30% triggers another sample, never a rejection.
            if attempt >= 2 and best_length <= 1.3*direct:
                break
            low = np.maximum(scene.low[:2], np.minimum(start[:2], goal[:2])-margin)
            high = np.minimum(scene.high[:2], np.maximum(start[:2], goal[:2])+margin)
            domain = (low[0], high[0], low[1], high[1], *scene.bounds[4:])
            try:
                route, stats = plan(search, start, goal, seed=seed+attempt//2, iterations=6000,
                                sample_bounds=domain, timeout=.22, optimization_time=.04)
                candidate = fit(route, stats)
            except (RuntimeError, ValueError, np.linalg.LinAlgError):
                continue
            length = np.linalg.norm(np.diff(candidate.points, axis=0), axis=1).sum()
            alternatives.append(candidate)
            if length < best_length:
                best, best_length = candidate, length
        if best is not None:
            best.backups = [c for c in alternatives if c is not best]
            return best

    # Keep the whole workspace available if a local passage cannot be found.
    route, stats = plan(search, start, goal, seed=seed, iterations=6000,
                    line_bias=.5 if online and not dynamic else 0.,
                    timeout=.55 if online else 8., optimization_time=.015 if online else .35)
    return fit(route, stats)


def solve(data, z_max=1.2, seed=7):
    trajectory = plan_trajectory(data, z_max, seed)
    times = np.linspace(0., trajectory.total_time, math.ceil(trajectory.total_time/.05)+1)
    return np.array([trajectory.sample(t)[0] for t in times]), trajectory.total_time
