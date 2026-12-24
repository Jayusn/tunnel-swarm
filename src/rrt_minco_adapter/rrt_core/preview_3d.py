"""Static occupied-voxel planning. Unobserved space is not certified free."""
import math
from copy import copy
import numpy as np
from scipy.spatial import cKDTree

from local_rrt_core import plan
from trajectory_backend import build_trajectory


class VoxelScene:
    vertical_limit = .15

    def __init__(self, data, z_max=1.5, padding=0.):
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
        # Centre to voxel surface, including the level vehicle and tracking allowance.
        xy = .30  # 37 cm square footprint leaves about 3.8 cm beyond its half-diagonal.
        vertical = .25/2 + .10
        self.half = np.array([xy, xy, vertical]) + resolution/2 + padding
        # Both saved-map Z and the local PositionCommand Z must respect the cap.
        shift = float(meta.get('local_to_map_z', 0.))
        if not math.isfinite(shift):
            raise ValueError('Invalid local-to-map altitude offset')
        z_max += min(0., shift)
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


def channel_sampler(search, start, goal, side):
    """Bias samples along an arch above or on either side of the direct chord."""
    a, b = np.asarray(start), np.asarray(goal)
    delta = b-a
    span = np.linalg.norm(delta[:2])
    normal = np.array([-delta[1], delta[0], 0.])/max(span, 1.e-9)
    # Use only nearby columns, ignoring unrelated walls and high ceilings.
    low, high = np.minimum(a, b), np.maximum(a, b)
    high[2] = search.high[2]
    pts = search.nearby(low, high)
    width = np.abs(normal) @ search.half
    lateral = (pts-a) @ normal
    mask = (abs(lateral) <= width) & (pts[:, 2]+search.half[2] >= low[2])
    top = min(search.high[2]-.02, max(pts[mask, 2], default=low[2])+search.half[2]+.10)
    offset = width + max(side*lateral[mask], default=0.) + .18

    def sample(rng):
        t = rng.random()
        point = a+t*delta
        ramp = min(1., 4*t, 4*(1-t))
        if side:
            point += normal*(side*offset*ramp)
        else:
            point[2] += ramp*(top-point[2])
        return tuple(min(h, max(l, rng.gauss(x, sigma)))
                     for x, sigma, l, h in zip(point, (.18,.18,.12), search.low, search.high))
    return sample


def quality(trajectory, scene):
    """Rank certified MINCO curves. Clearance is sampled, never a collision test."""
    points = np.asarray(trajectory.points)
    edges = np.diff(points, axis=0)
    ds = np.linalg.norm(edges, axis=1)
    moving = ds > 1.e-7
    tangent = edges[moving]/ds[moving, None]
    # Integrated absolute curvature (rad), independent of flight speed.
    turn = np.arccos(np.clip((tangent[1:]*tangent[:-1]).sum(axis=1), -1., 1.)).sum()
    # Extra distance to inflated occupied boxes, saturated at 20 cm.
    gap = .20
    radius = np.linalg.norm(scene.half)+gap
    for p in points:
        ids = scene.tree.query_ball_point(p, radius)
        near = scene.points[ids]
        if scene.extra is not None:
            near = np.vstack((near, scene.extra))
        if len(near):
            distances = np.linalg.norm(np.maximum(abs(near-p)-scene.half, 0.), axis=1)
            gap = min(gap, distances.min())
    # Metre-equivalent costs: distance, time at 0.2 m/s, bending and proximity.
    score = ds.sum() + .05*trajectory.total_time + .15*turn + 2*(.20-gap)
    return dict(score=float(score), length_m=float(ds.sum()), duration_s=float(trajectory.total_time),
                turn_rad=float(turn), extra_gap_capped_m=float(gap))


def lateral_backups(data, start, goal, seed=7):
    """Short RRT searches via opposite sides of the first obstructed chord segment."""
    scene = VoxelScene(dict(scene=data, voxels=data['voxels']))
    search = scene.padded(.035)
    a, b = np.asarray(start, float), np.asarray(goal, float)
    delta = b-a
    span = np.linalg.norm(delta[:2])
    if span < .1 or not all(search.free(p, p) for p in (a, b)):
        return []
    normal = np.array([-delta[1], delta[0], 0.])/span
    # Pick lateral guides from the inflated obstacle footprint. Only the
    # sampling domain is local; all edges and MINCO curves use the full map.
    chord = np.linspace(a, b, max(3, int(np.ceil(np.linalg.norm(delta)/.1))+1))
    center = next((p for p in chord if not search.free(p, p)), (a+b)/2)
    candidates = []
    for side, name in ((1, 'local_left'), (-1, 'local_right')):
        for offset in (.6, 1., 1.4):
            pivot = center + side*offset*normal
            if not search.free(pivot, pivot):
                continue
            try:
                route = [tuple(a)]
                for end in (pivot, b):
                    base = np.asarray(route[-1])
                    low = np.maximum(search.low, np.minimum(base, end)-.7)
                    high = np.minimum(search.high, np.maximum(base, end)+.7)
                    leg, _ = plan(search, base, end, seed=seed+side,
                                  sample_bounds=tuple(np.column_stack((low, high)).ravel()),
                                  line_bias=.65, timeout=.12, optimization_time=.015)
                    route.extend(leg[1:])
                curve = build_trajectory(route, scene, speed=.2, acceleration=.8,
                                         position_length_weight=1., position_speed_weight=1.,
                                         time_optimization=False, pair_search=False)
            except (RuntimeError, ValueError, np.linalg.LinAlgError):
                continue
            candidates.append((dict(quality(curve, scene), bias=name), curve))
            break
    return sorted(candidates, key=lambda pair: pair[0]['score'])


def guided_plan(scene, search, start, goal, seed, fit):
    for point in (start, goal):
        if not search.free(point, point):
            raise ValueError('Start/goal in obstacle clearance or outside scene')
    if search.free(start, goal):
        return fit([start, goal], {})
    candidates = []
    failures = []
    for i, name in enumerate(('above', 'left', 'right', 'global')):
        global_search = name == 'global'
        if global_search and candidates and min(m['length_m'] for m, _ in candidates) <= 1.3*math.dist(start, goal):
            break
        sampler = None if global_search else channel_sampler(search, start, goal, (0, 1, -1)[i])
        try:
            route, stats = plan(search, start, goal, seed=seed if global_search else seed+i,
                                iterations=6000, guide_sample=sampler,
                                line_bias=0. if global_search else .55,
                                timeout=8. if global_search else .45,
                                optimization_time=.35 if global_search else .06)
            trajectory = fit(route, stats)
        except (RuntimeError, ValueError, np.linalg.LinAlgError) as error:
            failures.append(f'{name}: {error}')
            continue
        metrics = quality(trajectory, scene)
        candidates.append((dict(metrics, bias=name), trajectory))
    if not candidates:
        raise RuntimeError('; '.join(failures))
    selected, best = min(candidates, key=lambda pair: pair[0]['score'])
    best.selection = dict(selected=selected['bias'], candidates=[m for m, _ in candidates],
                          failures=failures)
    return best


def plan_trajectory(data, z_max=1.5, seed=7, start=(0., 0., .5),
                    online=False, initial_va=None, dynamic=False, scene=None, goal=(4., 4., .5),
                    *, max_speed=.2):
    if scene is None:
        scene = VoxelScene(data, z_max)
    # Leave interpolation room around the polyline. Check the actual curve separately.
    search = scene.padded(.035)
    def fit(route, stats):
        guide = build_trajectory(route, scene, speed=max_speed, acceleration=.8,
                                 position_length_weight=1., position_speed_weight=1.,
                                 time_optimization=not online, pair_search=not online)
        if initial_va is not None:
            from moving_minco import MovingTrajectory
            guide = MovingTrajectory(guide, scene, *initial_va)
        if online:
            guide.rejoin = dict(method='rrt_minco', rrt_seed=stats['seed'],
                                rrt_nodes=stats['nodes'], rrt_route=np.asarray(route).tolist())
        return guide

    if not online:
        return guided_plan(scene, search, start, goal, seed, fit)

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


def solve(data, z_max=1.5, seed=7):
    trajectory = plan_trajectory(data, z_max, seed)
    times = np.linspace(0., trajectory.total_time, math.ceil(trajectory.total_time/.05)+1)
    return np.array([trajectory.sample(t)[0] for t in times]), trajectory.total_time
