"""Stationary returns in the registered frame, shared by preview and execution."""
from collections import deque
from concurrent.futures import Future
import threading
import time
import numpy as np
from scipy.spatial import cKDTree
from online_sim import braking_progress, interval_free
from preview_3d import VoxelScene, lateral_backups


class StaticWatch:
    def __init__(self, scene):
        self.base = scene
        self.grid = VoxelScene(dict(scene=scene, voxels=scene['voxels']))
        self.frames = deque(maxlen=3)
        self.last = None
        self.added = set()
        self.passes = {}
        self.known = set(map(tuple, np.floor(self.grid.points / self.grid.resolution).astype(int)))

    def clear_rays(self, xyz, origin, cells):
        # Count independent scans, never individual beams. A hit always wins.
        candidates = list(self.added - cells)
        if not candidates or origin is None or not np.isfinite(origin).all():
            self.passes.clear()
            return False
        res = self.grid.resolution
        delta = (np.asarray(candidates)+.5)*res - origin
        ranges = np.linalg.norm(delta, axis=1)
        rays = xyz - origin
        lengths = np.linalg.norm(rays, axis=1)
        valid = lengths > .25
        if not valid.any():
            self.passes.clear()
            return False
        # The nearest direction must pass through the inner 80% of the voxel
        # and return beyond its far face. Nearer returns occlude the voxel.
        directions = rays[valid]/lengths[valid, None]
        distance, ids = cKDTree(directions).query(delta/np.maximum(ranges[:, None], 1.e-9))
        passed = ((ranges > .25) & (distance*ranges < .4*res)
                  & (lengths[valid][ids] > ranges + res))
        self.passes = {candidates[i]: self.passes.get(candidates[i], 0)+1
                       for i in np.flatnonzero(passed)}
        removed = {key for key, count in self.passes.items() if count >= 3}
        self.added.difference_update(removed)
        for frame in self.frames:
            frame.difference_update(removed)
        return bool(removed)

    def observe(self, points, stamp, origin=None):
        if self.last is not None and stamp <= self.last:
            return False
        xyz = np.asarray(points, float).reshape(-1, 3)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        if not len(xyz):
            return False
        if self.last is not None and stamp-self.last > .5:
            self.frames.clear()
            self.passes.clear()
        self.last = stamp
        g = self.grid
        inside = ((xyz >= g.low-g.half-g.resolution) &
                  (xyz <= g.high+g.half+g.resolution)).all(axis=1)
        cells = set(map(tuple, np.floor(xyz[inside]/g.resolution).astype(int))) - self.known
        removed = self.clear_rays(xyz, origin, cells)
        self.frames.append(cells)
        if len(self.frames) < 2:
            return False
        hits = cells & set.union(*list(self.frames)[:-1])
        new = hits - self.added
        self.added.update(new)
        return bool(new) or removed

    def snapshot(self):
        # The saved layer is immutable. Only the live layer can shrink.
        extra = (np.asarray(sorted(self.added)).reshape(-1, 3)+.5)*self.grid.resolution
        return dict(self.base, voxels=self.base['voxels']+extra.tolist())


def certified(scene, traj, begin=0., end=None):
    grid = VoxelScene(dict(scene=scene, voxels=scene['voxels']))
    end = traj.total_time if end is None else min(end, traj.total_time)
    return (grid.free(traj.derivative(begin), traj.derivative(begin)) and
            interval_free(traj, grid, begin, end))


def brake_sample(traj, begin, seconds, duration):
    """Time-scale the certified curve, including chain rule for v, a and jerk."""
    u = min(1., max(0., seconds/duration))
    t = min(traj.total_time, begin+braking_progress(u*duration, duration))
    p, v = traj.sample(t)
    v = np.asarray(v)
    if u >= 1. or t >= traj.total_time:
        return p, np.zeros(3), np.zeros(3), np.zeros(3)
    a = traj.derivative(t, 2)
    r = 1-3*u**2+2*u**3
    dr = 6*u*(u-1)/duration
    ddr = (12*u-6)/duration**2
    return p, v*r, a*r*r+v*dr, traj.derivative(t, 3)*r**3+3*a*r*dr+v*ddr


class Monitor:
    """One mission. Only the 50 Hz command timer advances the braking clock."""
    def __init__(self, node, preview):
        import rospy
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from visualization_msgs.msg import Marker
        self.node = node
        self.preview = preview
        self.watch = self.scene = self.brake = self.job = None
        self.blocked = False
        self.hold = self.backup = None
        self.poses = deque(maxlen=120)
        self.failed_scene = self.endpoints = self.conflict = None
        self.retry_after = 0.
        self.marked = set()
        self.markers = rospy.Publisher('/UAV0/rrt/blocking_voxels', Marker, queue_size=1, latch=True)
        self.events = rospy.Publisher('/UAV0/rrt/replan_status', String, queue_size=10, latch=True)
        self.sub = rospy.Subscriber('/UAV0/rrt/aligned_cloud', PointCloud2, self.cloud,
                                    queue_size=1, buff_size=4194304)
        if preview:
            self.service = rospy.Service('/UAV0/rrt/preview', Trigger, self.start_preview)

    def origin(self, stamp):
        with self.node.lock:
            pose = min(self.poses, key=lambda m: abs((m.header.stamp-stamp).to_sec()), default=None)
        if (pose is None or pose.header.frame_id != self.node.frame
                or abs((pose.header.stamp-stamp).to_sec()) > .05):
            return None
        p, q = pose.pose.pose.position, pose.pose.pose.orientation
        # MID360 translation in the FAST-LIO IMU frame (mid360.yaml).
        offset = np.array([-.011, -.02329, .04412])
        v = np.array([q.x, q.y, q.z])
        if not np.isclose(v@v+q.w*q.w, 1., atol=.001):
            return None
        return np.array([p.x,p.y,p.z])+offset+2*np.cross(v, np.cross(v, offset)+q.w*offset)

    def mark(self, points):
        import rospy
        from geometry_msgs.msg import Point
        from visualization_msgs.msg import Marker
        keys = set(map(tuple, points))
        if keys == self.marked:
            return
        self.marked = keys
        msg = Marker()
        msg.header.frame_id = self.node.frame
        msg.header.stamp = rospy.Time.now()
        msg.ns, msg.type = 'conflicts', Marker.CUBE_LIST
        msg.action = Marker.ADD if keys else Marker.DELETE
        msg.pose.orientation.w = 1.
        msg.scale.x = msg.scale.y = msg.scale.z = self.watch.grid.resolution * 1.12
        msg.color.r, msg.color.g, msg.color.a = 1., .36, 1.
        msg.points = [Point(*key) for key in sorted(keys)]
        self.markers.publish(msg)

    def blockers(self, scene):
        # Same axis-aligned envelope as the RRT endpoint test, including search padding.
        points = np.asarray(scene['voxels'])
        half = self.watch.grid.half + .035
        hits = [points[(np.abs(points-p) <= half).all(axis=1)] for p in self.endpoints]
        if any(len(h) for h in hits):
            return np.vstack(hits), '起点 %d，终点 %d' % tuple(map(len, hits)), True
        if self.conflict is not None:
            tr, begin = self.conflict
            times = np.linspace(begin, tr.total_time, max(2, int((tr.total_time-begin)*20)+2))
            samples = np.asarray([tr.derivative(t) for t in times])
            tree = cKDTree(points/self.watch.grid.half)
            ids = set(i for group in tree.query_ball_point(samples/self.watch.grid.half, 1., p=np.inf)
                      for i in group)
            if ids:
                return points[sorted(ids)], '原路线冲突 %d' % len(ids), False
        return [], '未定位具体冲突体素', False

    def failed(self, scene, error):
        import rospy
        self.blocked = True
        self.failed_scene = scene
        self.retry_after = rospy.Time.now().to_sec()+1.
        pts, reason, _ = self.blockers(self.scene)
        self.mark(pts)
        self.report('BLOCKED: %s；%s' % (error, reason))

    def retry(self, now):
        # Only a failed, explicitly requested preview can resume. No timer-only retries.
        n = self.node
        if (not self.preview or not self.blocked or self.failed_scene is None
                or self.scene is self.failed_scene or now.to_sec() < self.retry_after
                or n.busy or n.stopped or n.odom is None or not self.ready(now)
                or not 0 <= (now-n.odom.header.stamp).to_sec() <= .5):
            return
        self.retry_after = now.to_sec()+1.
        pts, _, endpoint_blocked = self.blockers(self.scene)
        self.mark(pts)
        if endpoint_blocked:
            self.failed_scene = self.scene
            return
        self.blocked = False
        self.failed_scene = None
        self.restart(self.endpoints[0])

    def report(self, text):
        import rospy
        rospy.logwarn('[RRT3D] %s', text)
        self.events.publish(text)

    def ready(self, now):
        return (self.scene is not None and len(self.watch.frames) >= 2 and self.watch.last is not None
                and 0 <= now.to_sec()-self.watch.last <= .5)

    def start_preview(self, _):
        import rospy
        from geometry_msgs.msg import PoseStamped
        from std_srvs.srv import TriggerResponse
        n = self.node
        with n.lock:
            if not self.ready(rospy.Time.now()) or n.odom is None:
                return TriggerResponse(False, 'Need alignment, odometry and fresh scans')
            if n.busy or n.active or n.stopped or self.blocked:
                return TriggerResponse(False, 'Already started or cancelled')
        goal = PoseStamped()
        goal.header.stamp, goal.header.frame_id = rospy.Time.now(), n.frame
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = 4., 4., .5
        n.on_goal(goal)
        return TriggerResponse(True, 'Check /UAV0/rrt/replan_status and RViz')

    def cloud(self, msg):
        import rospy
        from sensor_msgs.point_cloud2 import read_points
        n = self.node
        if msg.header.frame_id != n.frame or not 0 <= (rospy.Time.now()-msg.header.stamp).to_sec() <= .5:
            return
        if n.scene is None or n.stopped:
            return
        if self.watch is None:
            self.watch = StaticWatch(n.scene)
        changed = self.watch.observe(list(read_points(msg, ('x','y','z'), skip_nans=True)),
                                     msg.header.stamp.to_sec(), self.origin(msg.header.stamp))
        if len(self.watch.frames) < 2 or (not changed and self.scene is not None):
            return
        scene = self.watch.snapshot()
        with n.lock:
            self.scene = scene
            active, braking = n.active, self.brake
        if active is None or self.blocked:
            return
        tr, start = active[:2]
        begin = 0. if self.preview else min(tr.total_time, max(0., (rospy.Time.now()-start).to_sec()))
        if braking:
            b, duration = braking
            end = b+duration/2
            clear = certified(scene, tr, b, end)
        else:
            clear = certified(scene, tr, begin)
        if clear:
            return
        with n.lock:
            if n.active is not active or n.stopped:
                return
            self.conflict = (tr, begin)
            if self.brake:
                b, duration = self.brake
                self.hold = brake_sample(tr, b, (rospy.Time.now()-start).to_sec()-b, duration)[0]
                self.stop_conflict(rospy.Time.now(), '制动段受阻，无法保证净空')
            elif self.preview:
                self.report('CONFLICT: 地面重规划')
                n.active = None
                self.restart(tr.derivative(0))
            else:
                self.begin_brake(rospy.Time.now(), '新增障碍')

    def search_sides(self, position, diagnostic=False):
        """Never wait for MINCO on the point cloud or command callback."""
        import rospy
        n = self.node
        snapshot, active = self.scene, n.active
        goal = tuple(self.endpoints[1])
        start = tuple(position)
        future = Future()
        began = time.monotonic()
        self.backup = None if diagnostic else future

        def compute():
            try:
                candidates = lateral_backups(snapshot, start, goal)
                with n.lock:
                    latest = self.scene
                    if n.stopped or n.active is not active or self.blocked != diagnostic:
                        future.set_result([])
                        return
                valid = [(m, tr) for m, tr in candidates if certified(latest, tr)]
                for metrics, _ in valid:
                    metrics['backup_wall_s'] = time.monotonic()-began
                future.set_result(valid)
                names = ', '.join(m['bias'] for m, _ in valid) or '无可用候选'
                rospy.loginfo('[RRT3D] %s %s', '冲突时实测位置试算（不执行）' if diagnostic
                              else '制动期间备用路线', names)
            except Exception as error:
                if not future.done():
                    future.set_result([])
                rospy.logwarn('[RRT3D] 备用搜索失败：%s', error)

        threading.Thread(target=compute, daemon=True).start()

    def stop_conflict(self, now, reason):
        self.blocked = True
        self.backup = None
        self.report('CONFLICT: '+reason+'，需人工接管')
        if self.conflict is None:
            return
        self.mark(self.blockers(self.scene)[0])
        # An obstructed brake cannot authorize automatic flight. Still evaluate
        # both sides from measured XYZ rather than the invalid stop target.
        odom = self.node.odom
        if (odom is not None and self.ready(now)
                and 0 <= (now-odom.header.stamp).to_sec() <= .5):
            p = odom.pose.pose.position
            self.search_sides((p.x, p.y, p.z), diagnostic=True)

    def settled(self, position):
        p, v = self.node.odom.pose.pose.position, self.node.odom.twist.twist.linear
        return (np.linalg.norm(np.array([p.x,p.y,p.z])-position) <= .1
                and np.linalg.norm([v.x,v.y,v.z]) <= .1)

    def begin_brake(self, now, reason):
        n = self.node
        tr, start = n.active[:2]
        b = min(tr.total_time, max(0., (now-start).to_sec()))
        # Shortest simulated stop whose conservative acceleration bound fits.
        duration = next((d for d in (1., 2., 3.) if
                         tr.acceleration_bound+1.5*tr.velocity_bound/d <= .8), None)
        self.brake = (b, duration or 3.)
        if duration is None or not certified(self.scene, tr, b, b+self.brake[1]/2):
            self.hold = tr.derivative(b)
            self.stop_conflict(now, '无法保证制动净空')
        else:
            self.report('BRAKING: '+reason)
            if not self.blocked:
                self.search_sides(brake_sample(tr, b, duration, duration)[0])

    def restart(self, position):
        n = self.node
        goal, odom, request, yaw = self.job
        odom.pose.pose.position.x, odom.pose.pose.position.y = map(float, position[:2])
        n.busy = True
        self.report('REPLANNING: RRT + MINCO')
        threading.Thread(target=n.plan, args=(goal, odom, request, yaw, self.scene,
                                              float(position[2])), daemon=True).start()

    def tick(self, now, elapsed):
        n = self.node
        fresh = self.ready(now) and n.odom and 0 <= (now-n.odom.header.stamp).to_sec() <= .5
        if not fresh and not self.blocked:
            self.blocked = True
            if not self.brake:
                self.begin_brake(now, '点云或定位断流')
            self.report('BLOCKED: 点云或定位断流，停止跟踪，需人工接管')
        if self.hold is not None:
            return self.hold, np.zeros(3), np.zeros(3), np.zeros(3)
        if not self.brake:
            return None
        b, duration = self.brake
        state = brake_sample(n.active[0], b, elapsed-b, duration)
        if elapsed-b >= duration and not self.blocked and not n.busy:
            if self.settled(state[0]):
                self.restart(state[0])
            elif elapsed-b > duration+3.:
                self.blocked = True
                self.report('BLOCKED: 未在制动点停稳，需人工接管')
        return state
