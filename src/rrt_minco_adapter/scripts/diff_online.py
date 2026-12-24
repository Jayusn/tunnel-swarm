#!/usr/bin/env python3
"""Official Diff/SUPER online trajectories -> match_ws mission, RViz and MPC interfaces."""
import copy
import json
import math
from pathlib import Path
import sys
from threading import RLock

import numpy as np
import rospy
import rospkg
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as Route
from quadrotor_msgs.msg import PositionCommand
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger, TriggerResponse
from traj_utils.msg import PolyTraj

sys.path.insert(0, str(Path(rospkg.RosPack().get_path('rrt_minco_adapter'))/'rrt_core'))
from minco_trajectory import basis, bernstein_map, piece_norm_bounds

FRAME = 'UAV0/camera_init'
TASK = '/UAV0/rrt/'


class Curve:
    def __init__(self, msg, preview=False, degree=5):
        dt = np.asarray(msg.duration, float)
        if msg.order != degree or not len(dt) or not np.isfinite(dt).all() or min(dt) <= 0:
            raise ValueError('Invalid polynomial order/durations')
        self.degree = degree
        self.start = msg.start_time
        self.ends = dt.cumsum()
        self.coeff = np.stack([np.asarray(c, float).reshape(len(dt), degree+1)[:, ::-1]
                               for c in (msg.coef_x, msg.coef_y, msg.coef_z)], axis=2)
        transform = bernstein_map() if degree == 5 else np.array([
            [math.comb(i, k)/math.comb(degree, k) for k in range(degree+1)]
            for i in range(degree+1)])
        controls = transform @ (self.coeff * dt[:, None, None]**np.arange(degree+1)[None, :, None])
        if not np.isfinite(controls).all():
            raise ValueError('Invalid polynomial coefficients')
        v = degree*np.diff(controls, axis=1)/dt[:, None, None]
        a = (degree-1)*np.diff(v, axis=1)/dt[:, None, None]
        self.limits = [float(piece_norm_bounds(arr).max()) for arr in (v, v[:, :, 2:], a)]
        self.violation = ''
        self.hold = self.limits[0] < 1e-6
        if np.any(controls < [-2., -2., .4]) or np.any(controls > [6., 6., 1.5]):
            self.violation = 'control hull outside test bounds: %s to %s' % (
                controls.min(axis=(0, 1)), controls.max(axis=(0, 1)))
        elif np.any(np.array(self.limits) > np.array([.5, .15, .8])+1e-6):
            self.violation = 'speed/vz/acc bounds %.3f/%.3f/%.3f' % tuple(self.limits)
        if self.violation and not preview:
            raise ValueError(self.violation)

    def sample(self, t, order=0):
        if t >= self.ends[-1] and order:
            return np.zeros(3)
        t = min(max(t, 0.), self.ends[-1])
        i = self.ends.searchsorted(t)
        u = t-(self.ends[i-1] if i else 0.)
        if self.degree == 5:
            return basis(u, order) @ self.coeff[i]
        powers = [math.factorial(k)/math.factorial(k-order)*u**(k-order)
                  for k in range(order, self.degree+1)]
        return powers @ self.coeff[i, order:]


class Bridge:
    def __init__(self):
        self.super_mode = rospy.get_param('~super_online', False)
        self.name = 'super' if self.super_mode else 'diff'
        self.ns = '/UAV0/'+self.name+'/'
        if rospy.get_param('~map_file', ''):
            raise ValueError('Online planning requires live inputs only')
        self.preview = rospy.get_param('~preview_only', True)
        self.lock = RLock()
        self.odom = self.request = self.curve = None
        self.stopped = False
        self.cloud_time = self.beat = rospy.Time()
        self.seq = 0
        self.goal = rospy.Publisher(self.ns+'goal', PoseStamped, queue_size=1)
        self.pose = rospy.Publisher(self.ns+'odom', Odometry, queue_size=1)
        self.ready = rospy.Publisher(self.ns+'ready', Bool, queue_size=1)
        self.route = rospy.Publisher(TASK+'path', Route, queue_size=1, latch=True)
        self.poly = rospy.Publisher(TASK+'polynomial', String, queue_size=1)
        self.status = rospy.Publisher(TASK+'replan_status', String, queue_size=1, latch=True)
        if self.preview:
            self.service = rospy.Service(TASK+'preview', Trigger, self.preview_goal)
        else:
            self.command = rospy.Publisher('~command', PositionCommand, queue_size=1)
            rospy.Subscriber(TASK+'mission_status', String, self.phase)
            rospy.Subscriber('/UAV0/mission/rc_land_active', Bool, self.land)
            rospy.Subscriber(TASK+'mission_goal', PoseStamped, self.begin)
        rospy.Subscriber('/UAV0/fast_lio/Odom_high_freq', Odometry, self.position, queue_size=1)
        rospy.Subscriber('/UAV0/fast_lio/cloud_registered', PointCloud2, self.cloud,
                         queue_size=1, buff_size=2**24)
        if self.super_mode:
            from super_online import polynomial_type, show_occupancy
            self.occupancy = show_occupancy(FRAME)
            self.native = rospy.Subscriber(self.ns+'trajectory', polynomial_type(),
                                           self.super_message, queue_size=20, tcp_nodelay=True)
        else:
            rospy.Subscriber(self.ns+'heartbeat', Empty, self.heartbeat, queue_size=1)
            rospy.Subscriber(self.ns+'trajectory', PolyTraj, self.trajectory, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(.02), self.tick)

    def super_message(self, msg):
        from super_online import position_segment
        with self.lock:
            if self.stopped or self.request is None or msg.header.stamp < self.request:
                return
            self.beat = msg.header.stamp
            try:
                segment = position_segment(msg)
            except ValueError as error:
                self.fail(str(error))
                return
            if segment is not None:
                self.trajectory(segment)

    def phase(self, msg):
        if json.loads(msg.data)['phase'] in ('CANCELLED', 'FAILED', 'LAND_REQUESTED', 'LANDING', 'DONE'):
            self.land(Bool(True))

    def land(self, msg):
        if msg.data:
            with self.lock:
                self.stopped = True
                self.curve = None

    def heartbeat(self, _):
        with self.lock:
            self.beat = rospy.Time.now()

    def cloud(self, msg):
        if msg.header.frame_id == FRAME and msg.width*msg.height:
            with self.lock:
                self.cloud_time = msg.header.stamp

    def position(self, msg):
        if msg.header.frame_id != FRAME:
            return
        if self.preview and not self.super_mode:
            msg = copy.deepcopy(msg)
            msg.pose.pose.position.z = .5
        with self.lock:
            self.odom = msg
        self.pose.publish(msg)

    def available(self, now):
        # SUPER starts its heartbeats only after committing the first trajectory.
        stamps = [self.cloud_time, self.odom.header.stamp] if self.odom is not None else []
        if not self.super_mode or (self.curve and now < self.curve.start+rospy.Duration(self.curve.ends[-1])):
            stamps.append(self.beat)
        if self.super_mode and not self.native.get_num_connections():
            return False
        return (not self.stopped and self.odom is not None and self.goal.get_num_connections() > 0
                and self.pose.get_num_connections() > 0 and
                all(not t.is_zero() and 0 <= (now-t).to_sec() <= .5
                    for t in stamps))

    def preview_goal(self, _):
        goal = PoseStamped()
        goal.header.frame_id, goal.header.stamp = FRAME, rospy.Time.now()
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = 4., 4., .5
        goal.pose.orientation.w = 1.
        ok = self.begin(goal)
        return TriggerResponse(ok, 'Watch /UAV0/rrt/replan_status' if ok else 'Check '+self.ns+'ready')

    def begin(self, msg):
        with self.lock:
            if self.stopped:
                return False
            if msg.header.frame_id != FRAME or not self.available(rospy.Time.now()):
                if not self.preview:
                    self.request = msg.header.stamp
                    self.fail('Goal frame mismatch or live planner input unavailable')
                return False
            q = self.odom.pose.pose.orientation
            self.yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            self.request = msg.header.stamp
            self.curve = None
            self.status.publish('PLANNING')
            self.goal.publish(msg)
            return True

    def fail(self, reason):
        self.curve = None
        self.route.publish(Route())
        self.status.publish('BLOCKED: '+reason)
        rospy.logerr('%s online: %s', self.name, reason)
        if not self.preview:
            self.stopped = True
            self.poly.publish(json.dumps(dict(order=0, start_ns=str(self.request.to_nsec()), error=reason)))

    def trajectory(self, msg):
        with self.lock:
            if (self.stopped or self.request is None or msg.start_time < self.request
                    or (self.curve is not None and msg.start_time <= self.curve.start)):
                return
            try:
                curve = Curve(msg, preview=self.preview, degree=7 if self.super_mode else 5)
                if not 0 <= (rospy.Time.now()-curve.start).to_sec() < curve.ends[-1]:
                    raise ValueError('Expired polynomial trajectory')
            except ValueError as error:
                self.fail(str(error))
                return
            self.seq += 1
            self.curve = curve
            self.poly.publish(json.dumps(dict(planner=self.name+'_online', dimensions=3, order=msg.order,
                frame_id=FRAME, start_ns=str(self.request.to_nsec()), yaw=self.yaw,
                execution_start_ns=str(curve.start.to_nsec()), trajectory_id=self.seq,
                native_id=msg.traj_id, preview_only=self.preview, violation=curve.violation,
                hold=curve.hold, duration=msg.duration, coef_x=msg.coef_x,
                coef_y=msg.coef_y, coef_z=msg.coef_z, derivative_bounds=curve.limits)))
            path = Route()
            path.header.frame_id, path.header.stamp = FRAME, curve.start
            for t in np.linspace(0., curve.ends[-1], 101):
                p = PoseStamped(header=path.header)
                p.pose.position.x, p.pose.position.y, p.pose.position.z = curve.sample(t)
                p.pose.orientation.w = 1.
                path.poses.append(p)
            self.route.publish(path)
            if curve.violation:
                self.status.publish('PREVIEW ONLY: trajectory=%d %s' % (self.seq, curve.violation))
            elif curve.hold:
                self.status.publish('HOLD: stationary trajectory')
            else:
                self.status.publish('READY trajectory=%d planner=%s_online' % (self.seq, self.name))

    def tick(self, _):
        with self.lock:
            now = rospy.Time.now()
            ready = self.available(now)
            self.ready.publish(ready)
            if self.stopped or self.request is None:
                return
            if not ready:
                self.fail('Stale sensor input or planner heartbeat')
                self.request = None
                return
            if self.preview or self.curve is None:
                return
            t = (now-self.curve.start).to_sec()
            if t < 0:
                return
            cmd = PositionCommand()
            cmd.header.stamp, cmd.header.frame_id = now, FRAME
            cmd.yaw, cmd.trajectory_id = self.yaw, self.seq
            cmd.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
            for k, vec in enumerate((cmd.position, cmd.velocity, cmd.acceleration, cmd.jerk)):
                vec.x, vec.y, vec.z = self.curve.sample(t, k)
            self.command.publish(cmd)


if __name__ == '__main__':
    rospy.init_node('diff_online_bridge')
    Bridge()
    rospy.spin()
