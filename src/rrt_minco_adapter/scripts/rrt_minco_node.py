#!/usr/bin/env python3
"""RRT/MINCO static-scene adapter using match_ws PositionCommand messages."""
import json
import copy
import math
from pathlib import Path
import sys
import threading
import time

import numpy as np
import rospkg
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import String, Bool

PACKAGE = Path(rospkg.RosPack().get_path('rrt_minco_adapter'))
sys.path.insert(0, str(PACKAGE / 'scripts'))
from plan_rrt import solve


class RrtMincoNode:
    def __init__(self):
        self.planner = rospy.get_param('~planner', 'rrt')
        if self.planner not in ('rrt', 'rrt3d', 'super', 'diff'):
            raise ValueError('planner must be rrt, rrt3d, super or diff')
        scene_file = rospy.get_param('~scene_file', '')
        self.scene = json.loads(Path(scene_file).expanduser().read_text()) if scene_file else None
        self.frame = rospy.get_param('~frame_id', 'UAV0/camera_init')
        self.xyz = self.planner == 'rrt3d'
        if self.xyz and self.frame != 'UAV0/saved_map':
            raise ValueError('rrt3d requires a registered saved map')
        self.fixed_height = None if self.xyz else rospy.get_param('~fixed_height', None)
        if self.fixed_height is not None:
            self.fixed_height = float(self.fixed_height)
            if not math.isfinite(self.fixed_height):
                raise ValueError('Invalid fixed_height')
        self.boundary_clearance = rospy.get_param('~boundary_clearance', None)
        if self.boundary_clearance is not None:
            self.boundary_clearance = float(self.boundary_clearance)
            if not math.isfinite(self.boundary_clearance) or self.boundary_clearance < 0:
                raise ValueError('Invalid boundary_clearance')
        self.options = dict(speed=float(rospy.get_param('~speed', .6)),
                            acceleration=float(rospy.get_param('~acceleration', .8)),
                            clearance=float(rospy.get_param('~clearance', .2)),
                            reserve=float(rospy.get_param('~tracking_margin', .1)))
        for key, value in self.options.items():
            if not math.isfinite(value) or value < 0 or (key != 'reserve' and value == 0):
                raise ValueError('Invalid planning parameter: ' + key)
        if self.scene is not None:
            self.validate_scene(self.scene)
        self.lock = threading.Lock()
        self.odom = None
        self.mpc_reference = None
        self.busy = False
        self.active = None
        self.stopped = False
        self.trajectory_id = 0
        self.polynomial_pub = rospy.Publisher('~polynomial', String, queue_size=1)
        self.path_pub = rospy.Publisher('~path', RosPath, queue_size=1, latch=True)
        self.monitor = None
        self.preview = rospy.get_param('~preview_only', False)
        if self.preview or rospy.get_param('~online_static', False):
            if not self.xyz:
                raise ValueError('Online static mode requires rrt3d')
            from static_watch import Monitor
            self.monitor = Monitor(self, self.preview)
        if not self.preview:
            self.command_pub = rospy.Publisher('~pos_cmd', PositionCommand, queue_size=1)
        self.odom_sub = rospy.Subscriber('~odom', Odometry, self.on_odom, queue_size=1)
        if not self.preview:
            self.goal_sub = rospy.Subscriber('~goal', PoseStamped, self.on_goal, queue_size=1)
        self.scene_sub = rospy.Subscriber('~scene', String, self.on_scene, queue_size=1)
        self.rc_land_sub = rospy.Subscriber(
            "/UAV0/mission/rc_land_active", Bool, self.on_rc_land, queue_size=1)
        if self.xyz:
            self.reference_sub = rospy.Subscriber(
                '/mpc_controller_node/mpc/reference_trajectory', RosPath, self.on_reference, queue_size=1)
            self.status_sub = rospy.Subscriber('/UAV0/rrt/mission_status', String, self.on_status)
        self.timer = rospy.Timer(rospy.Duration(.02), self.on_timer)
        rospy.loginfo('%s ready: %s, frame=%s', self.planner,
                      'preview' if self.preview else 'online static' if self.monitor else 'static scene',
                      self.frame)

    def on_status(self, msg):
        # A mission can be cancelled while the static solver is still running.
        if json.loads(msg.data)['phase'] in ('CANCELLED', 'FAILED', 'DONE'):
            with self.lock:
                self.stopped = True
                self.active = None

    def on_rc_land(self, msg):
        if msg.data:
            with self.lock:
                self.stopped = True
                self.active = None
            rospy.logwarn('AutoTrans CH10 landing: RRT command output stopped until restart')

    def validate_scene(self, scene):
        if self.xyz and (not scene.get('voxels') or scene.get('frame_id') != self.frame):
            raise ValueError('rrt3d requires aligned saved-map voxels')
        bounds = np.asarray(scene['bounds'], dtype=float)
        boxes = np.asarray(scene['boxes'], dtype=float).reshape(-1, 4)
        if (bounds.shape != (4,) or not np.isfinite(bounds).all()
                or bounds[0] >= bounds[1] or bounds[2] >= bounds[3]
                or not np.isfinite(boxes).all() or np.any(boxes[:, 2:] <= 0)):
            raise ValueError('Invalid static scene bounds/boxes')
        if scene.get('frame_id', self.frame) != self.frame:
            raise ValueError('Scene frame mismatch')

    def on_scene(self, msg):
        try:
            scene = json.loads(msg.data)
            self.validate_scene(scene)
            with self.lock:
                self.scene = scene
            rospy.loginfo('Received static scene: %d obstacle rectangles', len(scene['boxes']))
        except (ValueError, KeyError, TypeError) as error:
            rospy.logwarn('Invalid scene: %s', error)

    def on_reference(self, msg):
        if msg.poses:
            with self.lock:
                self.mpc_reference = (msg.header.stamp, msg.poses[0].pose.position.z)

    def on_odom(self, msg):
        with self.lock:
            self.odom = msg
            if self.monitor:
                self.monitor.poses.append(msg)

    def fail(self, request, error):
        self.polynomial_pub.publish(String(data=json.dumps(
            dict(order=0, planner=self.planner, start_ns=request, frame_id=self.frame, error=str(error)))))
        rospy.logwarn('%s request rejected: %s', self.planner, error)

    def on_goal(self, msg):
        msg = copy.deepcopy(msg)
        if self.fixed_height is not None:
            msg.pose.position.z = self.fixed_height
        request = str((msg.header.stamp if msg.header.stamp != rospy.Time()
                       else rospy.Time.now()).to_nsec())
        with self.lock:
            if self.stopped:
                self.fail(request, "Mission stopped; restart after landing")
                return
            odom = self.odom
            scene = self.scene
            if scene is None:
                self.fail(request, 'Static scene required; freeze the surveyed point cloud first')
                return
            if self.busy:
                self.fail(request, 'Planner busy; retry after the current result')
                return
            if odom is None:
                self.fail(request, 'Odometry required')
                return
            age = (rospy.Time.now() - odom.header.stamp).to_sec()
            if odom.header.frame_id != self.frame or msg.header.frame_id != self.frame:
                self.fail(request, 'Odometry, goal and scene must use frame ' + self.frame)
                return
            if age < 0 or age > 1.:
                self.fail(request, 'Odometry timestamp is not fresh')
                return
            p, v, q = odom.pose.pose.position, odom.twist.twist.linear, odom.pose.pose.orientation
            g = msg.pose.position
            values = [p.x, p.y, p.z, v.x, v.y, v.z, g.x, g.y, g.z, q.x, q.y, q.z, q.w]
            if not np.isfinite(values).all():
                self.fail(request, 'Non-finite odometry or goal')
                return
            norm = np.linalg.norm([q.x, q.y, q.z, q.w])
            if norm < 1e-6:
                self.fail(request, 'Valid odometry orientation required')
                return
            x, y, z, w = np.array([q.x, q.y, q.z, q.w]) / norm
            yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
            # 首条三维轨迹沿用悬停参考，先转到保存地图坐标系再规划和验碰。
            start_z = p.z
            if self.xyz and self.trajectory_id == 0 and 'local_to_map_z' in scene and self.mpc_reference:
                stamp, local_z = self.mpc_reference
                reference_z = local_z + scene['local_to_map_z']
                if 0. <= (rospy.Time.now() - stamp).to_sec() <= 1. and math.isfinite(reference_z):
                    start_z = reference_z
            if self.monitor:
                if self.active or self.monitor.blocked or not self.monitor.ready(rospy.Time.now()):
                    self.fail(request, 'Need fresh aligned scans and no active trajectory')
                    return
                scene = self.monitor.scene
                odom = copy.deepcopy(odom)
                if self.preview:
                    start_z = .5 + scene['local_to_map_z']
                self.monitor.job = (msg, odom, request, yaw)
                self.monitor.report('PLANNING')
            self.busy = True
        threading.Thread(target=self.plan, args=(msg, odom, request, yaw, scene, start_z), daemon=True).start()

    def plan(self, goal, odom, request, yaw, scene, start_z):
        try:
            p, g = odom.pose.pose.position, goal.pose.position
            if self.monitor:
                self.monitor.endpoints = ([p.x, p.y, start_z], [g.x, g.y, g.z])
                attempted = scene
            scene = dict(scene)
            if self.boundary_clearance is not None:
                scene['boundary_clearance'] = self.boundary_clearance
            if self.xyz:
                from plan_rrt import polynomial_3d, solve_3d
                start_xyz, goal_xyz = [p.x, p.y, start_z], [g.x, g.y, g.z]
                backups = []
                if self.monitor:
                    from static_watch import certified
                    future = self.monitor.backup
                    if future is not None:
                        backups = future.result()  # planner thread only, after stopping
                        checked_at = time.monotonic()
                        with self.lock:
                            if self.stopped or self.monitor.blocked:
                                return
                            scene = attempted = self.monitor.scene
                for attempt in range(3):
                    valid = [(m, tr) for m, tr in backups
                             if np.allclose(tr.points[0], start_xyz, atol=1.e-6, rtol=0.)
                             and np.allclose(tr.points[-1], goal_xyz, atol=1.e-6, rtol=0.)
                             and certified(scene, tr)]
                    if valid:
                        selected, trajectory = valid[0]
                        trajectory.selection = dict(selected=selected['bias'],
                                                    candidates=[m for m, _ in valid], failures=[])
                        # Include the work done during braking, excluding idle hold time.
                        began = checked_at - selected['backup_wall_s']
                        trajectory, result = polynomial_3d(trajectory, start_xyz, goal_xyz, began)
                    else:
                        trajectory, result = solve_3d(scene, start_xyz, goal_xyz)
                    if not self.monitor:
                        break
                    with self.lock:
                        if self.stopped or self.monitor.blocked:
                            return
                        latest = self.monitor.scene
                    if certified(latest, trajectory):
                        break
                    if latest is scene or attempt == 2:
                        raise ValueError('New obstacle during solve or uncertified route')
                    self.monitor.report('REPLANNING: 求解期间发现新障碍，更新地图')
                    scene = attempted = latest
            elif self.planner == 'super':
                from plan_super import solve as super_solve
                trajectory, result = super_solve(scene, [p.x, p.y], [g.x, g.y], height=g.z, **self.options)
            elif self.planner == 'diff':
                from plan_diff import solve as diff_solve
                trajectory, result = diff_solve(scene, [p.x, p.y], [g.x, g.y], height=g.z, **self.options)
            else:
                trajectory, result = solve(scene, [p.x, p.y], [g.x, g.y], **self.options)
            result['planner'] = self.planner
            path = RosPath()
            path.header.frame_id = self.frame
            for t in np.linspace(0., trajectory.total_time,
                                 max(2, int(math.ceil(trajectory.total_time / .1)) + 1)):
                position, _ = trajectory.sample(float(t))
                pose = PoseStamped()
                pose.header.frame_id = self.frame
                pose.pose.position.x, pose.pose.position.y = map(float, position[:2])
                pose.pose.position.z = float(position[2]) if self.xyz else g.z
                pose.pose.orientation.z = math.sin(yaw / 2)
                pose.pose.orientation.w = math.cos(yaw / 2)
                path.poses.append(pose)
            if self.monitor:
                # Recheck only if more points arrived while preparing ROS messages.
                for _ in range(5):
                    if latest is self.monitor.scene:
                        break
                    latest = self.monitor.scene
                    if not certified(latest, trajectory):
                        raise ValueError('New obstacle during solve or uncertified route')
            with self.lock:
                if self.stopped:
                    return
                start_time = rospy.Time.now()
                if self.monitor:
                    if (self.monitor.blocked or not self.monitor.ready(start_time)
                            or latest is not self.monitor.scene or self.odom is None
                            or not 0 <= (start_time-self.odom.header.stamp).to_sec() <= .5):
                        raise ValueError('Stale input, map changed or stop not certified')
                    if self.monitor.brake and not self.monitor.settled(start_xyz):
                        raise ValueError('Brake handoff no longer settled')
                    self.monitor.brake = self.monitor.backup = None
                    self.monitor.conflict = self.monitor.failed_scene = None
                    self.monitor.mark([])
                self.trajectory_id += 1
                result.update(frame_id=self.frame, dimensions=3, start_ns=request,
                              execution_start_ns=str(start_time.to_nsec()),
                              trajectory_id=self.trajectory_id, yaw=float(yaw))
                if not self.xyz:
                    result['coef_z'] = ([0.] * result['order'] + [float(g.z)]) * len(trajectory.durations)
                path.header.stamp = start_time
                for pose in path.poses:
                    pose.header.stamp = start_time
                self.polynomial_pub.publish(String(data=json.dumps(result, allow_nan=False)))
                self.path_pub.publish(path)
                self.active = (trajectory, start_time, g.z, yaw, self.trajectory_id)
                if self.monitor:
                    self.monitor.report('READY trajectory=%d added=%d' % (
                        self.trajectory_id, len(self.monitor.watch.added)))
            rospy.loginfo('%s trajectory %d ready: %.3fs planning, %.3fs duration',
                          self.planner, self.trajectory_id, result['total_wall_s'], trajectory.total_time)
        except Exception as error:
            with self.lock:
                if self.monitor:
                    if self.stopped or self.monitor.blocked:
                        return
                    self.monitor.failed(attempted, error)
                    self.path_pub.publish(RosPath(header=goal.header))
                if not self.monitor or not self.active:
                    self.fail(request, error)
        finally:
            with self.lock:
                self.busy = False

    def on_timer(self, _event):
        with self.lock:
            if self.active is None:
                if self.preview:
                    self.monitor.retry(rospy.Time.now())
                return
            if self.preview:
                if not self.monitor.ready(rospy.Time.now()):
                    self.active = None
                    self.monitor.blocked = True
                    self.monitor.failed_scene = None
                    path = RosPath()
                    path.header.frame_id = self.frame
                    self.path_pub.publish(path)
                    self.monitor.report('BLOCKED: 预览点云中断，重启地面测试')
                return
            trajectory, start, height, yaw, trajectory_id = self.active
            now = rospy.Time.now()
            elapsed = max(0., (now - start).to_sec())
            t = min(elapsed, trajectory.total_time)
            position, velocity = trajectory.sample(t)
            acceleration = trajectory.derivative(t, 2)
            jerk = trajectory.derivative(t, 3)
            if elapsed >= trajectory.total_time:
                velocity = acceleration = jerk = np.zeros(len(position))
            if self.monitor:
                braking = self.monitor.tick(now, elapsed)
                if braking is not None:
                    position, velocity, acceleration, jerk = braking
            msg = PositionCommand()
            msg.header.stamp, msg.header.frame_id = now, self.frame
            for field, values in ((msg.position, position), (msg.velocity, velocity),
                                  (msg.acceleration, acceleration), (msg.jerk, jerk)):
                field.x, field.y = map(float, values[:2])
                if self.xyz:
                    field.z = float(values[2])
            if not self.xyz:
                msg.position.z = height
            msg.yaw, msg.yaw_dot = yaw, 0.
            msg.trajectory_id = trajectory_id
            msg.trajectory_flag = PositionCommand.TRAJECTORY_STATUS_READY
            self.command_pub.publish(msg)


if __name__ == '__main__':
    rospy.init_node('rrt_minco_adapter')
    node = RrtMincoNode()
    rospy.spin()
