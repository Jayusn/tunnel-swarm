#!/usr/bin/env python3
"""Static map, independent velocity- and acceleration-limited followers. No flight bridge or controller."""
import csv
import json
import os
from pathlib import Path
from queue import SimpleQueue

import numpy as np
import rospy
from geometry_msgs.msg import Point, PoseStamped, Vector3
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs.point_cloud2 import create_cloud
from std_msgs.msg import Header
from traj_utils.msg import PolyTraj
from visualization_msgs.msg import Marker, MarkerArray

from online_rrt_sim import draw_map, line, marker
from preview_3d import VoxelScene, plan_trajectory
from diff_online import Curve, FRAME
from super_online import polynomial_type, position_segment

START = np.array([0., 0., .5])
GOAL = np.array([4., 4., .5])
MAX_SPEED, MAX_ACCEL = .5, .8
COLORS = {'rrt': (.92, .03, .04), 'diff': (1., .55, .01), 'super': (.02, .7, .12)}


def bounded(vector, limit):
    return vector * (limit / max(limit, np.linalg.norm(vector)))


class Track:
    def __init__(self, name):
        self.name = name
        self.p, self.v = START, np.zeros(3)
        self.rows = []
        self.length = 0.
        self.max_step = 0.
        self.conflict = None
        self.status = ''
        self.count = self.flagged = 0
        self.active = self.pending = None
        self.inbox = SimpleQueue()
        if name == 'rrt':
            return
        ns = '/UAV0/'+name+'/'
        self.goal = rospy.Publisher(ns+'goal', PoseStamped, queue_size=1)
        self.odom = rospy.Publisher(ns+'odom', Odometry, queue_size=1)
        msg = PolyTraj if name == 'diff' else polynomial_type()
        self.sub = rospy.Subscriber(ns+'trajectory', msg, self.inbox.put, queue_size=30)

    def step(self, now, elapsed, scene):
        if self.status:
            return
        old, prev_v = self.p, self.v
        dt = elapsed - self.rows[-1][0] if self.rows else 0.
        ref, velocity = old, np.zeros(3)
        if self.name == 'rrt':
            if self.active is not None:
                ref, velocity = map(np.asarray, self.active.sample(elapsed))
        else:
            while not self.inbox.empty():
                msg = self.inbox.get()
                if self.name == 'super':
                    msg = position_segment(msg)
                    if msg is None:
                        continue
                self.pending = Curve(msg, preview=True, degree=7 if self.name == 'super' else 5)
                self.count += 1
                if self.pending.violation:
                    if not self.flagged:
                        rospy.logwarn('%s preview only: %s', self.name, self.pending.violation)
                    self.flagged += 1
            if self.pending and self.pending.start <= now:
                self.active, self.pending = self.pending, None
            if self.active:
                t = (now-self.active.start).to_sec()
                ref, velocity = self.active.sample(t), self.active.sample(t, 1)
        # Same kinematic follower for all three planners. Use velocity feedforward
        # and correct tracking error without teleporting to a new polynomial.
        accel = 0.
        if dt > 0:
            error = ref - (old + .5 * (prev_v + velocity) * dt)
            target = bounded(velocity + 4. * error, MAX_SPEED)
            dv = bounded(target - prev_v, MAX_ACCEL * dt)
            next_p = old + (prev_v + .5 * dv) * dt
            if not scene.free(old, next_p):
                self.conflict = next_p
                self.status = 'clearance/bounds failed'
                rospy.logwarn('%s clearance/bounds at %.2fs %s', self.name, elapsed, next_p)
                return
            self.p, self.v = next_p, prev_v + dv
            accel = np.linalg.norm(dv) / dt
        step = np.linalg.norm(self.p-old)
        self.length += step
        self.max_step = max(self.max_step, step)
        speed = np.linalg.norm(self.v)
        self.rows.append((elapsed, *self.p, speed, accel))
        if np.linalg.norm(self.p-GOAL) <= .10 and speed < .03 and self.active:
            self.status = 'arrived'
        elif elapsed >= 65 and self.rows and self.length < .001:
            self.status = 'no motion' if self.count else 'no plan'
        elif elapsed >= 65:
            self.status = 'stopped' if speed < .03 else 'timeout'

    def markers(self, i):
        color = COLORS[self.name]
        yield line(i, [row[1:4] for row in self.rows], .045, color)
        yield marker(i+1, Marker.SPHERE, self.p, (.18, .18, .12), (*color, 1.))
        if self.conflict is not None:
            yield marker(i+2, Marker.CUBE, self.conflict, (.16,)*3, (0., 0., 0., 1.))
        label = marker(i+3, Marker.TEXT_VIEW_FACING, (-.6, 3., 2.-i*.025),
                       (0., 0., .17), (*color, 1.))
        label.text = f'{self.name.upper()}  {self.length:.2f}m  {self.status}'
        if self.conflict is not None:
            label.text += ' CHECK'
        if self.flagged:
            label.text += ' LIMIT'
        yield label


def main():
    if os.environ.get('ROS_MASTER_URI', '').rstrip('/') != 'http://127.0.0.1:14329':
        raise RuntimeError('Use run_compare_3d_sim.sh')
    rospy.init_node('rrt_online_sim')
    data = json.loads(Path(rospy.get_param('~map_file')).expanduser().read_text())
    scene = VoxelScene(data, z_max=1.5)
    world = rospy.Publisher('~map', Marker, queue_size=1, latch=True)
    display = rospy.Publisher('~display', MarkerArray, queue_size=1, latch=True)
    world.publish(draw_map(data))
    cloud_pub = rospy.Publisher('/UAV0/fast_lio/cloud_registered', PointCloud2, queue_size=1)
    grid_odom = rospy.Publisher('/UAV0/fast_lio/Odom_high_freq', Odometry, queue_size=1)
    fields = [PointField(k, i*4, PointField.FLOAT32, 1)
              for i, k in enumerate(('x', 'y', 'z', 'intensity'))]
    cloud = create_cloud(Header(frame_id=FRAME), fields,
                         np.c_[scene.points, np.full(len(scene.points), 100.)])
    tracks = [Track(name) for name in COLORS]
    rrt, diff = tracks[:2]
    try:
        rrt.active = plan_trajectory(data, scene=scene, start=START, goal=GOAL, max_speed=MAX_SPEED)
        rrt.count = 1
    except (ValueError, RuntimeError) as exc:
        rospy.logerr('RRT: %s', exc)
        rrt.status = 'no plan'

    rate = rospy.Rate(50)
    boot = rospy.Time.now()
    ready = start = None
    tick = 0
    while not rospy.is_shutdown():
        now = rospy.Time.now()
        header = Header(stamp=now, frame_id=FRAME)
        if start is None:
            if (now-boot).to_sec() > 20:
                raise RuntimeError('Planner topics not ready')
            if cloud_pub.get_num_connections() >= 2 and all(
                    p.get_num_connections() for track in tracks[1:]
                    for p in (track.odom, track.goal, track.sub)):
                ready = ready or now
                if (now-ready).to_sec() >= 2:
                    start = now
                    goal = PoseStamped(header=header)
                    goal.pose.position = Point(*GOAL)
                    goal.pose.orientation.w = 1.
                    for track in tracks[1:]:
                        track.goal.publish(goal)
                    rospy.loginfo('3D comparison started')
        if start:
            for track in tracks:
                track.step(now, (now-start).to_sec(), scene)
        for track in tracks[1:]:
            odom = Odometry(header=header)
            odom.pose.pose.position = Point(*track.p)
            odom.pose.pose.orientation.w = 1.
            odom.twist.twist.linear = Vector3(*track.v)
            track.odom.publish(odom)
            if track is diff:
                grid_odom.publish(odom)
        if tick % 10 == 0:
            cloud.header = header
            cloud_pub.publish(cloud)
        done = all(t.status for t in tracks)
        if tick % 5 == 0 or done:
            display.publish(MarkerArray([m for i, t in enumerate(tracks) for m in t.markers(i*10)]))
        if done:
            break
        tick += 1
        rate.sleep()
    else:
        return
    out = Path.home()/'.ros'/'compare_3d'/str(start.to_nsec())
    out.mkdir(parents=True)
    for track in tracks:
        with (out/(track.name+'.csv')).open('w') as f:
            writer = csv.writer(f)
            writer.writerow(['time_s', 'x_m', 'y_m', 'z_m', 'speed_mps', 'accel_mps2'])
            writer.writerows(track.rows)
        rospy.loginfo('%s %s %.2fm %.2fs max_step=%.3fm plans=%d flagged=%d clearance=%s',
                      track.name, track.status, track.length, track.rows[-1][0] if track.rows else 0.,
                      track.max_step, track.count, track.flagged, 'CHECK' if track.conflict is not None else 'OK')
    rospy.loginfo('CSV %s', out)
    if rospy.get_param('~rviz'):
        rospy.spin()


if __name__ == '__main__':
    main()
