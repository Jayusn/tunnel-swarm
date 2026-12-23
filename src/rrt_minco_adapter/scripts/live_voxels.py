#!/usr/bin/env python3
"""Short-lived lidar returns for RViz only. Never publish a planning map."""
from collections import deque
import json
import re
from threading import Lock
import numpy as np
import rospy
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header, String


class RouteDisplay:
    """Use the planner's READY id, not the number of ROS messages or retries."""
    colors = ((1., .08, .08), (1., .72, 0.), (.08, .08, .08))

    def __init__(self):
        self.lock = Lock()
        self.route = None
        self.number = 1
        self.phase = ''
        self.pub = rospy.Publisher('/UAV0/rrt/route_markers', MarkerArray, queue_size=1, latch=True)
        rospy.Subscriber('/UAV0/rrt/path', Path, self.path, queue_size=1)
        rospy.Subscriber('/UAV0/rrt/replan_status', String, self.status, queue_size=10)

    def path(self, msg):
        with self.lock:
            self.route = msg
            self.draw()

    def status(self, msg):
        with self.lock:
            match = re.match(r'READY trajectory=(\d+)', msg.data)
            if match:
                self.number = int(match.group(1))
                self.phase = ''
            else:
                self.phase = msg.data.partition(':')[0]
            self.draw()

    def draw(self):
        if self.route is None:
            return
        line, dot, label = markers = [Marker(header=self.route.header, ns='rrt_route',
                                            id=i, type=kind)
                                      for i, kind in enumerate((Marker.LINE_STRIP, Marker.SPHERE,
                                                                Marker.TEXT_VIEW_FACING))]
        for m in markers:
            m.pose.orientation.w = 1.
            m.color.r, m.color.g, m.color.b = self.colors[(self.number-1) % len(self.colors)]
            m.color.a = 1.
        if not self.route.poses:
            for m in markers:
                m.action = Marker.DELETE
        else:
            line.points = [pose.pose.position for pose in self.route.poses]
            line.scale.x = .085
            dot.scale.x = dot.scale.y = dot.scale.z = .18
            dot.pose.position = line.points[0]
            if self.number == 1:
                dot.action = Marker.DELETE
            label.pose.position.x = line.points[0].x
            label.pose.position.y = line.points[0].y
            label.pose.position.z = line.points[0].z + .65
            label.scale.z = .22
            label.color.r = label.color.g = label.color.b = .06
            label.text = 'PLAN 1' if self.number == 1 else 'REPLAN %d' % (self.number-1)
            if self.phase:
                label.text = self.phase
                line.color.a = .25
                dot.action = Marker.DELETE
        self.pub.publish(MarkerArray(markers=markers))


class LiveVoxels:
    def __init__(self):
        self.route_display = RouteDisplay()
        self.frames = deque(maxlen=30)
        self.transform = None
        self.frame = 'UAV0/camera_init'
        self.snapshots = deque(maxlen=7)
        self.history = rospy.Publisher('/UAV0/rrt/recent_voxels', PointCloud2, queue_size=1)
        self.pub = rospy.Publisher('/UAV0/rrt/live_voxels', PointCloud2, queue_size=1)
        if rospy.get_param('~saved_map', False):
            self.frame = 'UAV0/saved_map'
            rospy.Subscriber('/UAV0/rrt/map_alignment', String, self.align, queue_size=1)
            rospy.loginfo('实时栅格等待地图配准，成功后自动显示。')
        rospy.Subscriber('/UAV0/fast_lio/cloud_registered', PointCloud2, self.cloud,
                         queue_size=1, buff_size=4194304)

    def align(self, msg):
        data = json.loads(msg.data)
        c, s = np.cos(data['yaw_rad']), np.sin(data['yaw_rad'])
        self.transform = (np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]),
                          np.asarray(data['translation']))

    def cloud(self, msg):
        transform = self.transform
        if self.frame == 'UAV0/saved_map' and transform is None:
            return
        if msg.header.frame_id != 'UAV0/camera_init':
            rospy.logwarn_throttle(5., '实时栅格收到不匹配的点云坐标系')
            return
        fields = {f.name: f.offset for f in msg.fields if f.datatype == PointField.FLOAT32}
        dtype = '>f4' if msg.is_bigendian else '<f4'
        xyz = np.column_stack([
            np.ndarray((msg.height, msg.width), dtype, msg.data, fields[k],
                       strides=(msg.row_step, msg.point_step)).ravel() for k in 'xyz'
        ]) if msg.width else np.empty((0, 3))
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        if transform is not None:
            xyz = xyz @ transform[0].T + transform[1]
        t = msg.header.stamp.to_sec()
        if self.frames and (t < self.frames[-1][0] or self.frames[-1][1] is not transform):
            self.frames.clear()
            self.snapshots.clear()
        while self.frames and t - self.frames[0][0] >= .6:
            self.frames.popleft()
        # Pack signed 10 cm indices for fast deduplication across recent scans.
        cells = np.floor(xyz * 10).astype('<i4')
        self.frames.append((t, transform, cells.view('V12').ravel()))
        keys = np.unique(np.concatenate([f[2] for f in self.frames]))
        centers = ((keys.view('<i4').reshape(-1, 3) + .5) * .1).astype('<f4')
        # 青 → 蓝 → 紫，颜色固定在同一高度，不随视野闪烁。
        h = np.clip(centers[:, 2] / 1.5, 0., 1.) * 2
        red = (255 * np.maximum(h - 1, 0)).astype('<u4')
        green = (255 * np.maximum(1 - h, 0)).astype('<u4')
        points = np.empty((len(centers), 4), dtype='<f4')
        points[:, :3] = centers
        points[:, 3] = ((red << 16) | (green << 8) | 255).view('<f4')
        cloud = PointCloud2(
            header=Header(stamp=msg.header.stamp, frame_id=self.frame), height=1,
            width=len(centers), fields=[PointField(k, i*4, PointField.FLOAT32, 1)
                                        for i, k in enumerate(('x', 'y', 'z', 'rgb'))],
            point_step=16, row_step=points.nbytes, data=points.tobytes(), is_dense=True)
        self.pub.publish(cloud)
        # 每半秒合并最近 3 秒的快照，灰色背景排除当前已显示的体素。
        if not self.snapshots or t - self.snapshots[-1][0] >= .5:
            while self.snapshots and t - self.snapshots[0][0] > 3.:
                self.snapshots.popleft()
            if self.history.get_num_connections():
                old = np.unique(np.concatenate([f[1] for f in self.snapshots])) if self.snapshots else keys[:0]
                missing = np.setdiff1d(old, keys, assume_unique=True)
                past = ((missing.view('<i4').reshape(-1, 3) + .5) * .1).astype('<f4')
                self.history.publish(PointCloud2(
                    header=cloud.header, height=1, width=len(past), fields=cloud.fields[:3],
                    point_step=12, row_step=past.nbytes, data=past.tobytes(), is_dense=True))
            self.snapshots.append((t, keys))


if __name__ == '__main__':
    rospy.init_node('rrt_live_voxels')
    LiveVoxels()
    rospy.spin()
