#!/usr/bin/env python3
"""Short-lived lidar returns for RViz only. Never publish a planning map."""
from collections import deque
import json
import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header, String


class LiveVoxels:
    def __init__(self):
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
