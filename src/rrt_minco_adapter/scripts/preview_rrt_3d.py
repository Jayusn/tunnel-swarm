#!/usr/bin/env python3
"""Display only. No controller, mission or vehicle publishers."""
import colorsys
import json
from pathlib import Path
import sys

import rospy
import rospkg
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path as Route
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker

sys.path.insert(0, str(Path(rospkg.RosPack().get_path('rrt_minco_adapter'))/'rrt_core'))
from preview_3d import solve


def main():
    rospy.init_node('rrt_3d_preview')
    data = json.loads(Path(rospy.get_param('~map_file')).expanduser().read_text())
    scene = data['scene']
    if scene['frame_id'] != 'UAV0/camera_init':
        raise ValueError('Expected UAV0/camera_init')
    cloud = rospy.Publisher('~voxels', Marker, queue_size=1, latch=True)
    path = rospy.Publisher('~path', Route, queue_size=1, latch=True)
    marker = Marker(type=Marker.CUBE_LIST)
    marker.header.frame_id = scene['frame_id']
    marker.pose.orientation.w = marker.color.a = 1.
    marker.scale.x = marker.scale.y = marker.scale.z = scene['resolution']
    for x, y, z in data['voxels']:
        marker.points.append(Point(x, y, z))
        marker.colors.append(ColorRGBA(*colorsys.hsv_to_rgb(.5+min(1., max(0., z/1.5))/3, 1., 1.), 1.))
    cloud.publish(marker)
    rospy.logwarn('仅地面预览：只检查已记录障碍，未扫描空间可能有障碍。')
    try:
        samples, duration = solve(data, rospy.get_param('~z_max'), rospy.get_param('~seed'))
    except (ValueError, RuntimeError) as error:
        rospy.logerr('三维规划失败，保留地图显示：%s', error)
    else:
        route = Route(header=marker.header)
        for xyz in samples:
            pose = PoseStamped(header=route.header)
            pose.pose.position = Point(*xyz)
            pose.pose.orientation.w = 1.
            route.poses.append(pose)
        path.publish(route)
        rospy.loginfo('三维预览成功，采样高度 %.3f 至 %.3f m，参考时长 %.2f s',
                      samples[:, 2].min(), samples[:, 2].max(), duration)
    rospy.spin()


if __name__ == '__main__':
    main()
