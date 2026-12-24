"""Read only the native polynomial message, never import SUPER's PositionCommand."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from types import SimpleNamespace
import os

import rospy
from sensor_msgs.msg import PointCloud2


def polynomial_type():
    ws = Path(os.environ.get('SUPER_ONLINE_WS', Path.home()/'super_online_ws'))
    path = ws/'devel/lib/python3/dist-packages/quadrotor_msgs/msg/_PolynomialTrajectory.py'
    spec = spec_from_file_location('super_native_polynomial', path)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.PolynomialTrajectory


def position_segment(msg):
    if not msg.type & msg.POSITION_TRAJ:
        return None  # SUPER also sends heartbeats on this topic.
    if msg.order_pos != 7 or msg.piece_num_pos != len(msg.time_pos):
        raise ValueError('Invalid native SUPER polynomial')
    return SimpleNamespace(start_time=msg.start_WT_pos, traj_id=msg.trajectory_id,
                           order=msg.order_pos, duration=msg.time_pos,
                           coef_x=msg.coef_pos_x, coef_y=msg.coef_pos_y, coef_z=msg.coef_pos_z)


def show_occupancy(frame):
    # ROG hardcodes "world" for visualization. Its inputs here are both in camera_init.
    pub = rospy.Publisher('/UAV0/super/occupancy', PointCloud2, queue_size=1)

    def relay(msg):
        msg.header.frame_id = frame
        pub.publish(msg)

    return rospy.Subscriber('/UAV0/super/native_occ', PointCloud2, relay,
                            queue_size=1, buff_size=2**24)
