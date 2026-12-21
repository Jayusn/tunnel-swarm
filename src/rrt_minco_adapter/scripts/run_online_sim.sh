#!/usr/bin/env bash
set -e
source "$(dirname "$0")/../../../devel/setup.bash"
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:14328
exec roslaunch -p 14328 rrt_minco_adapter online_rrt_sim.launch "$@"
