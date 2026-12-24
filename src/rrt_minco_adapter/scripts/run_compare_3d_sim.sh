#!/usr/bin/env bash
set -e
source "$(dirname "$0")/../../../devel/setup.bash"
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:14329
if rosnode list >/dev/null 2>&1; then
    echo "仿真端口 14329 已使用，请先关闭上一次仿真。" >&2
    exit 1
fi
exec roslaunch -p 14329 rrt_minco_adapter compare_3d_sim.launch "$@"
