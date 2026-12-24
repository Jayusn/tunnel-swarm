#!/usr/bin/env bash
# Build only the official ROS1 planner and its own messages, outside match_ws.
set -eo pipefail
repo=${SUPER_SOURCE:-$HOME/SUPER_official}
ws=${SUPER_ONLINE_WS:-$HOME/super_online_ws}
revision=2ad3419c127a617c6d7df6925e81a14175a9c096
git -C "$repo" cat-file -e "$revision^{commit}"
mkdir -p "$ws/src"
cd "$ws"
git -C "$repo" archive "$revision" mars_uav_sim/mars_quadrotor_msgs rog_map super_planner | tar -x -C src
unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/noetic/setup.bash
mkdir -p src/super_planner/log/replan_logs
catkin_make -j"${JOBS:-2}" -DPYTHON_EXECUTABLE=/usr/bin/python3
printf '%s\n' "$revision" > UPSTREAM_COMMIT
