#!/usr/bin/env bash
# Separate build of the unpatched official FSM, grid map and optimizer.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
bundle=${DIFF_OFFICIAL_BUNDLE:-$HOME/diff_official_bundle}
rev=5f8551203426b371c22de55e5961d04cf7639c60
if [[ ! -d "$bundle/upstream/.git" ]]; then
  git clone https://github.com/DifferentialRobotics/Diff-Planner.git "$bundle/upstream"
fi
git -C "$bundle/upstream" cat-file -e "$rev^{commit}" || git -C "$bundle/upstream" fetch origin "$rev"
mkdir -p "$bundle/online_ws"
cd "$bundle/online_ws"
rm -f UPSTREAM_COMMIT
git -C "$bundle/upstream" archive "$rev" src | tar -x
unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/noetic/setup.bash
catkin_make -DCATKIN_WHITELIST_PACKAGES="quadrotor_msgs;traj_utils;plan_env;path_searching;traj_opt;diff_planner" -DPYTHON_EXECUTABLE=/usr/bin/python3 -j2
python3 "$here/online_launch.py" "$PWD"
printf '%s\n' "$rev" > UPSTREAM_COMMIT
