#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
bundle=${DIFF_OFFICIAL_BUNDLE:-$HOME/diff_official_bundle}
revision=5f8551203426b371c22de55e5961d04cf7639c60
mkdir -p "$bundle"
# Keep official checkout unchanged. Adapt only a separate, reproducible build tree.
if [[ ! -d "$bundle/upstream/.git" ]]; then
  git clone https://github.com/DifferentialRobotics/Diff-Planner.git "$bundle/upstream"
fi
git -C "$bundle/upstream" cat-file -e "$revision^{commit}" || git -C "$bundle/upstream" fetch origin "$revision"
mkdir -p "$bundle/adapter_ws/src"
git -C "$bundle/upstream" archive "$revision" src | tar -x -C "$bundle/adapter_ws"
python3 "$here/prepare.py" "$bundle/adapter_ws"
printf '%s\n' "$revision" > "$bundle/adapter_ws/UPSTREAM_COMMIT"
exec env -u CMAKE_PREFIX_PATH -u ROS_PACKAGE_PATH -u PYTHONPATH -u LD_LIBRARY_PATH bash -c '
source /opt/ros/noetic/setup.bash
cd "$1"
catkin_make -DCATKIN_WHITELIST_PACKAGES="quadrotor_msgs;traj_utils;plan_env;path_searching;traj_opt;diff_planner" -DPYTHON_EXECUTABLE=/usr/bin/python3 -j2
' diff-build "$bundle/adapter_ws"
