#!/usr/bin/env bash
set -e
ws=${DIFF_OFFICIAL_BUNDLE:-$HOME/diff_official_bundle}/online_ws
[[ $(cat "$ws/UPSTREAM_COMMIT") == 5f8551203426b371c22de55e5961d04cf7639c60 ]] || exit 2
unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH
source "$ws/devel/setup.bash"
exec "$ws/devel/lib/diff_planner/diff_planner_node" "$@"
