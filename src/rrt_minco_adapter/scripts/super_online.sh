#!/usr/bin/env bash
# Only the child process may load SUPER's incompatible quadrotor_msgs.
set -e
ws=${SUPER_ONLINE_WS:-$HOME/super_online_ws}
[[ $(cat "$ws/UPSTREAM_COMMIT") == 2ad3419c127a617c6d7df6925e81a14175a9c096 ]] || exit 2
unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH
source "$ws/devel/setup.bash"
exec "$ws/devel/lib/super_planner/fsm_node" "$@"
