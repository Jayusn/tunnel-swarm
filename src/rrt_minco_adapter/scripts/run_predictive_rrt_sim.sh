#!/usr/bin/env bash
set -e
here=$(cd "$(dirname "$0")" && pwd)
source "$here/../../../devel/setup.bash"
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:14330 OPENBLAS_NUM_THREADS=1
case_name=${1:-crossing}
if (( $# )); then shift; fi
if [[ $case_name == batch ]]; then
    exec python3 "$here/predictive_sim.py" batch "$@"
fi
if rosnode list >/dev/null 2>&1; then
    echo '仿真端口 14330 已使用，请先关闭上一次仿真。' >&2
    exit 1
fi
exec roslaunch -p 14330 rrt_minco_adapter predictive_sim.launch scenario:="$case_name" "$@"
