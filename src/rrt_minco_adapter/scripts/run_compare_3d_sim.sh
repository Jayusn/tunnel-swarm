#!/usr/bin/env bash
set -e
source "$(dirname "$0")/../../../devel/setup.bash"
unset ROS_HOSTNAME
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:14329
if rosnode list >/dev/null 2>&1; then
    echo "仿真端口 14329 已使用，请先关闭上一次仿真。" >&2
    exit 1
fi
# SUPER reads a YAML file directly. Keep its flight configuration untouched.
export SUPER_SIM_CONFIG
SUPER_SIM_CONFIG=$(mktemp --suffix=.yaml)
trap 'rm -f -- "$SUPER_SIM_CONFIG"' EXIT
python3 - "$(dirname "$0")/../config/super_online.yaml" "$SUPER_SIM_CONFIG" <<'PYTHON'
import sys
import yaml

with open(sys.argv[1]) as src:
    cfg = yaml.safe_load(src)
cfg['traj_opt']['boundary'].update(max_vel=0.5, max_acc=0.8)
# At 0.1 m resolution ROG subtracts 3 cells plus half a cell on load,
# then 4 cells in InfMap. Last allowed voxel centre below 1.5 m is 1.45.
cfg['rog_map']['virtual_ceil_height'] = 2.35
with open(sys.argv[2], 'w') as dst:
    yaml.safe_dump(cfg, dst)
PYTHON
roslaunch -p 14329 rrt_minco_adapter compare_3d_sim.launch "$@"
