#!/usr/bin/env bash
# 不带参数记录 RRT，传入 super_online 额外记录 SUPER 原始轨迹和 ROG 占据图；不启动飞行节点或发送控制指令。
set -e
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/../devel/setup.bash"
source "${SCRIPT_DIR}/configure_dual_uav_ros_network.sh"
configure_dual_uav_ros_network uav0
prefix=rrt_flight
extra=()
if [[ "${1:-}" == super_online ]]; then
  prefix=super_online
  extra=(/UAV0/super/ready /UAV0/super/goal /UAV0/super/trajectory /UAV0/super/occupancy)
fi
mkdir -p "${HOME}/flight_bags"
cd "${HOME}/flight_bags"
df -h .
printf '录包目录：%s\n每约1GB分包；落地解除武装后按Ctrl+C停止并保存。\n' "$PWD"
exec rosbag record --split --size=1024 \
  -o "$prefix" "${extra[@]}" \
  /UAV0/fast_lio/cloud_registered \
  /UAV0/fast_lio/Odometry \
  /UAV0/fast_lio/Odom_high_freq \
  /UAV0/rrt/scene \
  /UAV0/rrt/mission_goal \
  /UAV0/rrt/mission_status \
  /UAV0/rrt/replan_status \
  /UAV0/rrt/polynomial \
  /UAV0/rrt/path \
  /UAV0/planning/pos_cmd \
  /UAV0/control/position_setpoint \
  /UAV0/mavros/setpoint_raw/attitude \
  /UAV0/mission/rc_land_active \
  /UAV0/livox/imu_mps2 \
  /UAV0/mavros/esc_status \
  /mpc_controller_node/mpc/reference_trajectory \
  /UAV0/landing/control_owner \
  /UAV0/mavros/setpoint_raw/local \
  /UAV0/mavros/state \
  /UAV0/mavros/extended_state \
  /UAV0/mavros/local_position/odom \
  /UAV0/mavros/vision_pose/pose \
  /UAV0/mavros/rc/in \
  /UAV0/mavros/battery \
  /tf /tf_static /rosout_agg
