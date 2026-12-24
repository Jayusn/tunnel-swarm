#!/usr/bin/env bash
# 一键启动实飞链路；解锁和OFFBOARD仍由遥控器操作。
set -e
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == "--help" ]]; then
  echo '用法：bash ~/match_ws/shfiles/start_rrt_flight_all.sh [rrt|rrt3d|rrt3d_ground|rrt3d_online|super|super_ground|super_online|diff|diff_ground|diff_online] [保存地图JSON路径]'
  echo 'super_ground 和 super_online 使用官方在线 SUPER，无地图文件，分别对应地面预览和实飞实验。'
  echo 'diff_ground 和 diff_online 使用官方在线 Diff，无地图文件，分别对应地面预览和实飞实验。'
  echo 'rrt3d_ground 只进行未解锁感知和地面重规划，无控制器和飞行指令。'
  echo 'rrt3d_online 实验入口，增加静止障碍检测、制动和重规划。两者均需要保存地图。'
  echo 'rrt3d 必须指定已保存的三维地图，仅静态规划。'
  echo '地面预览不启动 MPC。在线 SUPER 和 Diff 直接使用雷达，不调用 freeze_map。'
  echo '先在地面退出上一轮任务/建图/控制器；已有雷达、定位和MAVROS保留。'
  echo '保存地图或 FUEL 模式需另开终端调用 freeze_map。'
  echo '落地解除武装后Ctrl+C结束本脚本启动的节点；复用节点不停止。'
  exit 0
fi
planner="${1:-rrt}"
map_file="${2:-}"
online=false
ground=false
case "$planner" in
  diff_ground|super_ground) ground=true; online=true; planner="${planner%_ground}_online" ;;
  diff_online|super_online) online=true ;;
  rrt3d_ground) ground=true; online=true; planner=rrt3d ;;
  rrt3d_online) online=true; planner=rrt3d ;;
esac
if [[ -n "$map_file" ]]; then
  [[ -f "$map_file" ]] || { echo "地图不存在：$map_file" >&2; exit 1; }
  map_file="$(realpath -- "$map_file")"
fi
map_frame="UAV0/camera_init"
[[ -z "$map_file" ]] || map_frame="UAV0/saved_map"
if [[ "$planner" == rrt3d && -z "$map_file" ]]; then
  echo 'rrt3d 需要指定已保存的三维地图 JSON' >&2
  exit 2
fi
if [[ "$planner" == diff_online ]]; then
  [[ -z "$map_file" ]] || { echo '在线 Diff 不使用保存地图' >&2; exit 2; }
  ws="${DIFF_OFFICIAL_BUNDLE:-$HOME/diff_official_bundle}/online_ws"
  if [[ ! -x "$ws/devel/lib/diff_planner/diff_planner_node" || ! -s "$ws/native.launch" ||
        "$(cat "$ws/UPSTREAM_COMMIT" 2>/dev/null)" != 5f8551203426b371c22de55e5961d04cf7639c60 ]]; then
    echo '请先执行 bash ~/match_ws/src/rrt_minco_adapter/official_diff/build_online.sh' >&2
    exit 2
  fi
fi
if [[ "$planner" == super_online ]]; then
  [[ -z "$map_file" ]] || { echo '在线 SUPER 不使用保存地图' >&2; exit 2; }
  ws="${SUPER_ONLINE_WS:-$HOME/super_online_ws}"
  if [[ ! -x "$ws/devel/lib/super_planner/fsm_node" ||
        "$(cat "$ws/UPSTREAM_COMMIT" 2>/dev/null)" != 2ad3419c127a617c6d7df6925e81a14175a9c096 ]]; then
    echo '请先执行 bash ~/match_ws/src/rrt_minco_adapter/official_super/build_online.sh' >&2
    exit 2
  fi
fi
case "$planner" in rrt|rrt3d|super|super_online|diff|diff_online) ;; *) echo '用法：start_rrt_flight_all.sh [rrt|rrt3d|rrt3d_ground|rrt3d_online|super|super_ground|super_online|diff|diff_ground|diff_online] [保存地图JSON路径]' >&2; exit 2 ;; esac
if [[ "$planner" == diff && ! -x "$HOME/diff_official_bundle/adapter_ws/devel/lib/diff_planner/diff_static_planner" ]]; then
  echo '请先编译官方 Diff：bash ~/match_ws/src/rrt_minco_adapter/official_diff/build.sh' >&2
  exit 2
fi
if [[ "$planner" == super && ! -x "$HOME/rrt_super_bundle/adapter_ws/devel/lib/super_gazebo_adapter/super_static_planner_node" ]]; then
  echo '请先编译 SUPER：env -u CMAKE_PREFIX_PATH -u ROS_PACKAGE_PATH -u PYTHONPATH bash ~/rrt_super_bundle/scripts/build_super.sh' >&2
  exit 1
fi
source "${SCRIPT_DIR}/../devel/setup.bash"
source "${SCRIPT_DIR}/configure_dual_uav_ros_network.sh"
configure_dual_uav_ros_network uav0
children=()
cleanup() {
  # 重复 Ctrl+C 不应打断回收，尤其是 roslaunch 仍在等待节点退出时。
  trap '' INT TERM HUP
  trap - EXIT
  local pid i
  local -a pending=()
  for pid in "${children[@]}"; do
    kill -INT -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
  done
  # 后台命令可能继承忽略 SIGINT 的设置。只处理本轮创建的独立进程组。
  for ((i=0; i<60; i++)); do
    pending=()
    for pid in "${children[@]}"; do
      if kill -0 -- "-$pid" 2>/dev/null; then pending+=("$pid"); fi
    done
    if ((${#pending[@]} == 0)); then break; fi
    if ((i == 0)); then echo '[退出] 正在等待本轮节点关闭…' || true; fi
    if ((i == 30)); then
      for pid in "${pending[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    fi
    sleep .2
  done
  if ((${#pending[@]})); then
    echo "[退出] 仍有进程组未结束：${pending[*]}，请先检查，不要重复启动。" >&2
    return 1
  fi
  wait || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP
start() {
  echo "[启动] $*"
  setsid "$@" &
  children+=("$!")
}
wait_topic() {
  echo "[等待数据] $1"
  if ! timeout --foreground 60 rostopic echo -n 1 "$1" >/dev/null; then
    echo "等待话题超时：$1；未继续启动后续节点。" >&2
    exit 1
  fi
}
nodes="$(timeout 5 rosnode list 2>/dev/null || true)"
has_node() { [[ $'\n'"${nodes}"$'\n' == *$'\n'"$1"$'\n'* ]]; }
# 避免旧地图、旧任务或旧控制器被同名新节点替换。
for node in /super_online_native /super_online_bridge /diff_online_native /diff_online_bridge /rrt_saved_map /rrt_fuel_map /rrt_cloud_scene /rrt_minco_adapter /rrt_point_to_point_mission /simple_controller /mpc_controller_node /UAV0/landing_setpoint_arbiter /rrt_grid_rviz; do
  if has_node "$node"; then
    echo "请先在地面退出旧入口（仍有${node}），再启动本脚本。" >&2
    exit 1
  fi
done
if [[ -z "$nodes" ]]; then
  start roscore
  for attempt in {1..30}; do
    if nodes="$(timeout 2 rosnode list 2>/dev/null)"; then break; fi
    sleep 1
  done
  [[ -n "$nodes" ]] || { echo 'ROS master启动失败'; exit 1; }
fi
if ! has_node /UAV0/mavros && ! [[ "$planner" == super_online && "$ground" == true ]]; then
  if "$ground"; then
    start roslaunch cxr_ego_ctrl mavros_uav.launch vehicle_ns:=UAV0
  else
    start bash "${SCRIPT_DIR}/run.sh"
  fi
fi
if ! has_node /UAV0/livox_lidar_publisher2; then
  start roslaunch livox_ros_driver2 msg_MID360.launch vehicle_ns:=UAV0 msg_frame_id:=UAV0/livox_frame publish_freq:=10.0
fi
wait_topic /UAV0/livox/lidar
wait_topic /UAV0/livox/imu
if ! has_node /UAV0/laserMapping; then
  start roslaunch fast_lio mapping_mid360.launch vehicle_ns:=UAV0 odom_topic:=/UAV0/fast_lio/Odometry high_freq_odom_topic:=/UAV0/fast_lio/Odom_high_freq rviz:=false
fi
wait_topic /UAV0/fast_lio/Odom_high_freq
wait_topic /UAV0/fast_lio/cloud_registered
if "$ground"; then
  [[ "$planner" == super_online ]] || wait_topic /UAV0/mavros/state
  if [[ "$planner" == diff_online || "$planner" == super_online ]]; then
    start roslaunch rrt_minco_adapter point_to_point_mission.launch planner:="$planner" online_static:=true preview_only:=true
    start roslaunch rrt_minco_adapter live_voxels.launch
    echo "${planner%_online}_ground 地面预览，无控制输出。等待感知就绪后调用 /UAV0/rrt/preview，不用冻结地图。"
    wait
    exit 0
  fi
  start roslaunch rrt_minco_adapter point_to_point_mission.launch planner:=rrt3d map_file:="$map_file" online_static:=true preview_only:=true
  start roslaunch rrt_minco_adapter live_voxels.launch saved_map:=true
  echo '仅地面预览，保持未解锁。先调用 /UAV0/rrt/freeze_map，配准后等待点云，再调用 /UAV0/rrt/preview。'
  wait
  exit 0
fi
if ! has_node /UAV0_fastlio_laser_transfer; then
  start python3 "${SCRIPT_DIR}/../src/cxr_ego_ctrl/src/laser_mid360.py" iris 0 fastlio off _odom_topic:=/UAV0/fast_lio/Odom_high_freq
fi
python3 "${SCRIPT_DIR}/wait_rrt_localization.py"
wait_topic /UAV0/livox/imu_mps2
wait_topic /UAV0/mavros/esc_status
wait_topic /UAV0/mavros/rc/in
start roslaunch rrt_minco_adapter autotrans_controller.launch
start rosrun rrt_minco_adapter start_flight.sh planner:="$planner" map_file:="$map_file" online_static:="$online"
if [[ "$planner" == diff_online || "$planner" == super_online ]]; then
  start roslaunch rrt_minco_adapter live_voxels.launch
  echo "$planner 无先验地图实验，目标相对本次 FAST-LIO 原点 (4,4,0.5)。不调用 freeze_map。"
  echo "检查 /UAV0/${planner%_online}/ready 和 /UAV0/rrt/replan_status。未知空间未保证畅通。"
  wait
  exit 0
fi
if [[ "$planner" == rrt3d ]]; then
  start roslaunch rrt_minco_adapter live_voxels.launch saved_map:=true
  if "$online"; then
    echo '实验模式，仅处理新增静止障碍。监控 /UAV0/rrt/replan_status，无法保证避让突然近距离出现的障碍。'
  else
    echo '配准后显示实时栅格，勾选 Static planning map 对照静态地图。实时层不参与避障。'
    echo '三维静态模式，仅避让地图记录的体素。请核对实时配准、净空与实际起飞高度。'
  fi
else
  start roslaunch rrt_minco_adapter grid_map_view.launch start_mapper:=false frame_id:="$map_frame"
fi
cat <<'HELP'
链路已启动，请保持终端运行并检查各节点输出。
未指定地图：本轮重新扫描；指定地图：回原起点附近、原朝向，保持未解锁。
另开已加载ROS环境的终端执行（新地图冻结 / 旧地图匹配对齐）：
  rosservice call /UAV0/rrt/freeze_map "{}"
确认地图、定位、控制输出正常后，CH8低位、CH10低位，遥控解锁并切入OFFBOARD。
到0.5m后CH8拨高位进入轨迹模式，满足起点条件后立即开始规划。CH10低→高触发MPC降落。
流程：上升至0.5m（起点XY距离≤0.5m，无高度/速度门槛或等待） → 规划飞往(4,4,0.5) → 到点立即 → MPC慢降(参考0.2m/s) → PX4收尾。
录包另开终端：bash ~/match_ws/shfiles/record_rrt_flight.sh
落地解除武装后Ctrl+C退出；空中异常请遥控接管，不要关闭本终端。
HELP
# 保持终端运行，由操作者在落地后结束本轮链路。
wait
