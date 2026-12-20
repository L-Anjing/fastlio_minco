#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
FASTLIO_SETUP="$ROOT_DIR/install/setup.bash"

# 回放 rosbag 时设 USE_SIM_TIME=1，并用 ros2 bag play <bag> --clock
if [ "${USE_SIM_TIME:-0}" -eq 1 ]; then SIM_TIME=true; else SIM_TIME=false; fi

# 默认只在本机通信：避免同网段其他机器的 ROS 节点串进来
# （ROS_DOMAIN_ID 未设置时默认是 0，别人 domain 0 的节点会出现在你的话题里）。
ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"

for required in "$ROS_SETUP" "$FASTLIO_SETUP"; do
  if [[ ! -f "$required" ]]; then
    echo "missing required file: $required" >&2
    exit 1
  fi
done

# 新开独立窗口，避免复用已失效的 GNOME 终端会话。
launch_in_terminal() {
  local title="$1" window_info
  shift
  echo "[$title] launching..."
  if ! window_info=$(env -u GNOME_TERMINAL_SCREEN -u GNOME_TERMINAL_SERVICE \
    gnome-terminal --window --print-environment --title="$title" -- bash -c '
      title=$1
      ros_setup=$2
      workspace_setup=$3
      root=$4
      export SIM_TIME="$5" ROS_LOCALHOST_ONLY="$6" FASTLIO_NAV2_ROOT="$root"
      shift 6
      echo "===== $title ====="
      source "$ros_setup" && source "$workspace_setup" && cd "$root" && "$@"
      status=$?
      printf "\n[%s] 进程已退出（状态码 %s），按回车键关闭窗口...\n" "$title" "$status"
      read -r
      exit "$status"
    ' bash "$title" "$ROS_SETUP" "$FASTLIO_SETUP" "$ROOT_DIR" \
      "$SIM_TIME" "$ROS_LOCALHOST_ONLY" "$@") ||
    [[ "$window_info" != *GNOME_TERMINAL_SCREEN=/* ]]; then
    echo "[$title] 创建终端窗口失败，已停止启动后续节点。" >&2
    return 1
  fi
  sleep 1
}

NAV2_PARAMS="$ROOT_DIR/src/navigation/params/nav2_params.yaml"
if [[ ! -f "$NAV2_PARAMS" ]]; then
  echo "missing required file: $NAV2_PARAMS" >&2
  exit 1
fi

# 先验 PCD：建图时按编译进二进制的 ROOT_DIR 存到 src/fast_lio/PCD/scans.pcd，而 colcon
# 只在 build 时把它拷进 install，两边很容易对不上（install 里是空的 → icp_relocalizer 抛
# "读不了 PCD 文件" 直接退出 → map->odom 从未发布 → Nav2 一直等 map）。这里直接指到
# 源目录并提前检查，避免又出现"窗口一闪而过、nav2 一直转圈"。
MAP_PCD="${MAP_PCD:-$ROOT_DIR/src/fast_lio/PCD/scans.pcd}"
if [[ ! -f "$MAP_PCD" ]]; then
  echo "missing prior map: $MAP_PCD" >&2
  echo "先生成先验图（建图结束 Ctrl+C 会存 scans.pcd），或用 MAP_PCD=/path/to/scans.pcd 指定。" >&2
  exit 1
fi

if [[ "${1:-}" == "--static" ]]; then
  shift
  # Keep simulated map -> base_link and goal topics separate from live navigation.
  export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${STATIC_ROS_DOMAIN_ID:-187}"
  set +u
  source "$ROS_SETUP"
  source "$FASTLIO_SETUP"
  echo "离线 Nav2 规划，ROS_DOMAIN_ID=$ROS_DOMAIN_ID，不启动雷达或实车定位。"
  exec ros2 launch navigation static_terrain.launch.py "map_pcd:=$MAP_PCD" "$@"
elif (( $# )); then
  echo "用法: bash launch_nav_chain.sh [--static [launch 参数...]]" >&2
  exit 2
fi

if ! command -v gnome-terminal >/dev/null 2>&1; then
  echo "gnome-terminal is not installed" >&2
  exit 1
fi

echo "Starting step-by-step chain in gnome-terminal windows..."

launch_in_terminal "01_mid_360_driver2" \
  ros2 launch livox_ros_driver2 msg_MID360_launch.py

launch_in_terminal "02_fast_lio(reloc)" \
  ros2 launch fast_lio reloc_mid360.launch.py "map_pcd:=$MAP_PCD" use_rviz:=false

launch_in_terminal "03_ground_segmentation" \
  ros2 launch linefit_ground_segmentation_ros segmentation.launch.py

launch_in_terminal "04_nav2" \
  ros2 launch navigation bringup_navigation.py use_sim_time:=$SIM_TIME "params_file:=$NAV2_PARAMS" nav_rviz:=true

echo "终端窗口均已创建，请在各窗口查看 ROS 节点启动状态。"
