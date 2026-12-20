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

echo "Starting step-by-step chain in gnome-terminal windows..."

launch_in_terminal "01_mid_360_driver2" \
  ros2 launch livox_ros_driver2 msg_MID360_launch.py

launch_in_terminal "02_fast_lio(mapping)" \
  ros2 launch fast_lio mapping_mid360.launch.py use_rviz:=true

echo "终端窗口均已创建，请在各窗口查看 ROS 节点启动状态。"
