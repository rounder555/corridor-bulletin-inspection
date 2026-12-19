#!/usr/bin/env bash
# =============================================================================
# start_corridor.sh — 题目18 校园走廊公告栏 一键启动（OPS 交付，对应 AC-12）
#
# 用法:
#   bash <ws>/scripts/start_corridor.sh               # Gazebo GUI + 全部节点 + RViz2
#   bash <ws>/scripts/start_corridor.sh --headless    # 仅 gzserver + 节点（无 GUI，无 RViz2）
#   bash <ws>/scripts/start_corridor.sh --no-rviz     # Gazebo GUI + 节点，不起 RViz2
#   bash <ws>/scripts/start_corridor.sh --build       # 先 colcon build 再启动
#   bash <ws>/scripts/start_corridor.sh gpu_accel:=false   # 其余参数透传给 launch
#
# 退出码: 2=ROS 环境缺失 3=工作空间未构建 4=无图形环境
# =============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

ROS_SETUP="/opt/ros/humble/setup.bash"

GUI="true"
USE_RVIZ="true"
DO_BUILD="false"
PASSTHRU=()

usage() {
  sed -n '3,12p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

for arg in "$@"; do
  case "$arg" in
    --headless)  GUI="false"; USE_RVIZ="false" ;;
    --no-gui)    GUI="false" ;;
    --no-rviz)   USE_RVIZ="false" ;;
    --build)     DO_BUILD="true" ;;
    -h|--help)   usage; exit 0 ;;
    *)           PASSTHRU+=("$arg") ;;
  esac
done

# 1) ROS 2 环境：非交互 shell 不会自动 source，必须显式加载（AC-12）
if [ ! -f "${ROS_SETUP}" ]; then
  echo "[OPS][ERROR] 未找到 ${ROS_SETUP}，请确认已安装 ROS 2 Humble" >&2
  exit 2
fi
# 注：ROS 的 setup.bash 会引用未定义变量，source 期间需临时关闭 -u
set +u
# shellcheck disable=SC1090
source "${ROS_SETUP}"

# 2) 工作空间（脚本位于 <ws>/scripts/，工作空间路径由脚本位置推导，无硬编码绝对路径）
if [ "${DO_BUILD}" = "true" ]; then
  echo "[OPS] colcon build --symlink-install (${WS_DIR})"
  colcon build --symlink-install --base-paths "${WS_DIR}/src" --build-base "${WS_DIR}/build" \
               --install-base "${WS_DIR}/install" --log-base "${WS_DIR}/log"
fi

if [ ! -f "${WS_DIR}/install/setup.bash" ]; then
  echo "[OPS][ERROR] 未找到 ${WS_DIR}/install/setup.bash，请先构建：" >&2
  echo "             bash $0 --build   （或 colcon build --symlink-install）" >&2
  exit 3
fi
# shellcheck disable=SC1090
source "${WS_DIR}/install/setup.bash"
set -u

# 3) 图形环境检查
if [ "${GUI}" = "true" ] || [ "${USE_RVIZ}" = "true" ]; then
  if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
    echo "[OPS][ERROR] DISPLAY / WAYLAND_DISPLAY 均为空，无法启动 GUI（WSLg 未就绪？）" >&2
    echo "             无图形环境请改用: bash $0 --headless" >&2
    exit 4
  fi
fi

mkdir -p "${WS_DIR}/logs"

echo "[OPS] 工作空间 : ${WS_DIR}"
echo "[OPS] GUI      : ${GUI}    RViz2: ${USE_RVIZ}"
echo "[OPS] 启动      : ros2 launch corridor_bringup corridor.launch.xml"

exec ros2 launch corridor_bringup corridor.launch.xml \
  gui:="${GUI}" use_rviz:="${USE_RVIZ}" "${PASSTHRU[@]}"
