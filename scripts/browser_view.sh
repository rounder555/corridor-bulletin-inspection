#!/usr/bin/env bash
# =============================================================================
# browser_view.sh — 无 GPU / WSLg 白屏时的浏览器实时查看（OPS 环境工具）
#
# 背景：本机无 /dev/dri，WSLg 把 Gazebo/RViz 窗口标为 [WARN:COPY MODE]，
#       X 内渲染正常但 Windows 侧窗口白屏。此脚本把同一套仿真跑在 Xvfb 虚拟屏
#       :99 上，用 x11vnc + noVNC 提供浏览器实时画面（可鼠标旋转/缩放/平移）。
#
# 用法:
#   bash <ws>/scripts/browser_view.sh                # 默认 6080 端口
#   bash <ws>/scripts/browser_view.sh --port 6081
#   bash <ws>/scripts/browser_view.sh --stop         # 停掉虚拟屏实例与查看服务
#
# 依赖: xvfb x11vnc novnc python3-websockify xdotool imagemagick（见 docs/ENV.md）
# 说明: 浏览器打开 http://localhost:<port>/vnc.html?autoconnect=1&resize=scale
#       该实例与 WSLg 桌面窗口无关；关闭浏览器不会结束仿真，需 --stop 收尾。
# =============================================================================
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

DISP=":99"
SCREEN="1920x1080x24"
VNC_PORT=5900
WEB_PORT=6080

while [ $# -gt 0 ]; do
  case "$1" in
    --port) WEB_PORT="$2"; shift 2 ;;
    --stop)
      pkill -f '[w]ebsockify' 2>/dev/null
      pkill -f '[x]11vnc' 2>/dev/null
      pkill -f '[c]orridor.launch.py' 2>/dev/null
      pkill -f '[g]zserver' 2>/dev/null
      pkill -f '[g]zclient' 2>/dev/null
      pkill -f '[r]viz2' 2>/dev/null
      pkill -f "[X]vfb ${DISP}" 2>/dev/null
      echo "[OPS] 已停止虚拟屏实例与查看服务"
      exit 0 ;;
    -h|--help) sed -n '3,17p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "[OPS] 未知参数: $1" >&2; exit 2 ;;
  esac
done

for t in Xvfb x11vnc websockify xdotool import; do
  command -v "$t" >/dev/null 2>&1 || { echo "[OPS][ERROR] 缺少 $t，见 docs/ENV.md §2" >&2; exit 5; }
done

mkdir -p "${WS_DIR}/logs"

# 1) 虚拟屏
if ! xdpyinfo -display "${DISP}" >/dev/null 2>&1; then
  echo "[OPS] 启动 Xvfb ${DISP} (${SCREEN})"
  Xvfb "${DISP}" -screen 0 "${SCREEN}" +extension GLX +render -noreset > "${WS_DIR}/logs/xvfb.log" 2>&1 &
  sleep 3
fi

export DISPLAY="${DISP}"
export LIBGL_ALWAYS_SOFTWARE=1

# 2) 仿真（复用一键启动脚本）
echo "[OPS] 在 ${DISP} 上启动 Gazebo + 节点 + RViz2"
bash "${SCRIPT_DIR}/start_corridor.sh" gpu_accel:=false > "${WS_DIR}/logs/browser_view_sim.log" 2>&1 &
SIM_PID=$!

# 3) 等窗口就绪（最多 90 s）
GW=""; RW=""
for _ in $(seq 1 45); do
  GW=$(xdotool search --onlyvisible --name Gazebo 2>/dev/null | head -1)
  RW=$(xdotool search --onlyvisible --name RViz 2>/dev/null | head -1)
  [ -n "${GW}" ] && [ -n "${RW}" ] && break
  sleep 2
done
if [ -z "${GW}" ] || [ -z "${RW}" ]; then
  echo "[OPS][ERROR] 窗口未就绪，查看 ${WS_DIR}/logs/browser_view_sim.log" >&2
  exit 6
fi

# 4) 左右排布：Gazebo 1120 宽，RViz 800 宽
xdotool windowmove "${GW}" 0 0 windowsize "${GW}" 1120 1080
xdotool windowmove "${RW}" 1120 0 windowsize "${RW}" 800 1080
sleep 2

# 5) x11vnc + noVNC
pkill -f '[x]11vnc' 2>/dev/null
pkill -f '[w]ebsockify' 2>/dev/null
sleep 1
# 注：WSLg 会设置 WAYLAND_DISPLAY，x11vnc 0.9.16 见到它直接退出；本脚本目标是 Xvfb，
#     故启动 x11vnc 时用 env -u 清掉 Wayland 相关变量。
env -u WAYLAND_DISPLAY -u XDG_SESSION_TYPE \
  x11vnc -display "${DISP}" -localhost -forever -shared -nopw -rfbport "${VNC_PORT}" \
         -bg -o "${WS_DIR}/logs/x11vnc.log" > /dev/null 2>&1
sleep 2
websockify --web=/usr/share/novnc "0.0.0.0:${WEB_PORT}" "localhost:${VNC_PORT}" \
           > "${WS_DIR}/logs/websockify.log" 2>&1 &
sleep 2

echo "[OPS] 浏览器打开: http://localhost:${WEB_PORT}/vnc.html?autoconnect=1&resize=scale"
echo "[OPS] 仿真日志: ${WS_DIR}/logs/browser_view_sim.log"
echo "[OPS] 结束请执行: bash $0 --stop"

wait "${SIM_PID}"
