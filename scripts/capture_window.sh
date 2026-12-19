#!/usr/bin/env bash
# =============================================================================
# capture_window.sh — WSLg 下按窗口标题截图（OPS 交付，供 QA 取 AC-8 / AC-9 证据）
#
# 背景: WSLg 的 Xwayland 为 rootless，根窗口 XGetImage 返回 BadMatch，
#       但**逐窗口**抓取可正常回读 GL 内容（Gazebo / RViz2 实测可通过）。
#
# 用法:
#   bash capture_window.sh --list                     # 列出可见窗口 id / 标题 / 尺寸
#   bash capture_window.sh <输出.png> [标题关键字]     # 默认关键字 '.'（第一个可见窗口）
#   bash capture_window.sh gazebo.png Gazebo
#   bash capture_window.sh rviz.png RViz
#
# 依赖: xdotool、imagemagick(import)  —— 安装见 docs/ENV.md
# =============================================================================
set -euo pipefail

if [ "${1:-}" = "--list" ] || [ "${1:-}" = "-l" ]; then
  printf '%-10s %-8s %s\n' "WINDOW_ID" "SIZE" "TITLE"
  for wid in $(xdotool search --onlyvisible --name '.'); do
    title=$(xdotool getwindowname "$wid" 2>/dev/null || echo "?")
    size=$(xdotool getwindowgeometry --shell "$wid" 2>/dev/null | sed -n 's/^WIDTH=//p;t;s/^HEIGHT=/x/p' | tr -d '\n')
    printf '%-10s %-8s %s\n' "$wid" "$size" "$title"
  done
  exit 0
fi

OUT="${1:-screenshot.png}"
PATTERN="${2:-.}"

if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
  echo "[OPS][ERROR] 无图形环境（DISPLAY / WAYLAND_DISPLAY 为空）" >&2
  exit 4
fi
for t in xdotool import; do
  command -v "$t" >/dev/null 2>&1 || { echo "[OPS][ERROR] 缺少 $t，见 docs/ENV.md 依赖清单" >&2; exit 5; }
done

WID=$(xdotool search --onlyvisible --name "$PATTERN" 2>/dev/null | head -n 1 || true)
if [ -z "${WID}" ]; then
  echo "[OPS][ERROR] 未找到标题匹配 '${PATTERN}' 的可见窗口；用 --list 查看当前窗口" >&2
  exit 6
fi

mkdir -p "$(dirname "$OUT")"
import -window "$WID" "$OUT"
echo "[OPS] 已截图: $OUT  (window=${WID} $(xdotool getwindowname "$WID" 2>/dev/null))"
identify "$OUT" 2>/dev/null || true
