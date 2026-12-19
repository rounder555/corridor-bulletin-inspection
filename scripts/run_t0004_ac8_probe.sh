#!/bin/bash
# T-0004 AC-8 三项证据：一条命令起仿真（headless, mode:=patrol）+ 探针 + 收尾。
#
# 用法：
#   bash scripts/run_t0004_ac8_probe.sh [输出日志路径]
#
# 产物：探针 stdout（含四项：AC-10 旁证、/scan+/odom 频率、4 停靠点到达、急停归零）
set +u   # ROS setup.bash 里有未定义变量

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${1:-$WS/logs/t4_ac8_probe.log}"
LAUNCH_LOG="$WS/logs/t4_ac8_launch.log"
mkdir -p "$WS/logs"

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

if pgrep -x gzserver > /dev/null; then
  echo "[t0004-ac8] ERROR: 已有 gzserver 在跑（同一时刻只允许一个），先收尾再跑"
  exit 4
fi

echo "[t0004-ac8] 启动仿真（headless, mode:=patrol）…"
ros2 launch corridor_bringup corridor.launch.xml mode:=patrol gui:=false use_rviz:=false \
  > "$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!

cleanup() {
  echo "[t0004-ac8] 关闭本次启动的仿真…"
  kill -INT "$LAUNCH_PID" 2>/dev/null
  sleep 3
  pkill -TERM -P "$LAUNCH_PID" 2>/dev/null
  sleep 1
  kill -9 "$LAUNCH_PID" 2>/dev/null
  pkill -TERM -x gzserver 2>/dev/null
  sleep 2
  pkill -KILL -x gzserver 2>/dev/null
  pkill -TERM -x gzclient 2>/dev/null
}
trap cleanup EXIT

python3 - "$WS" <<'PY'
import sys, time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from corridor_interfaces.srv import InspectionCommand

rclpy.init()
n = Node("t0004_ac8_wait")
n.set_parameters([rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
got = {"odom": None}
n.create_subscription(Odometry, "/odom", lambda m: got.__setitem__("odom", m), 10)
cli = n.create_client(InspectionCommand, "/inspection/command")
t0 = time.time()
while time.time() - t0 < 90:
    rclpy.spin_once(n, timeout_sec=0.1)
    if got["odom"] is not None and cli.service_is_ready():
        print("[t0004-ac8] 仿真就绪：/odom + /inspection/command")
        break
else:
    print("[t0004-ac8] ERROR: 90 s 内未就绪")
    sys.exit(1)
rclpy.shutdown()
PY
if [ $? -ne 0 ]; then exit 3; fi

# 评测期间停掉环境自带行人驱动，避免随机相位干扰（与 run_t0004_eval.sh 同口径）
pkill -f 'pedestria[n]_mover' 2>/dev/null
sleep 1

python3 "$WS/scripts/t0004_ac8_probe.py" 2>&1 | tee "$OUT"
RC=${PIPESTATUS[0]}
echo "[t0004-ac8] 日志：$OUT"
exit $RC
