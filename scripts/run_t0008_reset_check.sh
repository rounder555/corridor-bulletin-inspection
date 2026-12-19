#!/bin/bash
# T-0008 重置功能自检：一条命令起 headless 仿真（mode:=nav）+ 校验 + 收尾。
# 用法：bash scripts/run_t0008_reset_check.sh [日志路径]
set +u   # ROS setup.bash 里有未定义变量

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${1:-$WS/logs/t0008_reset_check.log}"
LAUNCH_LOG="$WS/logs/t0008_reset_launch.log"
mkdir -p "$WS/logs"

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

if [ "${ALLOW_PARALLEL:-0}" != "1" ] && pgrep -x gzserver > /dev/null; then
  echo "[t0008-reset] ERROR: 已有 gzserver 在跑（同一时刻只允许一个），先收尾再跑"
  exit 4
fi

# 记录启动前已存在的 gzserver，收尾时只杀本次新起的（支持并行隔离实例）
BEFORE_GZ="$(pgrep -x gzserver | tr '\n' ' ')"

echo "[t0008-reset] 启动仿真（headless, mode:=nav）…"
ros2 launch corridor_bringup corridor.launch.xml mode:=nav gui:=false use_rviz:=false \
  > "$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!

cleanup() {
  echo "[t0008-reset] 关闭本次启动的仿真…"
  kill -INT "$LAUNCH_PID" 2>/dev/null
  sleep 3
  pkill -TERM -P "$LAUNCH_PID" 2>/dev/null
  sleep 1
  kill -9 "$LAUNCH_PID" 2>/dev/null
  for p in $(pgrep -x gzserver); do
    case " $BEFORE_GZ " in
      *" $p "*) ;;              # 启动前就有，别动
      *) kill -TERM "$p" 2>/dev/null; sleep 2; kill -KILL "$p" 2>/dev/null ;;
    esac
  done
}
trap cleanup EXIT

python3 - "$WS" <<'PY'
import sys, time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path
from corridor_interfaces.srv import InspectionCommand
from gazebo_msgs.srv import SetEntityState

rclpy.init()
n = Node("t0008_reset_wait")
n.set_parameters([rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
got = {"odom": None}
n.create_subscription(Odometry, "/odom", lambda m: got.__setitem__("odom", m), 10)
cmd = n.create_client(InspectionCommand, "/inspection/command")
setm = n.create_client(SetEntityState, "/gazebo/set_entity_state")
t0 = time.time()
while time.time() - t0 < 120:
    rclpy.spin_once(n, timeout_sec=0.1)
    if got["odom"] is not None and cmd.service_is_ready() and setm.service_is_ready():
        print("[t0008-reset] 仿真就绪：/odom + /inspection/command + /gazebo/set_entity_state")
        break
else:
    print("[t0008-reset] ERROR: 120 s 内未就绪")
    sys.exit(1)
rclpy.shutdown()
PY
if [ $? -ne 0 ]; then exit 3; fi

# 给 nav_bridge / 控制面留出建立订阅的时间
sleep 2

python3 "$WS/scripts/t0008_reset_check.py" 2>&1 | tee "$OUT"
RC=${PIPESTATUS[0]}
echo "[t0008-reset] 日志：$OUT（仿真启动日志 $LAUNCH_LOG）"
exit $RC
