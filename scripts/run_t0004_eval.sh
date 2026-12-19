#!/bin/bash
# T-0004 纯激光反应式避让：一条命令跑完 AC-1~AC-5 并输出 CSV
#
# 用法：
#   bash scripts/run_t0004_eval.sh [输出CSV路径] [场景列表]
#   bash scripts/run_t0004_eval.sh                      # 全部场景，结果写 logs/t0004_eval.csv
#   bash scripts/run_t0004_eval.sh /tmp/x.csv baseline,ac1
#
# 前置：已 colcon build；本脚本自己起重启仿真（mode:=patrol，headless），跑完自动关闭。
# 说明：评测期间会停掉 pedestrian_mover，行人交会由脚本按 AC-3/AC-4 口径自行驱动，
#       避免环境自带行人的随机相位干扰判定；T-0001 的 AC-4 已单独通过，不受影响。
set +u   # ROS setup.bash 里有未定义变量，不能用 set -u

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${1:-$WS/logs/t0004_eval.csv}"
SCEN="${2:-baseline,ac1,ac2,ac3,ac4,ac5,ac11}"
mkdir -p "$(dirname "$OUT")" "$WS/logs"

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

LAUNCH_LOG="$WS/logs/t0004_launch.log"
# 复用已在运行的仿真：不启动第二个 gzserver（否则 rosbridge 9091 冲突、/clock 双发、spawn 服务串味），
# 也绝不 pkill 别人的进程（此前正是全局 pkill 把自己的仿真/自己的 shell 一起杀掉）。
EXISTING=$(pgrep -x gzserver | head -1)
STARTED=0
if [ -n "${EXISTING}" ]; then
  # 半死仿真（gzserver 还在、巡检/控制节点已被上一轮 cleanup 杀掉）不能复用：
  # r37/r39 收尾时 gzserver 有时没被 launch 的信号树带走，下一轮会「复用」到一个
  # 只剩 gazebo 插件的空壳，卡到 90 s 就绪超时（r40 第一次启动即如此）。
  if [ "$(timeout 12 ros2 node list 2>/dev/null | grep -c '^/corridor_patrol$')" -lt 1 ]; then
    echo "[t0004] gzserver ${EXISTING} 仍在但 /corridor_patrol 已不在（半死仿真）→ 清理后重起"
    pkill -TERM -x gzserver 2>/dev/null
    sleep 3
    pkill -KILL -x gzserver 2>/dev/null
    sleep 1
    EXISTING=""
  fi
fi
if [ -n "${EXISTING}" ]; then
  echo "[t0004] 检测到已在运行的仿真（gzserver pid ${EXISTING}），复用现网，不启动也不清理"
else
  echo "[t0004] 启动仿真（headless, mode:=patrol）…"
  ros2 launch corridor_bringup corridor.launch.xml mode:=patrol gui:=false use_rviz:=false \
    > "$LAUNCH_LOG" 2>&1 &
  LAUNCH_PID=$!
  STARTED=1
fi

cleanup() {
  if [ "${STARTED}" = "1" ]; then
    echo "[t0004] 关闭本次启动的仿真（只结束自己的进程树）…"
    kill -INT "${LAUNCH_PID}" 2>/dev/null
    sleep 3
    pkill -TERM -P "${LAUNCH_PID}" 2>/dev/null
    sleep 1
    kill -9 "${LAUNCH_PID}" 2>/dev/null
    # gzserver 偶尔不跟着 launch 的信号树退出（r37/r39 实测残留），单独收一次
    pkill -TERM -x gzserver 2>/dev/null
    sleep 2
    pkill -KILL -x gzserver 2>/dev/null
    pkill -TERM -x gzclient 2>/dev/null
  fi
}
trap cleanup EXIT

# 等 /odom 与 spawn 服务就绪
python3 - "$WS" <<'PY'
import sys, time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from gazebo_msgs.srv import SpawnEntity

rclpy.init()
n = Node("t0004_wait", parameter_overrides=[])
n.set_parameters([rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
got = {"odom": None}
n.create_subscription(Odometry, "/odom", lambda m: got.__setitem__("odom", m), 10)
cli = n.create_client(SpawnEntity, "/spawn_entity")
t0 = time.time()
while time.time() - t0 < 90:
    rclpy.spin_once(n, timeout_sec=0.1)
    if got["odom"] is not None and cli.service_is_ready():
        print("[t0004] 仿真就绪：odom + /spawn_entity")
        break
else:
    print("[t0004] ERROR: 仿真 90 s 内未就绪")
    sys.exit(1)
rclpy.shutdown()
PY
if [ $? -ne 0 ]; then exit 3; fi

# 停掉环境自带行人驱动（仅当本次自己起的仿真时才动，避免干扰别人正在跑的场景）
if [ "${STARTED}" = "1" ]; then
  pkill -f 'pedestria[n]_mover' 2>/dev/null
  sleep 1
fi

echo "[t0004] 场景：$SCEN"
python3 "$WS/scripts/t0004_eval.py" --out "$OUT" --scenarios "$SCEN"
RC=$?

echo "[t0004] CSV: $OUT"
exit $RC
