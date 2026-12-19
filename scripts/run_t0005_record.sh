#!/bin/bash
# T-0005 记录：一条命令起仿真（headless）+ rosbag + 结构化日志 + 一段巡检，并做 AC 自检
#
# 用法：
#   bash scripts/run_t0005_record.sh [时长s=40] [mode=patrol]
#
# 产物（全部落 <ws>/ 下，不入仓库）：
#   bags/run_<时间戳>/                  rosbag（冻结话题清单，见 D-053）
#   logs/run_<时间戳>.csv               结构化日志（10 Hz state 行，INTERFACES §5）
#   logs/t0005_traj_<时间戳>.json       /trajectory 的 3 个时间点样本（AC-3）
#   logs/t0005_baginfo_<时间戳>.txt     ros2 bag info
#   logs/t0005_launch_<时间戳>.log      启动日志
set +u   # ROS setup.bash 里有未定义变量

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DUR="${1:-40}"
MODE="${2:-patrol}"
TS=$(date +%Y%m%d_%H%M%S)
mkdir -p "$WS/logs" "$WS/bags"

BAG="$WS/bags/run_$TS"
LAUNCH_LOG="$WS/logs/t0005_launch_$TS.log"
BAG_LOG="$WS/logs/t0005_bag_$TS.log"
BAGINFO="$WS/logs/t0005_baginfo_$TS.txt"
TRAJ="$WS/logs/t0005_traj_$TS.json"

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

# 同一时刻只能有一个 gzserver（否则 /clock 双发、spawn 服务串味）
if pgrep -x gzserver > /dev/null; then
  echo "[t0005] ERROR: 已有 gzserver 在跑，先 bash scripts/stop_sim.sh 再录"
  exit 4
fi

echo "[t0005] 启动仿真（headless, mode:=$MODE, record:=true）…"
ros2 launch corridor_bringup corridor.launch.xml mode:="$MODE" gui:=false use_rviz:=false \
  record:=true > "$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!

cleanup() {
  echo "[t0005] 关闭本次启动的仿真…"
  kill -INT "$LAUNCH_PID" 2>/dev/null
  sleep 3
  pkill -TERM -P "$LAUNCH_PID" 2>/dev/null
  sleep 1
  kill -9 "$LAUNCH_PID" 2>/dev/null
  pkill -TERM -x gzserver 2>/dev/null
  sleep 2
  pkill -KILL -x gzserver 2>/dev/null
}
trap cleanup EXIT

# 等 /odom、/inspection/command、记录节点就绪
python3 - "$WS" <<'PY'
import sys, time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from corridor_interfaces.srv import InspectionCommand

rclpy.init()
n = Node("t0005_wait")
n.set_parameters([rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
got = {"odom": None}
n.create_subscription(Odometry, "/odom", lambda m: got.__setitem__("odom", m), 10)
cli = n.create_client(InspectionCommand, "/inspection/command")
t0 = time.time()
while time.time() - t0 < 90:
    rclpy.spin_once(n, timeout_sec=0.1)
    if got["odom"] is not None and cli.service_is_ready():
        print("[t0005] 仿真就绪：/odom + /inspection/command")
        break
else:
    print("[t0005] ERROR: 90 s 内未就绪")
    sys.exit(1)
rclpy.shutdown()
PY
if [ $? -ne 0 ]; then exit 3; fi

pkill -f 'pedestria[n]_mover' 2>/dev/null
sleep 1

# rosbag：冻结话题清单（D-053）
echo "[t0005] 开始录 bag → $BAG"
ros2 bag record -o "$BAG" \
  /scan /camera/color/image_raw /camera/color/camera_info \
  /camera/depth/image_raw /camera/depth/points \
  /odom /perception/notice_detections /perception/debug_image /cmd_vel \
  > "$BAG_LOG" 2>&1 &
BAG_PID=$!
sleep 2

python3 "$WS/scripts/t0005_drive.py" --secs "$DUR" --out "$TRAJ"
RC=$?

sleep 1
kill -INT "$BAG_PID" 2>/dev/null
wait "$BAG_PID" 2>/dev/null
echo "[t0005] bag 已收尾，ros2 bag info："
ros2 bag info "$BAG" | tee "$BAGINFO"

CSV=$(ls -t "$WS"/logs/run_*.csv 2>/dev/null | head -1)
if [ -z "$CSV" ]; then
  echo "[t0005] ERROR: 没找到 run_*.csv（record_node 未启动？）"
  exit 5
fi
echo "[t0005] 结构化日志：$CSV"

python3 "$WS/scripts/t0005_check.py" --csv "$CSV" --traj "$TRAJ" \
  --baginfo "$BAGINFO" --bagdir "$BAG" --ws "$WS"
exit $RC
