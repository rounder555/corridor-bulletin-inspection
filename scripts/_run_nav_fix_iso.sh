#!/bin/bash
# 隔离实例验证：不动正在跑的仿真（独立 ROS_DOMAIN_ID + Gazebo master 端口）
set +u
WS=/home/wyf/corridor_bulletin_ws
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"

export ROS_DOMAIN_ID=42
export GAZEBO_MASTER_URI=http://127.0.0.1:11365

BEFORE_GZ="$(pgrep -x gzserver | tr '\n' ' ')"
ros2 launch corridor_bringup corridor.launch.xml mode:=nav gui:=false use_rviz:=false \
  > "$WS/logs/nav_fix_iso_launch.log" 2>&1 &
LAUNCH_PID=$!

cleanup() {
  kill -INT "$LAUNCH_PID" 2>/dev/null
  sleep 3
  pkill -TERM -P "$LAUNCH_PID" 2>/dev/null
  sleep 1
  kill -9 "$LAUNCH_PID" 2>/dev/null
  for p in $(pgrep -x gzserver); do
    case " $BEFORE_GZ " in
      *" $p "*) ;;
      *) kill -TERM "$p" 2>/dev/null; sleep 2; kill -KILL "$p" 2>/dev/null ;;
    esac
  done
}
trap cleanup EXIT

python3 "$WS/scripts/_nav_fix_test.py" 2>&1 | tee "$WS/logs/nav_fix_iso_test.log"
