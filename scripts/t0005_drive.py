#!/usr/bin/env python3
"""T-0005 记录驱动：跑一段巡检并抓 /trajectory 的 3 个时间点样本。

由 scripts/run_t0005_record.sh 调用（仿真已经起来、rosbag 已经开始录制）。

做的三件事：
  1) 发 START，并按 2 Hz 发 /control/heartbeat 维持控制面租约（否则 1.58 s 被看门狗停车）；
  2) 在 3 个时间点从 /trajectory（RViz 显示的同一条 Path）取"最新位姿 + 其 header.stamp"；
  3) 到时长后 STOP，把 3 个样本写成 JSON，供 t0005_check.py 与结构化日志逐点比对（AC-3）。
"""
import argparse
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Empty
from corridor_interfaces.srv import InspectionCommand


class Driver(Node):
    def __init__(self):
        super().__init__("t0005_drive", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.traj = None
        self.odom = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Path, "/trajectory", self.on_path, 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 20)
        self.hb = self.create_publisher(Empty, "/control/heartbeat", latched)
        # 控制面看门狗 1.58 s 无心跳就停车：整段巡检期间必须持续发（2 Hz）
        self.create_timer(0.5, lambda: self.hb.publish(Empty()))
        self.cli = self.create_client(InspectionCommand, "/inspection/command")

    def on_path(self, m):
        if m.poses:
            self.traj = m

    def on_odom(self, m):
        self.odom = m

    def t(self):
        return self.get_clock().now().nanoseconds / 1e9

    def command(self, cmd):
        if not self.cli.service_is_ready():
            self.cli.wait_for_service(timeout_sec=10.0)
        req = InspectionCommand.Request()
        req.command = cmd
        req.client_id = "t0005-record"
        req.speed_limit_mps = 0.0
        fut = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=8.0)
        return fut.result()

    def sample(self):
        """取 /trajectory 末点（RViz 实际显示的末点）与其时间戳。"""
        if self.traj is None or not self.traj.poses:
            return None
        p = self.traj.poses[-1]
        q = p.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return {
            "traj_stamp": p.header.stamp.sec + p.header.stamp.nanosec * 1e-9,
            "x": p.pose.position.x,
            "y": p.pose.position.y,
            "yaw": yaw,
            "poses": len(self.traj.poses),
        }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--secs", type=float, default=90.0)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    rclpy.init()
    n = Driver()
    t0 = time.time()
    while (n.traj is None or n.odom is None) and time.time() - t0 < 60.0:
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.traj is None or n.odom is None:
        print("ERROR: /trajectory 或 /odom 60 s 内无数据")
        return 2

    res = n.command(0)
    print("START accepted=%s state=%s msg=%s" % (res.accepted, res.state, res.message))
    if not res.accepted:
        return 3

    marks = [0.33, 0.66, 0.95]
    samples = []
    t_start = n.t()
    wall0 = time.time()
    k = 0
    while True:
        rclpy.spin_once(n, timeout_sec=0.02)
        elapsed = n.t() - t_start
        if k < len(marks) and elapsed >= marks[k] * args.secs:
            s = n.sample()
            if s is not None:
                s["elapsed_s"] = round(elapsed, 2)
                samples.append(s)
                print("样本 #%d：t=%.1f s，traj_stamp=%.3f，末点 (%.3f, %.3f)，Path %d 点"
                      % (k + 1, elapsed, s["traj_stamp"], s["x"], s["y"], s["poses"]))
            k += 1
        if elapsed >= args.secs or time.time() - wall0 > args.secs * 3.0:
            break
    n.command(3)   # STOP
    rclpy.spin_once(n, timeout_sec=0.2)

    with open(args.out, "w") as f:
        json.dump({"duration_s": args.secs, "samples": samples}, f, indent=2)
    print("样本已写 %s（%d 个）" % (args.out, len(samples)))
    n.destroy_node()
    rclpy.shutdown()
    return 0 if len(samples) == 3 else 4


if __name__ == "__main__":
    sys.exit(main())
