#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-0004 真值最近距离测量（DEV / QA 同一份标准）。

读 `/gazebo/model_states`（Gazebo 真值，非自算积分），按 `clearance_metric.py` 的
footprint 定义，10 Hz 采样，输出每一次采样的 `d_min`（以及最近障碍名），
结束时打印整段的最小值与逐障碍最小值。

用法（仿真在跑即可，不需要启动巡检）：
  python3 scripts/measure_clearance.py                      # 采到 Ctrl-C，屏幕汇总
  python3 scripts/measure_clearance.py --duration 240 --out logs/dmin_run.csv
  python3 scripts/measure_clearance.py --target 0.35        # 只看是否满足让行余量目标

输出 CSV 列：t_sim,x,y,yaw,d_min,nearest,<各障碍 d>
汇总判定：d_min ≥ --target（默认 0.35）为 PASS；0.250~0.300 一律 FAIL（无容差）。
"""

import argparse
import csv
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from gazebo_msgs.msg import ModelStates

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from clearance_metric import (  # noqa: E402
    footprint_distance, shape_of, ignored, pass_ok)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ClearanceProbe(Node):
    def __init__(self):
        super().__init__("t0004_clearance", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.states = None
        self.create_subscription(
            ModelStates, "/gazebo/model_states", self.on_states,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE))

    def on_states(self, msg):
        self.states = msg


def snapshot(msg, robot="corridor_robot", exclude=()):
    """返回 (rx, ry, ryaw, [(name, d)], t) ；缺机器人时返回 None。"""
    if msg is None or robot not in msg.name:
        return None
    idx = msg.name.index(robot)
    pose = msg.pose[idx]
    rx, ry = pose.position.x, pose.position.y
    ryaw = yaw_of(pose.orientation)
    out = []
    for name, p in zip(msg.name, msg.pose):
        if name == robot or ignored(name) or any(name.startswith(e) for e in exclude):
            continue
        shape = shape_of(name)
        if shape is None:
            continue
        kind, params = shape
        d = footprint_distance(kind, params, rx, ry, ryaw, p.position.x, p.position.y)
        out.append((name, d))
    return rx, ry, ryaw, out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="")
    ap.add_argument("--duration", type=float, default=0.0, help="0 = 采到 Ctrl-C")
    ap.add_argument("--target", type=float, default=0.35)
    ap.add_argument("--rate", type=float, default=10.0)
    ap.add_argument("--exclude", default="",
                    help="逗号分隔的模型名前缀，不计入 d_min（如 AC-11 的 t4_gap）")
    args = ap.parse_args()
    exclude = tuple(x.strip() for x in args.exclude.split(",") if x.strip())

    rclpy.init()
    node = ClearanceProbe()
    per_obs = {}
    rows = []
    worst = (float("inf"), None)
    dl = None

    def sample():
        nonlocal worst
        s = snapshot(node.states, exclude=exclude)
        if s is None:
            return
        rx, ry, ryaw, ds = s
        t = node.get_clock().now().nanoseconds / 1e9
        d_min = min((d for _, d in ds), default=float("inf"))
        nearest = min(ds, key=lambda kv: kv[1])[0] if ds else ""
        for name, d in ds:
            if d < per_obs.get(name, float("inf")):
                per_obs[name] = d
        if d_min < worst[0]:
            worst = (d_min, "x=%.2f y=%.2f yaw=%.2f nearest=%s" % (rx, ry, ryaw, nearest))
        rows.append([round(t, 3), round(rx, 3), round(ry, 3), round(ryaw, 3),
                     round(d_min, 4) if math.isfinite(d_min) else "", nearest])
        if dl:
            dl.writerow(rows[-1])
            if len(rows) % 10 == 0:
                f.flush()   # 10 Hz 下每 1 s 落盘，便于 QA 中途查看

    node.create_timer(1.0 / args.rate, sample)

    ts = None
    if args.out:
        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        f = open(args.out, "w", newline="")
        dl = csv.writer(f)
        dl.writerow(["t_sim", "x", "y", "yaw", "d_min", "nearest"])

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if rows and ts is None:
                ts = time.time()      # 首帧落地后才开始计时（/clock 就绪前的空转不算）
            if ts is not None and args.duration and time.time() - ts > args.duration:
                break
    except KeyboardInterrupt:
        pass

    print("=" * 68)
    print("采样 %d 帧（%.1f Hz 定时），判据 d_min ≥ %.2f m" % (len(rows), args.rate, args.target))
    if worst[1] is None:
        print("未采到样本（/gazebo/model_states 无 corridor_robot？）")
    else:
        print("整段 d_min = %.4f m @ %s" % worst)
        print("逐障碍 d_min：")
        for name, d in sorted(per_obs.items(), key=lambda kv: kv[1]):
            print("  %-14s %.4f m" % (name, d))
        print("判定：%s（%.4f %s %.2f，0.250~0.300 无容差判 FAIL）" % (
            "PASS" if pass_ok(worst[0], args.target) else "FAIL",
            worst[0], "≥" if worst[0] >= args.target else "<", args.target))
    if args.out:
        print("CSV → %s" % args.out)
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
