#!/usr/bin/env python3
"""T-0004 AC-8 三项证据采集（DEV/QA 共用，可复跑）。

AC-8 现文本（D-044 后 T-0003 已取消，AC-8b「识别输出关联」作废）：
  ① 4 个停靠点仍能依次到达（位置 0.60 m 内且停稳）
  ② /scan ≥ 9 Hz、/odom ≥ 20 Hz
  ③ 控制面急停仍能在 0.5 s 内把 /cmd_vel 归零

用法（仿真已在跑、mode:=patrol）：
  python3 scripts/t0004_ac8_probe.py
或由 run_t0004_eval.sh 之外单独起 headless 仿真后执行，stdout 直接留档。

输出（stdout）：
  1) AC-10 旁证：ros2 node info /corridor_patrol（订阅/发布不得出现 /camera/*）
  2) AC-8②   /scan 与 /odom 实测频率（10 s 窗口）
  3) AC-8①   一轮巡检 4 个停靠点到达情况
  4) AC-8③   跑动中急停 → /cmd_vel 归零耗时
  5) AC-8 三项汇总判定
"""
import math
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty
from corridor_interfaces.srv import InspectionCommand, EmergencyStop
from corridor_interfaces.msg import NoticeDetection

WAYPOINTS = [(-6.0, -0.51, "bulletin_01"), (-2.0, 0.51, "bulletin_03"),
             (2.0, -0.51, "bulletin_02"), (6.0, 0.51, "bulletin_04")]


class Probe(Node):
    def __init__(self):
        super().__init__("t0004_ac8_probe", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.x = self.y = self.yaw = 0.0
        self.v = 0.0
        self.cmd_v = None
        self.scans = 0
        self.odoms = 0
        self.det = 0
        self.create_subscription(LaserScan, "/scan", self.on_scan, QoSProfile(
            depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 20)
        # T-0003 已取消（D-044），AC-8b 作废；这里只做旁证计数，不参与判定
        self.create_subscription(NoticeDetection, "/perception/notice_detections",
                                 lambda m: setattr(self, "det", self.det + 1), 10)
        self.hb = self.create_publisher(Empty, "/control/heartbeat", 10)
        self.create_timer(0.5, lambda: self.hb.publish(Empty()))
        self.cli_cmd = self.create_client(InspectionCommand, "/inspection/command")
        self.cli_stop = self.create_client(EmergencyStop, "/inspection/estop")

    def on_scan(self, m):
        self.scans += 1

    def on_odom(self, m):
        self.odoms += 1
        self.x = m.pose.pose.position.x
        self.y = m.pose.pose.position.y
        q = m.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.v = m.twist.twist.linear.x

    def on_cmd(self, m):
        self.cmd_v = m.linear.x

    def t(self):
        return self.get_clock().now().nanoseconds / 1e9

    def call(self, cli, req, timeout=8.0):
        if not cli.service_is_ready():
            cli.wait_for_service(timeout_sec=timeout)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def command(self, cmd):
        req = InspectionCommand.Request()
        req.command = cmd
        req.client_id = "t0004-ac8"
        req.speed_limit_mps = 0.0
        return self.call(self.cli_cmd, req)

    def estop(self, engage):
        req = EmergencyStop.Request()
        req.engage = engage
        req.client_id = "t0004-ac8"
        return self.call(self.cli_stop, req)


def spin_for(n, secs):
    t0 = time.time()
    while time.time() - t0 < secs:
        rclpy.spin_once(n, timeout_sec=0.02)


def main():
    rclpy.init()
    n = Probe()
    spin_for(n, 3.0)

    print("=" * 70)
    print("1) AC-10 旁证  ros2 node info /corridor_patrol")
    print("=" * 70)
    out = subprocess.run(["ros2", "node", "info", "/corridor_patrol"],
                         capture_output=True, text=True, timeout=30)
    print(out.stdout or out.stderr)
    cam = [l for l in (out.stdout or "").splitlines() if "/camera/" in l]
    print("AC-10 判定：订阅/发布中出现 /camera/* 的行数 = %d（应为 0）" % len(cam))

    print("=" * 70)
    print("2) AC-8②  /scan 与 /odom 实测频率（10 s）")
    print("=" * 70)
    n.scans = n.odoms = 0
    t0 = n.t()
    spin_for(n, 10.0)
    dt = n.t() - t0
    scan_hz = n.scans / dt
    odom_hz = n.odoms / dt
    print("/scan = %.2f Hz（≥9）  /odom = %.2f Hz（≥20）" % (scan_hz, odom_hz))

    print("=" * 70)
    print("3) AC-8①  一轮巡检：4 个停靠点到达")
    print("=" * 70)
    res = n.command(0)
    print("START accepted=%s state=%s msg=%s" % (res.accepted, res.state, res.message))
    inside = {name: False for _, _, name in WAYPOINTS}
    done = {}
    t0 = n.t()
    while n.t() - t0 < 260 and len(done) < 4:
        rclpy.spin_once(n, timeout_sec=0.02)
        for wx, wy, name in WAYPOINTS:
            d = math.hypot(n.x - wx, n.y - wy)
            if d < 0.60:
                if not inside[name]:
                    inside[name] = True
                    print("  进入 %s 0.60 m 窗口于 (%.2f,%.2f)，t=%.1f s"
                          % (name, n.x, n.y, n.t() - t0))
                if name not in done and abs(n.v) < 0.05:
                    done[name] = n.t() - t0
                    print("  停稳 %s（%.1f s）" % (name, done[name]))
            else:
                inside[name] = False
    print("停靠到达 %d/4：%s" % (len(done), sorted(done)))
    print("识别输出 /perception/notice_detections 共 %d 条（T-0003 已取消，仅旁证）" % n.det)

    print("=" * 70)
    print("4) AC-8③  跑动中急停 → /cmd_vel 归零耗时（≤0.5 s）")
    print("=" * 70)
    v_pre = 0.0
    t_wait = n.t()
    while n.t() - t_wait < 40.0 and abs(n.v) <= 0.15:
        rclpy.spin_once(n, timeout_sec=0.02)
    v_pre = n.v
    res = n.estop(True)
    t_eng = n.t()
    t_zer = None
    while n.t() - t_eng < 3.0:
        rclpy.spin_once(n, timeout_sec=0.01)
        if n.cmd_v is not None and abs(n.cmd_v) < 0.02:
            t_zer = n.t()
            break
    estop_s = (t_zer - t_eng) if t_zer else float("inf")
    print("急停 accepted=%s；急停前线速 %.2f m/s；/cmd_vel 归零耗时 = %s s"
          % (res.accepted, v_pre, ("%.2f" % estop_s) if t_zer else "未归零"))
    n.estop(False)
    spin_for(n, 1.0)
    n.command(3)
    spin_for(n, 1.0)

    print("=" * 70)
    print("5) AC-8 三项汇总")
    print("=" * 70)
    ok1 = len(done) == 4
    ok2 = scan_hz >= 9.0 and odom_hz >= 20.0
    ok3 = t_zer is not None and estop_s <= 0.5
    print("①  停靠到达      %d/4  → %s" % (len(done), "PASS" if ok1 else "FAIL"))
    print("②  传感器频率    /scan %.2f Hz、/odom %.2f Hz → %s"
          % (scan_hz, odom_hz, "PASS" if ok2 else "FAIL"))
    print("③  急停零速      %s s → %s"
          % (("%.2f" % estop_s) if t_zer else "未归零", "PASS" if ok3 else "FAIL"))
    print("AC-8 总判定：%s" % ("PASS" if (ok1 and ok2 and ok3) else "FAIL"))
    print("最终位置 (%.2f, %.2f)" % (n.x, n.y))

    n.destroy_node()
    rclpy.shutdown()
    return 0 if (ok1 and ok2 and ok3) else 1


if __name__ == "__main__":
    sys.exit(main())
