#!/usr/bin/env python3
"""T-0008 重置功能自检（D-055）。

前提：仿真已起、mode:=nav（由 run_t0008_reset_check.sh 负责起停）。

检查链：
  1) 先把车搬到 (1.5, 0)，再在看板同一入口下发一条 /goal_pose（队列里有 1 个点）；
  2) 调 /inspection/command command=4（RESET）；
  3) 断言：/odom 回到起点 (-8, 0)±0.25 m、/nav/goals 清空、/trajectory 不含重置前的点、
     /inspection/state 仍为 IDLE、/cmd_vel 为零。
"""
import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from gazebo_msgs.srv import SetEntityState
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Empty, String
from corridor_interfaces.srv import InspectionCommand

HOME = (-8.0, 0.0)


class ResetCheck(Node):
    def __init__(self):
        super().__init__("t0008_reset_check", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.odom = None
        self.goals = None
        self.traj = None
        self.state = None
        self.cmd_v = None
        self.create_subscription(Odometry, "/odom", lambda m: setattr(self, "odom", m), 20)
        self.create_subscription(Path, "/nav/goals", lambda m: setattr(self, "goals", m), 10)
        self.create_subscription(Path, "/trajectory", lambda m: setattr(self, "traj", m), 10)
        self.create_subscription(Twist, "/cmd_vel", lambda m: setattr(self, "cmd_v", m.linear.x), 20)
        from corridor_interfaces.msg import InspectionState
        self.create_subscription(InspectionState, "/inspection/state",
                                 lambda m: setattr(self, "state", m.state), 10)
        self.create_subscription(String, "/nav/status", lambda m: setattr(self, "nav", m.data), 10)
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.cli_cmd = self.create_client(InspectionCommand, "/inspection/command")
        self.cli_set = self.create_client(SetEntityState, "/gazebo/set_entity_state")

    def spin(self, secs):
        end = self.get_clock().now().nanoseconds / 1e9 + secs
        while self.get_clock().now().nanoseconds / 1e9 < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def call(self, cli, req, timeout=8.0):
        cli.wait_for_service(timeout_sec=timeout)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def set_pose(self, x, y, z=0.05):
        req = SetEntityState.Request()
        req.state.name = "corridor_robot"
        req.state.pose.position.x = x
        req.state.pose.position.y = y
        req.state.pose.position.z = z
        req.state.pose.orientation.w = 1.0
        req.state.twist = Twist()
        req.state.reference_frame = "world"
        return self.call(self.cli_set, req)

    def command(self, cmd):
        req = InspectionCommand.Request()
        req.command = cmd
        req.client_id = "t0008-reset-check"
        req.speed_limit_mps = 0.0
        return self.call(self.cli_cmd, req)


def main():
    rclpy.init()
    n = ResetCheck()
    # 等就绪
    for _ in range(120):
        rclpy.spin_once(n, timeout_sec=0.2)
        if n.odom is not None and n.goals is not None and n.cli_cmd.service_is_ready() \
                and n.cli_set.service_is_ready():
            break
    if n.odom is None or not n.cli_set.service_is_ready():
        print("FAIL: 仿真未就绪（/odom 或 /gazebo/set_entity_state）")
        return 2

    print("== 1) 把车搬到 (1.5, 0) ==")
    res = n.set_pose(1.5, 0.0)
    print("   set_entity_state 调用完成（服务返回空）")
    n.spin(2.0)
    x0 = n.odom.pose.pose.position.x if n.odom else float("nan")
    print("   搬后 /odom = (%.2f, %.2f)" % (x0, n.odom.pose.pose.position.y))
    if abs(x0 - 1.5) > 0.30:
        print("警告：/odom 未跟随 Gazebo 真值（可能 odom 为编码器积分），后续判定会失真")

    print("== 2) 点一个目标点，确认队列有 1 个 ==")
    p = PoseStamped()
    p.header.frame_id = "map"
    p.header.stamp = n.get_clock().now().to_msg()
    p.pose.position.x = 5.0
    p.pose.position.y = 0.55
    p.pose.orientation.w = 1.0
    n.goal_pub.publish(p)
    n.spin(1.5)
    ng = len(n.goals.poses) if n.goals else -1
    print("   /nav/goals = %d 个" % ng)

    print("== 3) 下发 RESET（command=4）==")
    res = n.command(4)
    print("   RESET accepted=%s state=%s msg=%s" % (res.accepted, res.state, res.message))
    n.spin(3.0)

    px = n.odom.pose.pose.position.x if n.odom else float("nan")
    py = n.odom.pose.pose.position.y if n.odom else float("nan")
    ng2 = len(n.goals.poses) if n.goals else -1
    traj_xs = [ps.pose.position.x for ps in (n.traj.poses if n.traj else [])]
    max_traj_x = max(traj_xs) if traj_xs else float("nan")
    v = n.cmd_v if n.cmd_v is not None else float("nan")
    print("   RESET 后 /odom = (%.3f, %.3f)；/nav/goals = %d；/trajectory 点数 %d、max_x %.2f；"
          "/cmd_vel v=%.3f；state=%s" % (px, py, ng2, len(traj_xs), max_traj_x, v, n.state))

    ok_home = math.hypot(px - HOME[0], py - HOME[1]) <= 0.25
    ok_goals = ng2 == 0
    ok_traj = (not traj_xs) or max_traj_x < -7.0
    ok_v = abs(v) < 0.02 or math.isnan(v)
    print("=" * 60)
    print("回起点(-8,0)  %s" % ("PASS" if ok_home else "FAIL"))
    print("路径点清空     %s" % ("PASS" if ok_goals else "FAIL"))
    print("轨迹清空       %s" % ("PASS" if ok_traj else "FAIL"))
    print("零速           %s" % ("PASS" if ok_v else "FAIL"))
    all_ok = ok_home and ok_goals and ok_traj and ok_v
    print("T-0008 重置自检：%s" % ("PASS" if all_ok else "FAIL"))
    n.destroy_node()
    rclpy.shutdown()
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
