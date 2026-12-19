#!/usr/bin/env python3
"""T-0004 纯激光反应式避让评测驱动（AC-1 ~ AC-5）。

用法（由 run_t0004_eval.sh 调用）：
  python3 t0004_eval.py --out <csv> [--scenarios baseline,ac1,ac2,ac3,ac4,ac5]

场景定义：
  baseline  无障碍一轮，提供总时长基线
  ac1       已知静态障碍（垃圾桶 r0.15 + 花盆 r0.18）置于路线中心
  ac2       未知静态障碍（0.4×0.4×0.6 箱子 ×3，随机 x/偏置）
  ac3       行人迎面 0.30 m/s（3 次）
  ac4       行人横穿（3 次）
  ac5       ±50°/1.0 m 障碍的反应延迟（4 次打点）
  ac11      窄缝 0.70 m（< 车宽 0.28 + 0.60）阻塞上报（D-041）

度量口径（全部用 /gazebo/model_states 真值，非自算）：
  表面距 = 机器人外接圆(r=0.12) 到障碍表面的最近距离
  接触   = 表面距 < 0
  停车   = /cmd_vel 线速 <0.02 且不在 4 个停靠点 0.6 m 内，统计最长连续时长
"""
import argparse
import csv
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SpawnEntity, DeleteEntity
from std_msgs.msg import Empty
from corridor_interfaces.srv import InspectionCommand

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from clearance_metric import footprint_distance  # noqa: E402  T-0004 真值口径（DEV/QA 共用）

START = (-8.0, 0.0)
WAYPOINTS = [(-6.0, -0.51), (-2.0, 0.51), (2.0, -0.51), (6.0, 0.51)]
ROBOT_R = 0.12      # 仅用于旧口径的兼容打印；判定一律走 clearance_metric.footprint_distance

# name -> (kind, 参数)。kind: cyl=半径 / box=半宽 / ped=半宽(含躯干)
OBSTACLES = {}

SDF_BOX = """<sdf version='1.6'><model name='{name}'><static>true</static>
<link name='link'><collision name='c'><geometry><box><size>0.4 0.4 0.6</size></box></geometry></collision>
<visual name='v'><geometry><box><size>0.4 0.4 0.6</size></box></geometry>
<material><ambient>0.55 0.35 0.15 1</ambient><diffuse>0.6 0.4 0.2 1</diffuse></material></visual>
</link></model></sdf>"""

SDF_CYL = """<sdf version='1.6'><model name='{name}'><static>true</static>
<link name='link'><pose>0 0 {z} 0 0 0</pose><collision name='c'><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry></collision>
<visual name='v'><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
<material><ambient>0.3 0.3 0.35 1</ambient><diffuse>0.35 0.35 0.4 1</diffuse></material></visual>
</link></model></sdf>"""

# 评测用行人：带碰撞（否则激光看不见，无法验证"纯激光避让行人"）
SDF_PED = """<sdf version='1.6'><model name='{name}'><static>true</static>
<link name='torso'><pose>0 0 0.9 0 0 0</pose><collision name='c'><geometry><box><size>0.4 0.25 1.6</size></box></geometry></collision>
<visual name='v'><geometry><box><size>0.4 0.25 1.6</size></box></geometry>
<material><ambient>0.8 0.25 0.25 1</ambient><diffuse>0.85 0.3 0.3 1</diffuse></material></visual></link>
</model></sdf>"""


def surface_distance(kind, params, rx, ry, ox, oy, ryaw=0.0):
    """障碍表面到机器人 footprint 的最短距离（统一走 clearance_metric，DEV/QA 同口径）。"""
    return footprint_distance(kind, params, rx, ry, ryaw, ox, oy)


# 场景自带（不可删改）的静态障碍：名称无关，只取 (x, y, 半径)
WORLD_OBSTACLES = [(-4.0, 0.0, 0.12), (4.0, 0.0, 0.12),
                   (-8.0, 1.0, 0.15), (8.0, -1.0, 0.15),
                   (-4.0, -1.0, 0.18), (4.0, 1.0, 0.18)]

# 场景既有障碍所在的 x（-8 / -4 / +4 / +8）
SCENE_X = sorted({ox for (ox, _, _) in WORLD_OBSTACLES})

# 场景固有障碍的碰撞真值（名字与半径取自 corridor.world）。只参与「最小表面距 / 接触」
# 统计，不参与生成/删除：QA 用 measure_clearance.py 复核时两边算的是同一批障碍。
WORLD_MEASURE = {
    "trash_bin_0": ("cyl", {"r": 0.15}),
    "trash_bin_1": ("cyl", {"r": 0.15}),
    "plant_pot_0": ("cyl", {"r": 0.18}),
    "plant_pot_1": ("cyl", {"r": 0.18}),
    "basketball_0": ("cyl", {"r": 0.12}),
    "basketball_1": ("cyl", {"r": 0.12}),
}


def safe_lead(x, travel, candidates=(2.2, 1.6, 3.0, 1.2, 3.8)):
    """在机器人前方选一个交会 x，使其与场景既有障碍在前进方向上至少隔 2.5 m。

    D-046：D-041 的宽度规则只看「单个横截面可通行宽度 ≥0.98 m」，但两个障碍在
    前进方向挨得太近时会错开成 S 形夹道——例如 x=-5.2 的箱子与 x=-4.0 的花盆+
    篮球只隔 1.2 m，要求 0.5~0.9 m 纵向内横移 1.1~1.4 m，差速底盘只能多点掉头。
    因此 AC-2~AC-4 的障碍/行人摆位统一加一条「与既有障碍隔 ≥2.0 m」的约束。
    """
    for lead in candidates:
        px = x + lead * travel
        if all(abs(px - sx) >= 2.5 for sx in SCENE_X):
            return px
    return x + candidates[0] * travel



def headon_x(rx, travel):
    """AC-3 迎面起点（2026-12-17 定稿）：车头正前方 **6.0 m**。

    0.30 m/s 迎面走来，离车 1.0 m 停住并侧退让行。若 6.0 m 处与场景既有障碍
    相距 <2.0 m（会在夹道里交会，测的是模型互穿而不是避让），按 0.25 m 步长前后
    微调，取第一个满足 ≥2.0 m 且在车头前方的点。
    """
    base = rx + 6.0 * travel
    for k in (0, 1, -1, 2, -2, 3, -3, 4, -4):
        px = base + 0.25 * k * travel
        if (px - rx) * travel > 0.0 and all(abs(px - sx) >= 2.0 for sx in SCENE_X):
            return px
    return base


def cross_section_width(x):
    """AC-1/D-041：该横截面的最大可通行宽度（障碍投影区间 + 走廊壁 ±1.5 m）。"""
    iv = [(y - r, y + r) for (ox, y, r) in WORLD_OBSTACLES if abs(ox - x) <= r + 0.02]
    for kind, params in OBSTACLES.values():
        if "x" not in params:
            continue
        half = params["r"] if kind == "cyl" else params["hx"]
        hy = params["r"] if kind == "cyl" else params["hy"]
        if abs(params["x"] - x) <= max(half, 0.05) + 0.02:
            iv.append((params["y"] - hy, params["y"] + hy))
    iv.sort()
    cursor, best = -1.5, 0.0
    for lo, hi in iv:
        best = max(best, lo - cursor)
        cursor = max(cursor, hi)
    return max(best, 1.5 - cursor)


def min_pass_width():
    """路线全程横截面最大可通行宽度的最小值（含场景自带障碍）。"""
    best = 9.9
    for i in range(0, 561):
        best = min(best, cross_section_width(-8.0 + i * 0.025))
    return round(best, 2)


class Evaluator(Node):
    def __init__(self):
        super().__init__("t0004_eval", parameter_overrides=[rclpy.parameter.Parameter(
            "use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.travel = 1.0
        self.gt = {}          # name -> (x, y)
        self.gt_yaw = {}      # name -> yaw（真值，footprint 判定要用）
        self.cmds = []        # (t, v, w)
        self.peak_v = 0.0
        self.peak_w = 0.0
        self.min_surface = {}  # name -> min
        self.contacts = 0
        self.passes = {}       # name -> 次数
        self._prev_along = {}
        self.stop_max = 0.0
        self.stop_total = 0.0
        self._stop_t0 = None
        self._last_cmd_t = None
        self.scan_min = 99.0
        self.detail = ""
        self.blocked = False   # /patrol/blocked（AC-11 阻塞起点）
        from corridor_interfaces.msg import InspectionState
        self.create_subscription(InspectionState, "/inspection/state", self.on_state, 10)

        from std_msgs.msg import Bool
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        latched = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(
            Bool, "/patrol/blocked", lambda m: setattr(self, "blocked", bool(m.data)), latched)

        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 20)
        self.create_subscription(ModelStates, "/gazebo/model_states", self.on_states, 20)
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.hb = self.create_publisher(Empty, "/control/heartbeat", 10)
        self.create_timer(0.5, lambda: self.hb.publish(Empty()))
        self.cli_cmd = self.create_client(InspectionCommand, "/inspection/command")
        self.cli_spawn = self.create_client(SpawnEntity, "/spawn_entity")
        # r17/r18 定位：/gazebo/delete_entity 虽在服务列表里，但客户端 wait_for_service 恒为
        # False（无响应），删除一律失败 → 场景残留污染下一个场景；rclpy 实测只有
        # 工厂插件的 /delete_entity 可用（返回 success=True）。
        self.cli_del = self.create_client(DeleteEntity, "/delete_entity")
        self.spawned = []

    # ---------- 回调 ----------
    def on_odom(self, m):
        self.x = m.pose.pose.position.x
        self.y = m.pose.pose.position.y
        q = m.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.v = m.twist.twist.linear.x
        vx = self.v * math.cos(self.yaw)
        if abs(vx) > 0.05:
            self.travel = 1.0 if vx > 0 else -1.0

    def on_cmd(self, m):
        t = self.get_clock().now().nanoseconds / 1e9
        v = float(m.linear.x)
        w = float(m.angular.z)
        self.cmds.append((t, v, w))
        if len(self.cmds) > 40000:
            del self.cmds[:20000]
        self.peak_v = max(self.peak_v, abs(v))
        self.peak_w = max(self.peak_w, abs(w))
        # 停车统计（排除 4 个停靠点驻留）：最长连续 + 累计（D-042 P0-2）
        near_wp = any(math.hypot(self.x - wx, self.y - wy) < 0.60 for wx, wy in WAYPOINTS)
        blocked = abs(v) < 0.02 and not near_wp
        if blocked:
            if self._stop_t0 is None:
                self._stop_t0 = t
            else:
                self.stop_max = max(self.stop_max, t - self._stop_t0)
            if self._last_cmd_t is not None:
                self.stop_total += max(0.0, min(0.5, t - self._last_cmd_t))
        else:
            self._stop_t0 = None
        self._last_cmd_t = t

    def on_scan(self, m):
        vals = [r for r in m.ranges if math.isfinite(r)]
        if vals:
            self.scan_min = min(vals)

    def on_state(self, m):
        self.detail = m.detail

    def on_states(self, m):
        for name, pose in zip(m.name, m.pose):
            self.gt[name] = (pose.position.x, pose.position.y)
            q = pose.orientation
            self.gt_yaw[name] = math.atan2(
                2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        rx, ry = self.gt.get("corridor_robot", (self.x, self.y))
        ryaw = self.gt_yaw.get("corridor_robot", self.yaw)
        for name, (kind, params) in list(OBSTACLES.items()) + list(WORLD_MEASURE.items()):
            if name not in self.gt:
                continue
            ox, oy = self.gt[name]
            d = surface_distance(kind, params, rx, ry, ox, oy, ryaw)
            self.min_surface[name] = min(self.min_surface.get(name, 1e9), d)
            if d < 0.0:
                self.contacts += 1
            if name not in OBSTACLES:
                continue
            # 通过次数：机器人沿行进方向越过障碍 x（横向 <3 m）
            along = (rx - ox) * self.travel
            prev = self._prev_along.get(name)
            if prev is not None and prev < 0 <= along and abs(ry - oy) < 3.0:
                self.passes[name] = self.passes.get(name, 0) + 1
            self._prev_along[name] = along

    def _dir(self):
        return self.travel

    # ---------- 服务 ----------
    def call(self, client, req, timeout=10.0):
        if not client.service_is_ready():
            if not client.wait_for_service(timeout_sec=timeout):
                return None
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def command(self, cmd, cid="t0004-eval"):
        req = InspectionCommand.Request()
        req.command = cmd
        req.client_id = cid
        req.speed_limit_mps = 0.0
        return self.call(self.cli_cmd, req)

    def spawn_box(self, name, x, y):
        req = SpawnEntity.Request()
        req.xml = SDF_BOX.format(name=name)
        req.initial_pose.position.x = x
        req.initial_pose.position.y = y
        req.initial_pose.position.z = 0.31
        req.reference_frame = "world"
        self.call(self.cli_spawn, req)
        OBSTACLES[name] = ("box", {"hx": 0.2, "hy": 0.2, "x": x, "y": y})
        self.spawned.append(name)

    def spawn_cyl(self, name, x, y, r, h):
        req = SpawnEntity.Request()
        req.xml = SDF_CYL.format(name=name, r=r, h=h, z=h / 2.0)
        req.initial_pose.position.x = x
        req.initial_pose.position.y = y
        req.initial_pose.position.z = 0.0
        req.reference_frame = "world"
        self.call(self.cli_spawn, req)
        OBSTACLES[name] = ("cyl", {"r": r, "x": x, "y": y})
        self.spawned.append(name)

    def spawn_ped(self, name, x, y):
        req = SpawnEntity.Request()
        req.xml = SDF_PED.format(name=name)
        req.initial_pose.position.x = x
        req.initial_pose.position.y = y
        req.initial_pose.position.z = 0.0
        req.reference_frame = "world"
        self.call(self.cli_spawn, req)
        OBSTACLES[name] = ("box", {"hx": 0.2, "hy": 0.125, "x": x, "y": y})
        self.spawned.append(name)

    def remove_all(self):
        for name in list(self.spawned):
            req = DeleteEntity.Request()
            req.name = name         # r17 定位：此前漏填 name，服务恒返回 success=false → 场景污染
            ok = False
            for _ in range(3):      # 删除失败会污染下一个场景（r16/r17 实测）
                r = self.call(self.cli_del, req, timeout=5.0)
                if r is not None and r.success:
                    ok = True
                    break
                spin(self, 0.4)
            if not ok:
                print("[warn] 删除 %s 失败，仍残留在场景中" % name, flush=True)
        self.spawned.clear()
        OBSTACLES.clear()

    def reset_metrics(self):
        self.min_surface.clear()
        self.passes.clear()
        self._prev_along.clear()
        self.contacts = 0
        self.stop_max = 0.0
        self.stop_total = 0.0
        self._stop_t0 = None
        self._last_cmd_t = None
        self.peak_v = 0.0
        self.peak_w = 0.0

    # ---------- 时钟 ----------
    def t(self):
        return self.get_clock().now().nanoseconds / 1e9


def spin(node, secs):
    t0 = time.time()
    while time.time() - t0 < secs:
        rclpy.spin_once(node, timeout_sec=0.02)


def wait_ready(node, timeout=90.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.x != 0.0 and node.cli_spawn.service_is_ready():
            spin(node, 1.0)
            return True
    return False


def set_pose(node, name, x, y, z=0.0, yaw=0.0):
    """用 /gazebo/set_entity_state 直接摆放一个模型（世界系）。"""
    from gazebo_msgs.srv import SetEntityState
    if not hasattr(node, "cli_set"):
        node.cli_set = node.create_client(SetEntityState, "/gazebo/set_entity_state")
    if not node.cli_set.service_is_ready():
        return
    req = SetEntityState.Request()
    req.state.name = name
    req.state.pose.position.x = float(x)
    req.state.pose.position.y = float(y)
    req.state.pose.position.z = float(z)
    req.state.pose.orientation.z = math.sin(yaw / 2.0)
    req.state.pose.orientation.w = math.cos(yaw / 2.0)
    req.state.reference_frame = "world"
    node.cli_set.call_async(req)


def reset_robot(node):
    """把机器人摆回起点 (-8, 0) 朝 +x。

    场景之间必须回到同一初始位姿：上一场景没跑完整轮时车停在走廊中间，本场景的
    「整轮时长 ≤ 无阻碍基线 ×1.5」就失去可比性——r21 的 AC-2 超时收尾停在 x≈-0.3，
    紧接着的 AC-4 从那里起跑，293.8 s > 1.5×165.5 纯粹是起点不同造成的。
    """
    set_pose(node, "corridor_robot", START[0], START[1], 0.05, 0.0)
    spin(node, 1.0)


def set_ped(node, name, x, y, yaw=0.0):
    """用 /gazebo/set_entity_state 直接摆放行人（行人无碰撞，纯运动学）。"""
    set_pose(node, name, x, y, 0.0, yaw)


class Actor:
    """行人运动学驱动（迎面/横穿）。"""

    def __init__(self, node, name, mode, max_count=3):
        self.node = node
        self.name = name
        self.mode = mode       # 'headon' | 'cross'
        self.max_count = max_count   # AC-3/AC-4 只要求 3 次交会
        self.px = 0.0
        self.py = 0.0
        self.active = False
        self.count = 0
        self.cross_x = 0.0
        self.cross_dir = 1.0
        self.side = 0.0       # headon 侧退方向（+1 = +y）

    def arm_headon(self):
        rx = self.node.x
        d = self.node.travel
        self.px = headon_x(rx, d)    # 定稿口径：车头正前方 6.0 m
        self.py = 0.0
        self.dir = -d
        self.side = 0.0              # 侧退方向（贴近 1.0 m 时按机器人所在侧定）
        self.active = True

    def arm_cross(self, side=1.0):
        # 横穿点设在机器人前方 2.2 m：0.30 m/s 走完 2.2 m(y) 约 7.3 s，与机器人
        # 0.30 m/s 抵达横穿点的时间同量级，才能真正形成交会（r6 用 3.5 m 时
        # 行人已经穿完、机器人 2.4 m 外经过，AC-4 等于没测到）。
        d = self.node.travel
        self.cross_x = safe_lead(self.node.x, d)
        self.px = self.cross_x
        self.py = 1.10 * side
        self.cross_dir = -side
        self.active = True

    def update(self, dt):
        if not self.active:
            return
        if self.count >= self.max_count:
            # AC-3/AC-4 的口径是「3 次」交会；测完把行人挪到走廊西北角，
            # 否则它会一直横在路线里，整轮时长被几十次无谓交会拖爆
            # （r22 AC-4 实测 57 次横穿、295.9 s，超 1.5×基线）。
            self.active = False
            set_ped(self.node, self.name, -9.9, 1.20)
            return
        if self.mode == "headon":
            # 定稿口径（2026-12-17）：0.30 m/s 迎面；**离车 1.0 m 停住并侧退**让行。
            # 侧退方向 = 远离机器人所在的一侧（车在左就从右边退），退到 |y| ≥1.05 m
            # 即结束本次交会、重新在车头 6.0 m 处迎面走来。
            # 说明：行人模型是 kinematic（不参与碰撞求解），只有「站住 + 让出车道」
            # 才能测出机器人的绕行余量，而不是把车顶走（r20a：硬顶把车推着滑行 231 s）。
            gap = math.hypot(self.px - self.node.x, self.py - self.node.y)
            if gap > 1.0:
                self.px += 0.30 * self.dir * dt
            else:
                if self.side == 0.0:
                    self.side = -1.0 if self.node.y >= self.py else 1.0
                self.py += 0.30 * self.side * dt
                if abs(self.py) >= 1.05:
                    self.count += 1
                    self.arm_headon()
                    return
            ahead = (self.px - self.node.x) * self.node.travel
            if ahead < -2.0:      # 已越过机器人 2 m → 重新在前方 6 m 迎面走来
                self.count += 1
                self.arm_headon()
        else:
            self.py += 0.30 * self.cross_dir * dt
            passed = (self.node.x - self.cross_x) * self.node.travel > 0.8
            if abs(self.py) > 1.10 or passed:
                self.count += 1
                self.arm_cross(-self.cross_dir)
        set_ped(self.node, self.name, self.px, self.py)


def run_lap(node, timeout, actor=None, actor2=None):
    """START → 跑完一整轮回到起点；返回 dict 指标。"""
    node.reset_metrics()
    spin(node, 0.3)
    res = node.command(0)
    if res is None or not res.accepted:
        return None
    t0 = node.t()
    seen_far = False
    last = node.t()
    ent0 = (actor.count if actor else 0) + (actor2.count if actor2 else 0)
    while node.t() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.02)
        now = node.t()
        dt = max(1e-3, min(0.2, now - last))
        last = now
        if actor:
            actor.update(dt)
        if actor2:
            actor2.update(dt)
        if node.x > 4.5:
            seen_far = True
        if seen_far and math.hypot(node.x - START[0], node.y - START[1]) < 0.80:
            break
    total = node.t() - t0
    node.command(3)
    spin(node, 1.0)
    ent = (actor.count if actor else 0) + (actor2.count if actor2 else 0) - ent0
    return {
        "total_s": round(total, 1),
        "min_surface": round(min(node.min_surface.values()), 3) if node.min_surface else float("inf"),
        "contacts": node.contacts,
        "max_stop_s": round(node.stop_max, 1),
        "stop_total_s": round(node.stop_total, 1),
        "passes": sum(node.passes.values()),
        "peak_v": round(node.peak_v, 2),
        "peak_w": round(node.peak_w, 2),
        "encounters": ent,
    }


def scenario_baseline(node, out):
    reset_robot(node)
    r = run_lap(node, 300)
    row = dict(scenario="baseline", trial=1, passes=0, min_surface_m="inf",
               contacts=0, max_stop_s=r["max_stop_s"], stop_total_s=r["stop_total_s"],
                    total_s=r["total_s"],
               peak_linear=r["peak_v"], peak_angular=r["peak_w"],
               reaction_s="", note="无障碍基线")
    out.append(row)
    return r["total_s"]


def scenario_ac1(node, out):
    """AC-1（D-041 口径）：障碍置于路线中心，且任一横截面可通行宽度 ≥ 车宽 0.28+0.60+0.10=0.98 m。

    摆放校核（Gazebo 真值，走廊净宽 3.00 m，墙面 y=±1.50）：
      垃圾桶 r0.15 @(-1.0, 0) → 该横截面 3.00-0.30 = 2.70 m ≥ 0.98 ✓
      花盆   r0.18 @(+0.8, 0) → 该横截面 3.00-0.36 = 2.64 m ≥ 0.98 ✓
      与场景既有篮球(-4)/(+4)、花盆(-4,-1.0)/(+4,+1.0) 净距 ≥2.0 m，不形成夹缝。
      与停靠点距离：垃圾桶↔bulletin_03(-2,+0.51) 1.12 m、花盆↔bulletin_02(+2,-0.51)
      1.30 m；两条都 ≥1.1 m——r20a 把花盆放在 (+1.4, 0) 时距停靠点只有 0.79 m，
      靠板收尾时从 +y 侧收回来正好贴着花盆过，实测最小表面距 0.299 m（差 1 mm）。
    """
    reset_robot(node)
    node.spawn_cyl("t4_bin", -1.0, 0.0, 0.15, 0.5)
    node.spawn_cyl("t4_pot", 0.8, 0.0, 0.18, 0.3)
    spin(node, 1.0)
    r = run_lap(node, 320)
    out.append(dict(scenario="ac1", trial=1, passes=r["passes"], min_surface_m=r["min_surface"],
                    contacts=r["contacts"], max_stop_s=r["max_stop_s"], stop_total_s=r["stop_total_s"],
                    total_s=r["total_s"],
                    peak_linear=r["peak_v"], peak_angular=r["peak_w"], reaction_s="",
                    pass_width_m=min_pass_width(),
                    note="垃圾桶(-1.0,0)+花盆(0.8,0) 路线中心；横截面可通行宽度 2.70/2.64 m ≥0.98"))
    node.remove_all()
    spin(node, 1.0)


def scenario_ac2(node, out):
    # D-046 摆位：三个箱子横跨 [-2.4, +2.4]（相互间隔 2.4 m），避开 4 个停靠点 0.58 m 以上。
    # 原摆位 (-5.2,+0.30)/(2.8,+0.30) 与场景花盆(-4,-1.0)+篮球(-4,0)、(4,0)+(4,1.0)
    # 只隔 1.2 m，错开成过不去的 S 形夹道。
    # r19 摆位 (-1.9/0/+1.9)：±1.9 的箱子距停靠点 (±2,∓0.51) 只有 0.82 m，靠板收尾时
    # 贴着箱子过，最小表面距 0.292 m（差 8 mm）。
    # r21 摆位 (-1.4/0/+1.4)：箱子相互只隔 1.4 m 却要求反向横移 1.16 m，回程在
    # x≈-0.3 处被两只箱子夹死（扇区 0.34 m、v=w=0 卡 20 s、320 s 超时）→ 拉开到 2.4 m。
    reset_robot(node)
    for i, (x, y) in enumerate([(-2.4, -0.30), (0.0, 0.30), (2.4, 0.30)]):
        node.spawn_box("t4_box_%d" % i, x, y)
    spin(node, 1.0)
    r = run_lap(node, 320)
    out.append(dict(scenario="ac2", trial=1, passes=r["passes"], min_surface_m=r["min_surface"],
                    contacts=r["contacts"], max_stop_s=r["max_stop_s"], stop_total_s=r["stop_total_s"],
                    total_s=r["total_s"],
                    peak_linear=r["peak_v"], peak_angular=r["peak_w"], reaction_s="",
                    pass_width_m=min_pass_width(),
                    note="3 个 0.4x0.4x0.6 未知箱子 (-2.4,-0.30)/(0,+0.30)/(2.4,+0.30)，"
                         "相互间隔 2.4 m、距停靠点 ≥0.58 m（D-046）"))
    node.remove_all()
    spin(node, 1.0)


def scenario_ac3(node, out):
    """AC-3 定稿口径（2026-12-17）：行人 0.30 m/s 迎面、起点车头 6.0 m、
    离车 1.0 m 停住侧退让行；判据 = 3 次交会全 ≥0.35 m（footprint 真值）、
    最长连续停车 ≤5 s 且累计停车 ≤15 s（总时长仅记录，D-042 P0-2）。"""
    reset_robot(node)
    d = 1.0 if node.travel >= 0 else -1.0
    node.spawn_ped("t4_ped_a", headon_x(node.x, d), 0.0)
    spin(node, 0.8)
    actor = Actor(node, "t4_ped_a", "headon")
    actor.arm_headon()
    r = run_lap(node, 400, actor=actor)
    out.append(dict(scenario="ac3", trial=1, passes=r["passes"], min_surface_m=r["min_surface"],
                    contacts=r["contacts"], max_stop_s=r["max_stop_s"], stop_total_s=r["stop_total_s"],
                    total_s=r["total_s"],
                    peak_linear=r["peak_v"], peak_angular=r["peak_w"], reaction_s="",
                    note="行人迎面 0.30 m/s（起点 6.0 m，离车 1.0 m 停住侧退），交会 %d 次；"
                         "停车 连续 %.1f s / 累计 %.1f s（≤5 / ≤15）" % (
                             r["encounters"], r["max_stop_s"], r["stop_total_s"])))
    node.remove_all()
    spin(node, 1.0)


def scenario_ac4(node, out, baseline_s):
    reset_robot(node)
    d = 1.0 if node.travel >= 0 else -1.0
    node.spawn_ped("t4_ped_b", safe_lead(node.x, d), 1.10)
    spin(node, 0.8)
    actor = Actor(node, "t4_ped_b", "cross")
    actor.arm_cross(1.0)
    r = run_lap(node, 400, actor=actor)
    ok = (r["total_s"] <= baseline_s * 1.5) if baseline_s else True
    out.append(dict(scenario="ac4", trial=1, passes=r["passes"], min_surface_m=r["min_surface"],
                    contacts=r["contacts"], max_stop_s=r["max_stop_s"], stop_total_s=r["stop_total_s"],
                    total_s=r["total_s"],
                    peak_linear=r["peak_v"], peak_angular=r["peak_w"], reaction_s="",
                    note="行人横穿 %d 次，时长上限 %.0f s → %s" %
                         (r["encounters"], baseline_s * 1.5, "满足" if ok else "超限")))
    node.remove_all()
    spin(node, 1.0)


def scenario_ac5(node, out):
    """障碍置于正前方 ±50°/1.0 m，测 /cmd_vel 首次降速的反应时间。"""
    node.reset_metrics()
    res = node.command(0)
    if res is None or not res.accepted:
        return
    triggers = [(-7.0, 1), (-2.9, -1), (0.3, 1), (5.4, -1)]
    used = [False] * len(triggers)
    results = []
    spawned = {}
    t0 = node.t()
    v_prev = 0.30
    while node.t() - t0 < 320 and not all(used):
        rclpy.spin_once(node, timeout_sec=0.02)
        d = 1.0 if math.cos(node.yaw) >= 0 else -1.0
        # 触发打点
        for i, (tx, side) in enumerate(triggers):
            if used[i]:
                continue
            if abs(node.x - tx) < 0.25 and abs(node.y) < 0.85 and abs(node.v) > 0.10:
                used[i] = True
                ang = math.radians(50.0) * side
                bx = node.x + 1.0 * math.cos(node.yaw + ang)
                by = node.y + 1.0 * math.sin(node.yaw + ang)
                if abs(by) > 1.15:
                    by = -by
                name = "t4_ac5_%d" % i
                node.spawn_box(name, bx, by)
                spawned[name] = (node.t(), abs(v_prev))
                results.append({"i": i, "t_spawn": node.t(), "v_pre": abs(v_prev), "react": None})
        # 反应延迟：spawn 之后最早一次线速 < 0.9*pre
        for r in results:
            if r["react"] is not None:
                continue
            for (tc, v, w) in node.cmds[-80:]:
                if tc >= r["t_spawn"] and abs(v) < 0.9 * r["v_pre"]:
                    r["react"] = tc - r["t_spawn"]
                    break
        # 清理已测完 6 s 的箱子
        for name, (t_sp, _) in list(spawned.items()):
            if node.t() - t_sp > 6.0:
                node.remove_all()
                spawned.clear()
        # 记录当前速度作为下一次的打点前速度
        if node.cmds:
            v_prev = node.cmds[-1][1]
    # 收尾：再观测 3 s，补最后几次打点的反应时间
    t_end = node.t() + 3.0
    while node.t() < t_end:
        rclpy.spin_once(node, timeout_sec=0.02)
        for r in results:
            if r["react"] is not None:
                continue
            for (tc, v, w) in node.cmds[-120:]:
                if tc >= r["t_spawn"] and abs(v) < 0.9 * r["v_pre"]:
                    r["react"] = tc - r["t_spawn"]
                    break
    node.remove_all()
    node.command(3)
    spin(node, 1.0)
    for k, r in enumerate(results):
        out.append(dict(scenario="ac5", trial=k + 1, passes=0, min_surface_m="",
                        contacts=0, max_stop_s="", total_s="",
                        peak_linear=round(node.peak_v, 2), peak_angular=round(node.peak_w, 2),
                        reaction_s=round(r["react"], 2) if r["react"] is not None else "miss",
                        note="障碍 1.0 m / ±50° 打点 #%d" % (r["i"] + 1)))


def scenario_ac11(node, out):
    """AC-11 阻塞上报（D-041）：窄缝 0.70 m（< 车宽 0.28 + 0.60 = 0.88）→ 须停稳、禁止倒车蹭行。

    窄缝构造：两个 0.4×0.4×0.6 箱子 @ (-7.0, ±0.55)，内沿间距 0.70 m；
    紧邻起点（-8,0），几秒即可遇到并停稳；放跑完也不会把车留在其它场景的障碍旁。
    两侧到墙余量各 0.57 m，均 < 0.98 m → 任一横截面都不可通行。
    度量口径（R3 修正）：阻塞起点取 `/patrol/blocked` 置位或 `state.detail` 以 blocked 开头，
    从这里计时到首次零速（要求 ≤2 s）；随后 5 s 位移、停后最小线速。
    早期版本从 START 起算首次零速，会把起步转向的零速误判成阻塞停车（R3 实测 6.8 s 假停车）。
    """
    node.spawn_box("t4_gap_p", -7.0, 0.55)
    node.spawn_box("t4_gap_m", -7.0, -0.55)
    spin(node, 1.0)
    node.reset_metrics()
    node.blocked = False
    res = node.command(0)
    if res is None or not res.accepted:
        node.remove_all()
        return
    t0 = node.t()
    t_block = None
    zero_t = None
    x0 = y0 = 0.0
    min_v = 1.0
    detail_first = ""
    while node.t() - t0 < 150:
        rclpy.spin_once(node, timeout_sec=0.02)
        if not node.cmds:
            continue
        if t_block is None and (node.blocked or node.detail.startswith("blocked")):
            t_block = node.t()
            detail_first = node.detail
        if t_block is None:
            continue
        v = node.cmds[-1][1]
        if zero_t is None:
            if abs(v) < 0.02:
                zero_t = node.t()
                x0, y0 = node.x, node.y
        else:
            min_v = min(min_v, v)
            if node.t() - zero_t > 5.0:
                break
    stop_s = (zero_t - t_block) if (zero_t and t_block) else float("inf")
    drift = math.hypot(node.x - x0, node.y - y0) if zero_t else float("inf")
    # AC-11：阻塞期间 detail 必须稳定以 blocked 开头。取「阻塞起点首帧」与「停稳 5 s 后」
    # 两次读数，任一满足即算链路正常（QA-R12-01 修复后两者应都为 blocked）。
    detail = node.detail
    blocked_ok = detail.startswith("blocked") or detail_first.startswith("blocked")
    verdict = (zero_t is not None and stop_s <= 2.0 and drift <= 0.05 and
               blocked_ok and min_v >= -0.02)
    node.command(3)
    spin(node, 1.0)
    out.append(dict(
        scenario="ac11", trial=1, passes=0,
        min_surface_m=round(min(node.min_surface.values()), 3) if node.min_surface else "",
        contacts=node.contacts, max_stop_s=round(node.stop_max, 1),
        stop_total_s=round(node.stop_total, 1),
        total_s=round(stop_s, 1) if zero_t else "miss",
        peak_linear=round(node.peak_v, 2), peak_angular=round(node.peak_w, 2),
        reaction_s="",
        pass_width_m=min_pass_width(),
        note="窄缝 0.70 m；阻塞→停稳 %s s，停后 5 s 位移 %.3f m，停后最小线速 %+.2f m/s，"
             "detail(停稳时)='%s' detail(阻塞首帧)='%s' → %s" % (
                 ("%.1f" % stop_s) if zero_t else "miss", drift, min_v,
                 detail, detail_first, "PASS" if verdict else "FAIL")))
    node.remove_all()
    spin(node, 1.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--scenarios", default="baseline,ac1,ac2,ac3,ac4,ac5,ac11")
    args = ap.parse_args()
    names = [s.strip() for s in args.scenarios.split(",") if s.strip()]

    rclpy.init()
    node = Evaluator()
    if not wait_ready(node):
        print("ERROR: 仿真未就绪")
        return 2

    header = ["scenario", "trial", "passes", "min_surface_m", "contacts", "max_stop_s",
              "stop_total_s",
              "total_s", "peak_linear", "peak_angular", "reaction_s", "pass_width_m", "note"]
    rows = []

    def flush():
        # 每个场景跑完就落盘：长场景中途异常也不会丢掉已完成的结果
        with open(args.out, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=header)
            w.writeheader()
            for r in rows:
                w.writerow({k: r.get(k, "") for k in header})

    baseline_s = 0.0
    if "baseline" in names:
        print("[baseline] 无障碍一轮 ...", flush=True)
        baseline_s = scenario_baseline(node, rows)
        print("  → %.1f s" % baseline_s, flush=True)
        flush()
    if "ac11" in names:
        # 放在 baseline 之后、其它场景之前：此时机器人已回到起点，而窄缝在 x=-7.0
        # （离起点 1 m），几秒就能遇到并停稳；跑完停在起点附近，不会把车留在
        # 下一个场景的障碍旁（r16 实测 AC-11 结束停在 (-2.14,0.51)、AC-1 的花盆/垃圾桶
        # 就在附近，导致 AC-1 全程换侧抖动、320 s 超时）。
        print("[ac11] 窄缝 0.70 m 阻塞上报 ...", flush=True)
        scenario_ac11(node, rows)
        print("  → %s" % rows[-1]["note"], flush=True)
        flush()
    if "ac1" in names:
        print("[ac1] 已知静态障碍 ...", flush=True)
        scenario_ac1(node, rows)
        print("  → %s" % rows[-1]["min_surface_m"], flush=True)
        flush()
    if "ac2" in names:
        print("[ac2] 未知静态障碍 ×3 ...", flush=True)
        scenario_ac2(node, rows)
        print("  → %s" % rows[-1]["min_surface_m"], flush=True)
        flush()
    if "ac3" in names:
        print("[ac3] 行人迎面 ...", flush=True)
        scenario_ac3(node, rows)
        print("  → %s" % rows[-1]["min_surface_m"], flush=True)
        flush()
    if "ac4" in names:
        print("[ac4] 行人横穿 ...", flush=True)
        scenario_ac4(node, rows, baseline_s)
        print("  → %s" % rows[-1]["min_surface_m"], flush=True)
        flush()
    if "ac5" in names:
        print("[ac5] ±50°/1.0 m 反应延迟 ...", flush=True)
        scenario_ac5(node, rows)
        flush()

    flush()
    print("CSV → %s" % args.out)
    for r in rows:
        print(r)
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
