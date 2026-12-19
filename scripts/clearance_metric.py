# -*- coding: utf-8 -*-
"""T-0004 真值测量标准（DEV / QA 共用，唯一口径）。

用途：给定机器人位姿与障碍真值位姿，算「机器人 footprint 到障碍实际表面」的最短距离。
所有 AC 判定（最小表面距 / 让行余量）一律以本模块为准；`t0004_eval.py` 与
`measure_clearance.py` 都 import 本模块，避免两套算法各算一套数。

footprint 取值（`corridor_description/urdf/corridor_robot.xacro`）：
  * 底盘 base_link：圆柱 r=0.12（base_radius），高 0.10（与平面无关）
  * 左右轮：中心 y=±0.12（wheel_separation=0.24）、沿 y 厚 0.02、轮半径 0.033
    → 外沿 y=±0.13。为不把几何搞复杂，轮子按「半径 0.033 的圆、圆心在 (0,±0.12)」
    参与计算（外沿 0.153 > 实际 0.130，**偏保守**，只会让 d_min 更小，不会美化结果）
  * 万向球 caster：x=±0.09、r=0.008，完全落在底盘圆内，忽略

障碍形状（世界系，均按 SDF 真值）：
  * cyl：半径 r
  * box：半长 hx、半宽 hy（世界系轴对齐；评测脚本生成的箱子/行人都是轴对齐）

距离定义：两个刚体表面之间的最短距离；穿透时为负值（其绝对值为穿透深度估计）。
"""

import math

# ---- footprint：3 个圆的并集（见模块 docstring 的说明）----
FOOTPRINT_CIRCLES = (
    (0.0, 0.0, 0.12),      # 底盘
    (0.0, 0.12, 0.033),    # 左轮（轮心距 0.24）
    (0.0, -0.12, 0.033),   # 右轮
)


def _pt_box(px, py, hx, hy):
    """点到轴对齐矩形的有符号距离（矩形内为负）。"""
    ex = abs(px) - hx
    ey = abs(py) - hy
    if ex <= 0.0 and ey <= 0.0:
        return -min(-ex, -ey)   # 内部：取到最近边的负距离
    return math.hypot(max(ex, 0.0), max(ey, 0.0))


def _circle_to_obs(rx, ry, r, kind, params, ox, oy):
    dx = rx - ox
    dy = ry - oy
    if kind == "cyl":
        return math.hypot(dx, dy) - params["r"] - r
    return _pt_box(dx, dy, params["hx"], params["hy"]) - r


def footprint_distance(kind, params, rx, ry, ryaw, ox, oy):
    """机器人 footprint 到障碍表面的最短距离（米，穿透为负）。

    Args:
        kind: "cyl"（半径 params["r"]）或 "box"（半长宽 params["hx"]/params["hy"]）
        rx, ry, ryaw: 机器人位姿（世界系）
        ox, oy: 障碍中心（世界系）
    """
    c, s = math.cos(ryaw), math.sin(ryaw)
    best = float("inf")
    for (fx, fy, fr) in FOOTPRINT_CIRCLES:
        # 圆在车体系 (fx, fy) → 世界系
        wx = rx + c * fx - s * fy
        wy = ry + s * fx + c * fy
        best = min(best, _circle_to_obs(wx, wy, fr, kind, params, ox, oy))
    return best


def pass_ok(d_min, target=0.35):
    """让行余量判据：按用户 2026-12-17 定稿，≥0.35 m 才算合格，0.250~0.300 一律 FAIL。"""
    return d_min is not None and d_min >= target


# 世界资产（`corridor_gazebo/worlds/corridor.world` 真值），供测量脚本按名字识别形状
WORLD_SHAPES = {
    "trash_bin_0": ("cyl", {"r": 0.15}),
    "trash_bin_1": ("cyl", {"r": 0.15}),
    "plant_pot_0": ("cyl", {"r": 0.18}),
    "plant_pot_1": ("cyl", {"r": 0.18}),
    "basketball_0": ("cyl", {"r": 0.12}),
    "basketball_1": ("cyl", {"r": 0.12}),
}

# 评测脚本动态生成的障碍（名字前缀 → 形状）
SPAWN_SHAPES = {
    "t4_bin": ("cyl", {"r": 0.15}),
    "t4_pot": ("cyl", {"r": 0.18}),
    "t4_box": ("box", {"hx": 0.2, "hy": 0.2}),
    "t4_gap": ("box", {"hx": 0.2, "hy": 0.2}),
    "t4_ac5": ("box", {"hx": 0.2, "hy": 0.2}),
    "t4_ped": ("box", {"hx": 0.2, "hy": 0.125}),
}

# 不参与距离统计的模型（墙体/展板/窗/地面/标识/纯视觉行人/机器人本体）
IGNORE_PREFIX = (
    "ground_plane", "bulletin_", "window_", "direction_sign", "safety_line",
    "pedestrian_", "corridor_robot", "t4_shadow",
)


def shape_of(name):
    """按模型名返回 (kind, params)；未知模型返回 None（不计入 d_min，由调用方打印警告）。"""
    if name in WORLD_SHAPES:
        return WORLD_SHAPES[name]
    for prefix, shape in SPAWN_SHAPES.items():
        if name.startswith(prefix):
            return shape
    return None


def ignored(name):
    return any(name.startswith(p) for p in IGNORE_PREFIX)
