# TASKS · 任务看板（题目18 校园走廊公告栏多模态感知与内容识别）

> **状态：AC 已冻结（G2，用户 2026-11-20，见 D-007）；QA-R4（2026-12-07）判定通过（12 PASS / 0 FAIL），G7 已完成，待 G8 收口。**
> 冻结后只有主控或用户可改 AC，改动写入 `docs/DECISIONS.md`。
> 遵循 WORKFLOW：一次只推进一个可运行阶段，到 G8 立即停止等用户确认。
> Windows 侧项目目录只放文档：`d:\Trae\校园走廊公告栏多模态感知与内容识别\`
> WSL 侧代码：`<ws>/src/corridor_*/`（工作空间 `/home/wyf/corridor_bulletin_ws`，D-002 已确认）

状态定义：BACKLOG → READY → DOING → REVIEW → DONE（异常 BLOCKED）

---

## 0. 阶段划分一览

| 任务 | 阶段目标 | 主责 | 前置 | 状态 |
| --- | --- | --- | --- | --- |
| T-0001 | 走廊场景 + 机器人平台可跑（场景、四类传感器、TF、RViz 基础显示） | DEV | — | PASS（2026-12-14 用户 G8 收口） |
| T-0002 | 多模态时间同步 + 公告栏区域检测输出 | DEV | T-0001 PASS | PASS（RQ 判 2026-12-17，D-042；QA-R7 8/8；G7 OPS 复现并入 T-0006） |
| T-0003 | 公告内容识别 + 世界坐标标记 | — | T-0002 PASS | **CANCELLED（2026-12-17 用户决议，D-044）**：不实现；AC-8b 随之作废，网页"巡检结果"区保持空并标注未实现 |
| T-0004 | 纯激光反应式避让（静态 + 动态行人） | DEV | T-0002 PASS | **PASS（2026-12-17 用户 G8 收口；QA-R13 10 PASS / 0 FAIL，AC-6 按 D-054 只计 AC-1~AC-4 → 全 11 条通过）**：AC-1 0.497/226.0 s、AC-2 0.414/232.1 s、AC-3 0.547、AC-4 0.569、AC-5 0.10~0.20 s、AC-8 4/4 停靠 + 11.86/99.79 Hz + 急停 0.00 s、AC-11 detail 正常、AC-9 与 DEV 一致；证据 `reports/QA-R13.md`、`docs/evidence/t0004/` |
| T-0005 | 记录（rosbag + 结构化日志）+ 轨迹显示收口 | DEV | T-0004 PASS | **REVIEW（QA-R14 4/4 PASS；OPS G7 2026-12-17 通过；待 G8 收口）**。见 `reports/QA-R14.md`、`docs/ENV.md` §9.3 |
| T-0006 | 干净环境复现 + 一键启动交付 | OPS | T-0005 PASS | BACKLOG |
| T-0007 | 巡检控制面（服务/状态机/看门狗/急停/网页接入） | DEV | 无（可与 T-0003/T-0004 并行；START 真正生效依赖 T-0004） | PASS（2026-12-14 用户 G8 收口） |
| T-0008 | SLAM 建图 + Nav2 点位导航（看板自设路径点、最短路径到达，替代固定航点巡检） | DEV | T-0001 PASS / T-0007 PASS | PASS（2026-12-17 用户 G8 收口，D-042；README 两个入口用法已补，见项目根 `README.md`） |

每张卡的走向：RQ 出卡（G1）→ 主控冻结（G2）→ DEV 实现（G4）→ QA 逐条判（G6）→ OPS 复现（G7）→ 主控停下等用户（G8）。

## 当前待办（RQ 2026-12-17，用户授权 RQ 直接裁决 · D-042）

| 序 | 问题 | 我的决定 | DEV 动作 | 判定 |
| --- | --- | --- | --- | --- |
| P0-1 | T-0004 AC-3 行人交会通过距离 **0.282 m**（差 18 mm） | **不放宽** 0.30 m，安全距是硬线，属让行侧偏不足，用调参解决；**2026-12-17 追加（D-052）：让行余量目标设 ≥0.35 m，0.250~0.300 一律 FAIL、无容差** | 实测表面距按 footprint 真值口径；行人定稿 0.30 m/s 迎面、起点 6 m、离车 1.0 m 停住侧退；eval 补「累计停车」列 | 3 次**全** ≥0.35 m（QA-R13：AC-3 **0.547 m**，3 次交会 → 过） |
| P0-2 | T-0004 AC-3 总时长 **265.9 s** > 上限 250.35 s | **改判据（用户 2026-12-17 已确认）**：行人场景不再用"总时长 ≤1.5×基线"判 FAIL，改判"连续停车 ≤5 s 且**累计停车 ≤15 s**"，总时长降为记录项（避免惩罚安全让行） | eval 脚本增「累计停车」列并改读该列 | 两列停车指标达标即过 |
| P0-3 | AC-3 的"让行横距 0.80/1.20 m"两条口径互斥 | **择一**：唯一口径是"车体到行人表面 ≥0.30 m"；作废 0.80 / 1.20 m 横距要求 | 删除该值断言 | 只看 0.30 m + 停车时长 |
| P0-4 | 机器人绕障后**脱离中心线**（网页轨迹可见下弯约 0.5 m 且不回正）；当前 AC 无"贴线"判据，因此不会判 FAIL | **先分辨根因再修**：①同轮取 `/odom` 与 Gazebo 真值，算位置差与航向差——60 s 内位置差 >0.15 m 或航向差 >5° 判为**定位问题**（走 SLAM/AMCL 或 odom 标定），否则判为**控制问题**；②控制侧要求加横向误差反馈、绕行结束吸附最近路径点、收小 lookahead | 先交定位/控制二选一的 60 s 对照数据，再按结论改 | **新增 AC-12**（见 T-0004 卡）：非避让段横向偏差 P95 ≤0.10 m 且最大 ≤**0.30 m**（用户 2026-12-17 放宽）；绕行结束 3 s 内回到 ≤0.15 m；航向与路径切线夹角 P95 ≤8°；`/odom` 与真值位置差 60 s 内 ≤0.15 m |
| P1-4 | T-0002 停在 REVIEW | **判 PASS**（QA-R7 8/8，无 FAIL）；G7 OPS 复现并入 T-0006 一次性做 | 无 | — |
| P1-5 | ~~T-0003 未开工~~ | **已取消**（用户 2026-12-17，D-044），不再派工 | 无 | — |
| P1-6 | T-0004 AC-8 缺"识别输出关联"证据 | **AC-8b 作废**（随 T-0003 取消，D-044）；AC-8 只剩停靠到达 + 频率 + 急停三项 | **已交**：`bash scripts/run_t0004_ac8_probe.sh` 一轮——停靠 4/4、`/scan` 11.31 Hz、`/odom` 92.06 Hz、急停归零 0.00 s，见 DEV_SELFTEST R9 | — |
| P2-7 | T-0008 停在 REVIEW（待 G8） | **PASS（用户 2026-12-17 已确认）**；要求在 README 写明"SLAM/Nav2 导航"与"航点巡检"两个入口如何选 | **已补**：新建项目根 `README.md`，3 行写清 `mode:=nav` / `mode:=patrol` 互斥与 headless 组合 | — |
| P2-8 | T-0005 未启动 | T-0004 AC-3 收口后立即开工，避免二次返工 | **已开工并自测通过**：rosbag（9 话题）+ 结构化日志（10 Hz）+ 轨迹收口（10 Hz 抽稀、整轮可见），一条命令 `bash scripts/run_t0005_record.sh` 复跑 | — |
| P2-9 | T-0006 未启动 | T-0005 PASS 后开工（OPS 负责），包含 T-0002 的 G7 复现 | 干净环境复现 + 一键启动 | — |
| P2-10 | AC-6 口径（含/不含 AC-11 窄缝轮）+ T-0005 的 AC 未冻结 | **用户 2026-12-17 裁决（D-054）**：AC-6 只计 AC-1~AC-4；T-0005 AC-1~AC-4 按现状冻结 | 已按裁决改卡：T-0004 转 **PASS**、T-0005 转 **REVIEW**（待 QA） | 已生效 |

**2026-12-17 收口**：P0-1~P2-8 已全部落地（T-0004 转 PASS，AC-6 按 D-054 只计 AC-1~AC-4；T-0005 AC 冻结、转 REVIEW 待 QA；T-0008 README 已补）。**唯一未开工的是 P2-9（T-0006，OPS）**，前置「T-0005 PASS / T-0004 PASS」中 T-0005 待 QA 复判。

---

## T-0001 · 阶段 1 走廊场景与机器人平台

- **任务编号**：T-0001
- **当前负责人**：DEV（已开工）
- **AC 状态**：已冻结（G2，用户 2026-11-20 确认；RQ 2026-11-17 起草）
- **目标**：一条命令在 Gazebo Classic 里起一条 20 m 校园走廊 + 差速机器人（2D 雷达 / 彩色相机 / 深度相机 / 里程计），四类传感器话题全部有数据、TF 链完整，RViz2 能显示机器人模型、雷达扫描、相机画面与轨迹。
- **用户会看到什么**：Gazebo 打开一条走廊，两侧有公告栏、垃圾桶、花盆、窗户、地面安全标线、指示标识，1~2 个简易人形在走廊里往返；RViz2 里同时能看到机器人模型、雷达扫描线、彩色画面和走过的轨迹。
- **输入**：本卡 AC、`docs/INTERFACES.md`、`TEAM.md` 第 8.1 节技术约束。
- **允许改动路径（WSL）**：`<ws>/src/corridor_*/` 下的 `package.xml`、`CMakeLists.txt`、`src/`、`include/`、`launch/`、`config/`、`rviz/`、`urdf/`、`worlds/`、`models/`。
  Windows 侧只允许 `docs/`（RQ）、`reports/`（QA）。
- **不做范围**：不写任何识别、定位、避让算法；不做 SLAM / 建图 / 导航栈 / Nav2；不做真实机器人；不装 `pcl-ros` / OCR 依赖；不修改旧工作空间任何包。

### 验收矩阵（12 条）

| 编号 | 验收条款 | 验证方式 | 证据类型 | 结论 |
| --- | --- | --- | --- | --- |
| AC-1 | `ros2 launch corridor_bringup corridor.launch.py` 能加载走廊场景，Gazebo 不退出、启动日志无 error；`ros2 topic hz /clock` ≥ 20 Hz。入口名已冻结（D-016），见 `docs/INTERFACES.md` §7 | 启动一次并观察 60 s | 命令与输出 + 截图 | PASS（新命令实测 `/clock` 48.73 Hz、0 ERROR、Gazebo 存活 >2 min） |
| AC-2 | 物体齐全且尺寸合规：走廊 长 20 m × 宽 3 m × 墙高 3 m（±0.2 m）；公告栏 4 块，单块 1.2 m × 0.9 m、下沿离地 1.0 m（±0.05 m）；垃圾桶 2 个；花盆 2 个；窗户 4 处；地面安全标线 ≥ 1 条；指示标识 2 处；含墙体与地面 | `ros2 service call /gazebo/get_world_properties` 取模型名与位姿，逐项比对 | 命令输出 + 截图 | PASS（24 模型尺寸合规；窗户移至 y=±1.49，4 扇正对取图浅蓝占比 34.8%~36.0%，可见） |
| AC-3 | 4 块公告栏使用 4 种互不相同的纹理（内容与主色都不同）；机器人停在任一块正前方 2.0 m、相机正对时，保存的彩色图中该公告栏横向像素宽度 ≥ 192 px（640 宽度的 30%）且内容肉眼可辨 | 固定机位 4 次取图并量宽度 | 截图 4 张 + 像素数值 | PASS（板宽 318 / 318 / 317 / 318 px，内容可读） |
| AC-4 | 1~2 个简易人形（box 组合，至少含躯干 + 头 + 两条腿），沿走廊纵向往返，单程位移 ≥ 5 m，速度 0.3~0.8 m/s；10 s 内 `/gazebo/model_states` 中该模型位置变化 ≥ 3 m | 采样 10 s 的模型位姿 | 命令输出 | PASS（10 s 位移 4.552 m，约 0.455 m/s） |
| AC-5 | 传感器规格与频率达标：`/scan` 360 点、量程 0.1~10 m、≥ 9 Hz；`/camera/color/image_raw` 640×480、≥ 14 Hz；`/camera/depth/image_raw` 640×480、≥ 14 Hz；`/camera/depth/points` 有有效点、≥ 5 Hz；`/odom` ≥ 20 Hz | 各话题 `ros2 topic hz` 连续 30 s | 命令输出 | PASS（11.63 / 16.00 / 17.10 / 17.73 / 97.50 Hz；点云有限点 75.6%） |
| AC-6 | TF 链完整：`map → odom → base_footprint → base_link → {laser_link, camera_link}` 全部可查；`tf2_echo camera_link laser_link` 连续 30 s 无 extrapolation 报错；`frame_id` 与 `INTERFACES.md` 冻结表逐字一致 | tf2 查询 + 名称比对 | 命令输出 + 配置位置（文件+行号） | PASS（9 段全可查，30 s extrapolation 0） |
| AC-7 | 相机内参一致：`/camera/color/camera_info` 的 K 与 `config/` 中配置的 fx/fy/cx/cy 逐值相等（误差 ≤ 0.5）；深度图与彩色图分辨率、视场一致 | 读取 camera_info + 核对配置 | 命令输出 + 代码位置 | PASS（K 与配置误差 ≤0.0003，彩色/深度均 640×480） |
| AC-8 | 无穿模、无悬空：垃圾桶 / 花盆彼此及与墙面间距 ≥ 0.3 m；公告栏后沿与墙面间隙 ≤ 0.02 m；所有物件落在地面上（z 误差 ≤ 0.01 m） | 位姿数值比对 + 双视角截图 | 截图 + 数值 | PASS（离墙 0.350/0.320 m；道具净距 ≥4.142 m；板后沿 0.000 m；落地 z=0） |
| AC-9 | RViz2 配置 `rviz/corridor.rviz` 一键加载后同时显示 5 项：RobotModel、LaserScan、Image（彩色）、TF、Path；无 "no transform" 类红字；扫描线与画面可见 | 加载配置并截图 | 截图 + 启动日志 | PASS（五项全勾选，Global Status Ok，扫描点与画面可见，无 no transform） |
| AC-10 | headless 可用：仅 `gzserver`（不开 GUI）+ 节点，`/scan`、`/odom` 正常发布 | 关 GUI 跑一次 | 命令输出 | PASS（headless 下 /scan 11.63 Hz、/odom 97.50 Hz） |
| AC-11 | 包名与构建：新包以 `corridor_` 前缀且不与旧工作空间同名；`colcon build` 0 error，`ros2 pkg list` 中本项目包全部可见 | 构建一次 + 包列表 | 命令输出 | PASS（4 包 finished，0 error） |
| AC-12 | 一键启动：`bash <ws>/scripts/start_corridor.sh` 一条命令起 Gazebo + 机器人节点 + RViz2；脚本内显式 `source /opt/ros/humble/setup.bash`（非交互 shell 不自动 source） | 干净终端执行一次 | 命令与输出 | PASS（干净环境 headless/GUI 均启动成功，0 ERROR） |

> AC-12 的脚本由 **OPS** 提供并维护，DEV 只交付对应的 `launch/` 文件；判定仍归 QA。
>
> **QA 回填（2026-12-07，QA-R4）**：判定依据 `reports/QA-R4.md`。**12 PASS / 0 FAIL，T-0001 通过，可进入 OPS 环境核对。**
> 本轮关键证据：AC-1 按 D-016 新命令实测 48.73 Hz、0 ERROR；AC-2 窗户移至 y=±1.49 后 4 扇正对取图可见（浅蓝占比 34.8%~36.0%）。
> 未关闭单：**0 张**（QA-R1-01 随 D-019 关闭；QA-R1-04 随 D-016 关闭；QA-R1-05 随 D-014 关闭；QA-R1-06 随 D-015/D-017 关闭；QA-R1-02/03 已在 R2 关闭）。
> 遗留观察（不阻塞）：深度帧率 14.33 Hz 余量偏小；D-011/D-012 仍为提案待主控确认；RViz 默认视角不含机器人整机。

### 人工确认项（交用户，不由 QA 代判）

- HN-1 走廊形态、比例、光照与材质，是否像"校园走廊"。
- HN-2 公告栏内容在相机画面中是否可读；4 块 / 4 类是否够用。
- HN-3 演示是否够用（走廊长度 20 m、行人 1~2 个、窗户 4 处是否要增减）。

### 风险

- R1 6.6 GiB 内存 + 软件渲染：相机不超过 640×480，少开 `<visualize>`，QA 不同时开多个 GUI。
- R2 仿真时钟：全部节点必须用 `use_sim_time:=true`，否则频率与对齐判定失真。
- R3 纹理精度受渲染限制：识别路线按"颜色 / 几何模板"设计，不依赖 OCR。
- R4 包名冲突：旧工作空间已有 12 个包，新包必须带 `corridor_` 前缀。
- R5 深度相机在同 sensor 下可能拖低彩色帧率：以 AC-5 实测为准，不达标就拆成两个 sensor。

### MVP 保护裁决

资源或进度冲突时按序保：① 走廊 + 4 块公告栏 + 雷达/彩色/深度/里程计都有数据；② TF 链完整；③ RViz 四类显示。
可砍项：窗户降到 2 处、行人降到 1 个、纹理改简化图（文字用粗体大号）。砍任何一项须用户确认，并记入 `DECISIONS.md`。

- **交付物**：功能包（`src/`）、world 与模型、`launch/`、`config/`、`rviz/`、自测记录（逐条对应 AC 编号）。
- **状态**：REVIEW（AC 已冻结 G2）；QA-R4（2026-12-07）判定：通过（12 PASS / 0 FAIL）；**OPS G7 环境核对完成（2026-12-07，通过）**，待主控 G8 收口
- **变更记录**：
  - 2026-11-17 RQ：起草 AC-1~AC-12。
  - 2026-12-07 RQ：裁决 QA-R1-04 —— AC-1 的实质是"场景能加载 + `/clock` ≥ 20 Hz + 0 ERROR"，launch 文件名不构成验收条款；实际交付入口 `corridor_bringup/launch/corridor.launch.py` 与 OPS 脚本 `start_corridor.sh` 内部调用一致，命令唯一可复制。故 AC-1 命令改为该入口，不要求 DEV 另建 `world.launch.py`；入口名同时冻结进 `INTERFACES.md` §7（D-016）。结论改回"待复验"，由 QA 按新命令重测后判 PASS/FAIL。
  - 2026-11-20 用户：G2 冻结 AC-1~AC-12 与 INTERFACES 基线，确认 D-002/D-003/D-005，授权 DEV 开工（见 docs/DECISIONS.md）。
  - 2026-12-07 QA：T-0001 R3 复验并回填结论列，10 PASS / 2 FAIL（AC-1、AC-2 未通过），未关闭单 3 张；详见 `reports/QA-R3.md`。
  - 2026-12-07 QA：T-0001 R4 复验——AC-1 按 D-016 新命令 PASS、AC-2 随 D-019 窗户修复 PASS，**12 PASS / 0 FAIL，T-0001 通过**，未关闭单 0；详见 `reports/QA-R4.md`。
  - 2026-12-07 OPS：**G7 环境核对完成**——删除 `build/ install/ log/` 从零构建（4 包 0 error）→ 干净终端（`env -i`，无 ROS 环境变量）一键启动 headless（`/clock` 49.88、`/scan` 11.89、`/odom` 99.88 Hz，14 节点，0 ERROR）→ GUI 全链路 + `capture_window.sh` 截图复现 → 脚本无工作空间硬编码、无密钥、`bags/logs` 在 ws 根、未引入 Docker/DB/Redis。`docs/ENV.md` 定稿为 R2；详见 `docs/ENV.md` §9。**OS 级全新环境复现（在空 `Ubuntu` 发行版从零装 ROS 2）需用户批准，归 T-0006 AC-1。**

---

## T-0002 · 阶段 2 多模态时间同步与公告栏区域检测

- **任务编号**：T-0002
- **当前负责人**：DEV（已开工）
- **AC 状态**：已冻结（G2，用户 2026-12-13 确认，见 D-027；RQ 2026-12-07 出卡）
- **前置条件**：T-0001 的 AC-1/AC-2 已由 QA-R4 判 PASS（12 PASS / 0 FAIL），前置满足。
- **目标**：在仿真时钟下把彩色 / 深度 / 雷达三路数据做近似时间同步，输出公告栏候选区域供 T-0003 识别；同步阈值 50 ms 已冻结（D-017）。
- **用户会看到什么**：RViz2 的彩色画面上出现贴合公告栏四边的检测框；终端按固定频率打出同步摘要（本帧 RGB/Depth 时间差、候选框数量）；超差帧在日志里有 `dropped` 记录。
- **输入**：`docs/INTERFACES.md` §0/§1/§2/§3/§4/§5、本卡 AC、`docs/DECISIONS.md` D-017、T-0001 已交付的相机/雷达话题。
- **允许改动路径（WSL）**：
  - 新建 `src/corridor_perception/**`
  - `src/corridor_bringup/launch/corridor.launch.py`（只允许**新增** perception 节点的 include/节点段，不得改既有行）
  - `src/corridor_bringup/config/corridor_params.yaml`（只允许新增 `sync.*` 键，不得改既有键值）
  - `docs/DEV_SELFTEST.md`、`docs/evidence/`
- **不做范围**：公告内容分类与 OCR（T-0003）；世界坐标标定与 Marker 发布（T-0003）；避让（T-0004）；rosbag / 结构化落盘（T-0005）；修改 `corridor_interfaces/msg/*.msg` 字段；修改 T-0001 的 world / urdf / 传感器 `update_rate`；新增冻结表外的话题。

### 验收矩阵（8 条，全部可一条命令或一次操作判定）

| 编号 | 验收条款 | 验证方式 | 证据类型 | 结论 |
| --- | --- | --- | --- | --- |
| AC-1 | `/perception/notice_detections` 可订阅，`ros2 interface show` 字段与 §2 冻结表逐项一致（名称/类型/顺序/单位注释）；连续 60 s 频率 ≥ 5 Hz | 一次 `interface show` + 60 s `topic hz` | 命令输出 | PASS（字段逐项一致；60 s **49.77 Hz**，发布者 1、RELIABLE） |
| AC-2 | 时间对齐：连续 60 s 内每帧配对的 `aligned_rgb_depth_dt_ms` 的 **P95 ≤ 50 ms**；超差帧不得静默丢弃，须有 `dropped` 标记且日志条数与超差帧数一致 | 解析运行记录 + 比对日志条数 | 命令输出 + 记录片段 | PASS（aligned 935 / dropped 69，逐条有 `state=dropped` 且与 summary 一致；P95 **50.000 ms**，D-030 压线判过） |
| AC-3 | 召回：机器人停在 4 块公告栏正前方 2.0 m（±0.1 m）、正对，各采样 10 次共 40 次；检测框与真值 IoU ≥ 0.5 计命中，召回 ≥ 90%（≥ 36/40） | 固定机位脚本采样 40 次 | 命令输出 + 统计表 | PASS（两轮均 **40/40**，召回 100%） |
| AC-4 | 误检：上述 40 帧中，每帧误检（`candidate_type=1` 但非公告栏目标）≤ 1 个，且 40 帧平均 ≤ 0.5 个；窗户与指示标识不计入误检（其 `candidate_type` 必须为 2） | 同 AC-3 的 40 帧标注比对 | 统计表 | PASS（fp 平均 **0.00** / 最大 **0**；正对窗户 82 帧：type1=0、type2=80） |
| AC-5 | 坐标与投影：每条消息 `header.frame_id` 与 §3 冻结值一致；用深度反投影得到的 3D 点落在机器人前方 0.5~4.0 m、高度 0.85~2.05 m 的比例 ≥ 90%；4 块公告栏中心的世界 x 误差 ≤ 0.35 m | 读取 40 帧消息 + TF 反算真值 | 命令输出 + 误差表 | PASS（frame_id 全为 `camera_color_optical_frame`；反投影 **40/40**；x 误差最大 **0.003 m**） |
| AC-6 | 稳定性：连续运行 5 min，进程不退出、日志 0 条 `[ERROR]`、`/perception/notice_detections` 最大空档 ≤ 1 s | 一次 5 min 长跑 | 日志 + 命令输出 | PASS（300 s 不退出、`[ERROR]` **0**、最大空档 **0.245 s**） |
| AC-7 | 参数与不回归：`sync.max_dt_ms` 从 `corridor_params.yaml` 读取，运行期 `ros2 param get` 返回 50；T-0001 的 `/scan` ≥ 9 Hz、`/odom` ≥ 20 Hz、`/camera/color/image_raw` ≥ 14 Hz 仍在冻结下限之上；`ros2 launch corridor_bringup corridor.launch.py` 入口与行为不变 | 参数查询 + 三个 `topic hz` + 一次启动 | 命令输出 | PASS（param 50.0、scan 11.889、odom 99.871、**彩色 60 s 单独 15.240 Hz**；入口不变、0 ERROR） |
| AC-8 | 可复现：提供一条命令（脚本或 launch 参数）可重跑 AC-3 的 40 次采样，QA 独立执行结果与 DEV 自测统计一致（召回差值 ≤ 1 次） | QA 独立重跑 | 命令输出 + 两次统计对比 | PASS（QA 独立跑两轮均 40/40，差值 **0**） |

### 人工确认项（交用户，不由 QA 代判）

- HN-1 检测框在彩色画面上的贴合程度是否符合"这块就是公告栏"的直觉（可砍：只要求框住公告栏本体，不要求贴合四边）。**用户 2026-12-14 确认：接受当前框贴外沿的现状，不要求紧贴四边、不加类别/置信度标签（D-030 ③）；取图证据 `docs/evidence/t0002/debug_image_notice_01.png`。**

### 风险

- R1 必须全链路 `use_sim_time:=true`，否则 stamp 与 P95 统计失真，AC-2 结论无效。
- R2 彩色/深度由同一 sensor 分时出图，若实测 P95 天然逼近 50 ms，**开单给 RQ**，不得私改阈值或只统计"好看"的帧。
- R3 只有 4 块公告栏，样本量小：40 次采样必须固定机位、固定光照，否则召回不可比。
- R4 误检口径易扯皮：以"非 4 块公告栏的 `candidate_type=1` 结果"为准，窗户/指示标识归 `candidate_type=2`，不进 AC-4 分子。
- R5 与 T-0001 共用 launch：只允许新增行；若必须改既有行，先停手开单给 OPS/RQ。

### MVP 保护裁决

冲突时按序保：① 话题可订阅且字段合规（AC-1）；② 时间对齐 P95 ≤ 50 ms 且超差不静默（AC-2）；③ 4 块召回 ≥ 90%（AC-3）。
可砍项与代价：AC-4 从"单帧 ≤1"放宽到"平均 ≤0.5"需 RQ 改卡并记 D 编号；AC-5 的 x 误差可从 0.35 m 放宽到 0.5 m（T-0003 会重标）；AC-6 长跑可从 5 min 降到 3 min。**任何放宽不得由 DEV 自行决定。**

- **交付物**：`corridor_perception` 功能包、launch 增量、参数键、自测记录（逐条对应 AC 编号）、40 次采样脚本/命令、`/perception/debug_image` 可视化与 RViz `Image Detection` 显示项（D-029）。
- **状态**：REVIEW（QA-R7 2026-12-14：**8/8 PASS**，AC-7 彩色 60 s 单独实测 **15.240 Hz**；待 OPS G7 与主控 G8）
- **QA 回填（2026-12-14，QA-R6）**：独立构建 + 独立复验——AC-1 49.77 Hz/字段一致；AC-2 P95 **50.000 ms**、aligned 935/dropped 69 均打日志；AC-3 两轮均 **40/40**；AC-4 误检 0、窗户探针 type1=0/type2=80；AC-5 反投影 40/40、x 误差 **0.003 m**；AC-6 300 s、0 ERROR、空档 **0.245 s**；AC-8 两轮差值 0。**AC-7 FAIL**：param 50.0、scan 11.88、odom 99.80 达标，但 `/camera/color/image_raw` 60 s 单独实测 **12.05 Hz**（<14）；同方法 T-0001 R4 为 15.27~15.96，属 T-0002 接入后回退。证据 `reports/QA-R6.md` / `reports/evidence/r6/`。
- **问题单**：**QA-R6-01（DEV）** 彩色帧率回退到 12.05 Hz，违反 AC-7；复现：headless 启动后只跑 `timeout 62 ros2 topic hz /camera/color/image_raw`。**DEV-R7 处置（D-034）**：去掉 `/perception/debug_image` 无订阅者时的 0.92 MB/帧拷贝与发布；同命令复测 60 s × 3 = **16.494 / 16.970 / 15.901 Hz**，另附根因对照（`camera_info` 19.975 Hz、停感知 18.3 Hz、禁用 `detect()` 无变化）与 QA-R6 12.05 Hz 不可复现说明；**QA-R7 已复验并关闭**：按 D-030 口径单独 60 s 彩色 **15.240 Hz**（≥14）；AC-2 P95 50.000 ms、40 次采样 40/40 非回归；详见 `reports/QA-R7.md`。详情 `docs/DEV_SELFTEST.md`「AC-7 修复与复测（DEV R7）」、证据 `docs/evidence/t0002/r7/`。
- **证据**：`docs/DEV_SELFTEST.md` + `docs/evidence/t0002/`
- **变更记录**：
  - 2026-11-17 RQ：起草 3 条 AC 草案。
  - 2026-12-07 RQ：出 G1 正式卡 AC-1~AC-8；`sync.max_dt_ms=50` 按 D-017 冻结为基线；新增允许路径、不做范围、风险与 MVP 保护裁决。
  - 2026-12-13 用户：**G2 冻结 AC-1~AC-8 与允许/不做范围**，确认 `sync.max_dt_ms=50 ms` 基线，授权 DEV 开工（D-027）；DEV 补充无目标心跳取值约定（D-028，`candidate_type=0`，不改字段与既有取值语义）。
  - 2026-12-13 DEV：交付 `corridor_perception`（同步+检测节点、40 次采样脚本）与 launch/params 增量；自测 AC-1~AC-8 **8/8 通过**——话题 14.59 Hz、P95=50.000 ms、40 帧召回 40/40（两次重跑一致）、误检 0、反投影 100%、世界 x 误差 0.003 m、560.7 s 长跑 0 ERROR / 空档 0.408 s、`sync.max_dt_ms=50.0`；详见 `docs/DEV_SELFTEST.md` 的 T-0002 章节与 `docs/evidence/t0002/`。待 QA 复验（相机频率贴 14 Hz 下限，见该章「偏差 3」）。
  - 2026-12-13 用户/DEV：按用户指示补 RViz 可视化（D-029）——新增只读话题 `/perception/debug_image`（红框=公告栏、黄框=其他，实测 6.2~7.0 Hz，证据 `docs/evidence/t0002/debug_image_notice_01.png`）并在 `corridor.rviz` 增加 `Image Detection` 显示项；加可视化后复跑 40 次采样仍 40/40；该话题不参与任何 AC 判定，`/perception/notice_detections` 字段/语义未变。
  - 2026-12-14 用户：「按建议走」——D-028/D-029 转已确认；新增 **D-030** 确认三条口径（AC-2 的 P95=50.000 按 ≤50 判通过；AC-7 相机频率以单次 60 s `topic hz` 实测为准；HN-1 接受框贴外沿）；旧提案 D-011/D-012/D-016 一并确认。T-0002 进入待 QA-R6。
  - 2026-12-14 QA：**QA-R6 判定 7 PASS / 1 FAIL**——AC-7 彩色 60 s 单独实测 12.05 Hz < 14，开单 QA-R6-01（DEV）；详见 `reports/QA-R6.md`。
  - 2026-12-14 用户：**裁决 D-032**——不放宽 AC-7，DEV 排查修复后 QA 复测；T-0002 维持 REVIEW。
  - 2026-12-14 DEV：**AC-7 修复（D-034）**——`corridor_perception` 的 `/perception/debug_image` 无订阅者时短路（不拷贝、不发布；RViz 打开时行为不变），重建 6 包 0 error；AC 方法复测 60 s × 3 = **16.494 / 16.970 / 15.901 Hz**（≥14），`/scan` 11.888、`/odom` 99.853、`sync.max_dt_ms=50.0`；非回归：AC-2 P95 50.000 ms（aligned 974/dropped 73 全打日志）、40 次采样 40/40（误检 0、反投影 100%、x 误差 0.003 m）、`[ERROR]` 0、max_gap 0.407 s。根因取证：插件按 20 Hz 出帧（`camera_info` 19.975 Hz），图像大消息链路成串丢帧；A/B 停感知 18.3 Hz、禁用 `detect()` 无变化 → 与检测算法无关；QA-R6 的 12.05 Hz 在本机 4 次实测无法复现。证据 `docs/evidence/t0002/r7/`。**待 QA-R7 复验**。
  - 2026-12-14 RQ/DEV 接力巡检 R-01：本卡状态行仍为 `REVIEW（QA-R7 8/8 PASS，待 OPS G7 与主控 G8）`。QA 判定已出、DEV 无待办项，**RQ/DEV 本轮不动作**（不自行把本卡改成 PASS，收口权在 OPS G7 与用户 G8）。本卡未转 PASS 期间，T-0003 的前置「T-0002 PASS」视为未满足。留痕 `reports/RELAY-R01.md`。

## T-0003 · 阶段 3 公告内容识别与世界坐标标记（AC 卡，**2026-12-14 已冻结，D-031**）

> **已取消（2026-12-17 用户决议，D-044）**：本卡不实现。以下 AC 仅存档，不得作为任何轮次的验收依据。影响：T-0004 的 AC-8b 作废；`/recognition/notice_results` 与 `MarkerArray` 不产出，网页"巡检结果"区保持空并标注"未实现"。

- **任务编号**：T-0003
- **当前负责人**：DEV
- **AC 状态**：已冻结（用户 2026-12-14 全量确认），QA 可按 AC-1~AC-11 判定
- **前置**：T-0002 PASS（消费 `/perception/notice_detections`）；当前 T-0002 仍为 REVIEW（AC-7 已修复、QA-R7 8/8 PASS，待 OPS G7 与用户 G8），**前置未满足，本卡不交 DEV 开工**（2026-12-14 接力巡检 R-01 更新）
- **一句话目标**：把 T-0002 的"这里是公告栏"升级为"这是哪块公告、写的是什么、在世界系哪个位置"，并把结果稳定发布出去供网页与 RViz 使用。

### 真值表（本卡所有误差以此为基准）

| notice_id | x (m) | y (m) | 中心 z (m) | 尺寸 (m) | 所在墙面 |
| --- | --- | --- | --- | --- | --- |
| notice_01 | -6.0 | -1.5 | 1.45 | 1.2 × 0.9 | y = -1.5 侧 |
| notice_02 | -1.5 | +1.5 | 1.45 | 1.2 × 0.9 | y = +1.5 侧 |
| notice_03 | +3.0 | -1.5 | 1.45 | 1.2 × 0.9 | y = -1.5 侧 |
| notice_04 | +7.5 | +1.5 | 1.45 | 1.2 × 0.9 | y = +1.5 侧 |

### 验收标准

| 编号 | 条款 | 判定方式 |
| --- | --- | --- |
| AC-1 | **识别正确率 ≥ 90%**：4 块板各 10 次（每块从该板正前 2.0 m、正对姿态起测），`notice_id` 与真值一致 ≥ 36/40 | 读 `/recognition/notice_results`，逐次比对 |
| AC-2 | **文本查表一致**：`notice_text` 与纹理对照表逐字相等（4 条全对，0 容忍错字/错位） | 同上，比对对照表 |
| AC-3 | **世界坐标误差 ≤ 0.20 m**：`pose.position` 与真值 xy 欧氏距离 ≤0.20；`z` ∈ [1.30, 1.60] | 40 次采样逐次算误差 |
| AC-4 | **稳定性**：同一块板 10 次采样位置标准差 ≤0.05 m；朝向为板面法向与最近墙面外法向夹角 ≤10°（不预设符号） | 40 次采样统计 |
| AC-5 | **LOW_CONF 不丢弃**：运行期把 `recognition.conf_threshold` 设为 0.99，4 块板必须产出 `status=1`，仍发布、日志留痕，不得静默丢 | 改参数后采一轮 |
| AC-6 | **UNKNOWN 可表达**：遇到对照表外纹理时输出 `status=2` 且 `notice_id=""`、`notice_text=""`，进程不崩、后续仍能正常识别原 4 块（QA 用第 5 种贴图临时替换 notice_04，仅测试夹具，不改 world 结构/数量/位置） | 夹具一轮 + 恢复后复测 |
| AC-7 | **话题契约**：`/recognition/notice_results` 字段与 `INTERFACES.md` §2 逐字一致，`frame_id=map`，稳态 ≥1 Hz（4 块识别完成后 10 s 窗口内每条 notice 至少出现 1 次） | `interface show` + `topic hz` |
| AC-8 | **去重**：每块板 60 s 内只对应 1 个 `notice_id`，不得同一块板交替上报两个 id | 60 s 连续记录 |
| AC-9 | **可视化一致**：`/recognition/markers`（MarkerArray）4 个标签，文本=notice_text，标签位置与 pose 误差 ≤0.05 m | RViz 截图 + 坐标比对 |
| AC-10 | **无回归**：`/perception/notice_detections` ≥5 Hz；`/scan` ≥9、`/odom` ≥20、彩色 ≥14 Hz；启动入口仍为 `ros2 launch corridor_bringup corridor.launch.py` | 一条命令跑 60 s |
| AC-11 | **可复跑**：`scripts/run_t0003_eval.sh` 一条命令完成 40 次采样，输出 CSV（board, trial, stamp, notice_id, text, conf, status, x, y, z, yaw, err_m）；QA 独立复跑与 DEV 结果差 ≤1 次 | 两方各跑一次 |

### 允许路径

- 新建 `src/corridor_recognition/`（节点：分类 + 坐标反投影 + 结果发布 + marker）
- `corridor_bringup/launch/corridor.launch.py` **仅新增行**；`config/corridor_params.yaml` **仅新增 `recognition.*`**（`conf_threshold=0.6`、`texture_table_path`、`republish_hz≥1`、`min_confirm_frames`）
- 证据：`docs/evidence/t0003/`（CSV + RViz 截图 + 参数快照）、`DEV_SELFTEST.md` 逐条对 AC

### 不做

- OCR 文字识别（见 D-01，走纹理对照表查表）
- 多栏公告分栏、跨板关联、SLAM/位姿图优化（坐标一律 `odom` + TF 到 `map`）
- 改动 T-0001 的 world/urdf/贴图数量与位置；不改 `NoticeResult` 字段（要改先开变更单）

### 已确认（2026-12-14 用户，D-031，不再变更）

1. 正确率 36/40（90%）、定位 ≤0.20 m、z 带 1.30–1.60、稳定性 ≤0.05 m、朝向 ≤10°
2. `recognition.conf_threshold = 0.6`（LOW_CONF 判定线），`INTERFACES.md` §2 已同步为「已冻结」
3. AC-6 允许 QA 用"第 5 种贴图"做测试夹具（临时替换 notice_04，测完恢复）
4. 稳态 ≥1 Hz 重复发布（便于网页新连接拿到已识别结果）

### 主观项（QA 不代判）

- HN-1：网页"巡检结果"表里的标题文本读起来是否像真实公告（用户判）
- HN-2：RViz 标签位置看起来是否与公告栏本体对齐（用户判）


## T-0004 · 阶段 4 纯激光反应式避让（AC 卡，**2026-12-15 已冻结，D-037**）

- **任务编号**：T-0004
- **当前负责人**：DEV
- **AC 状态**：已冻结（用户 2026-12-15 确认），QA 可按 AC-1~AC-11 判定（AC-11 于 2026-12-15 追加，D-041；AC-6 口径于 2026-12-17 由 D-054 明确：只计 AC-1~AC-4）
- **状态**：**PASS**（2026-12-17 用户 G8 收口；QA-R13 **10 PASS / 0 FAIL**，AC-6 按 D-054 只计 AC-1~AC-4 → AC-1~AC-11 全过）
- **前置**：T-0002 PASS（QA-R7 已 8/8 通过）；P1 自动巡检已由 D-035 落地，本卡只重定避让策略
- **一句话目标**：只用 `/scan` + `/odom`，让小车在 20×3 m 走廊里能绕开静态障碍、避开动态行人，任何时刻距障碍物表面 ≥0.30 m，且不卡死；**不允许依赖预置让位点走剧本**。

### 策略要求（本条决定"是否真用激光"）

现行实现：前向只取 **±25°** 最小距离，`obstacle_stop_m=0.60` 触发、`<0.30 m` 立即停；D-036 已加"最近障碍点 + 朝目标侧偏 0.62 m 让位点、0.20 m/s 慢速通过"的最小绕行（实测两颗篮球通过距离 0.397 / 0.376 m），但路线里仍保留预置 `pass_ball_*` 航点。本卡要求升级为：

| 要求 | 判据 |
| --- | --- |
| 前向覆盖 | 前向扇形 **≥ ±50°**（建议 ±60°）内的障碍必须触发反应，不能只认 ±25° |
| 反应方式 | 减速 / 侧向让位 / 停车三选一，由实时激光数据决定；**不得查表找预置绕行点** |
| 安全距离 | 车体到障碍物**表面** ≥0.30 m（用 Gazebo 真值核对，不只看自算值） |
| 不卡死 | 单次连续停止 ≤5 s、累计停车 ≤15 s；总时长**仅记录、不判 FAIL**（D-042 P0-2） |
| 纯激光 | 避让链路只订阅 `/scan` 与 `/odom`，**不得订阅任何 `/camera/*` 话题** |

### 验收标准

| 编号 | 条款 | 判定方式 |
| --- | --- | --- |
| AC-1 | **已知静态障碍**：垃圾桶/花盆置于路线中心，**布置后任一横截面的可通行宽度 ≥ 车体最大宽度 + 0.60 m + 0.10 m 余量**（用 Gazebo 真值实测并写入 CSV）；连续 5 次通过，表面最小间距 ≥0.30 m，接触 0 次 | 逐轮记录 + 宽度实测 |
| AC-2 | **未知静态障碍**（关键）：QA 在路线任意位置随机放 3 处 0.4×0.4×0.6 m 箱子（未预置让位点，摆放同样满足 AC-1 的宽度规则），5 次通过，表面间距 ≥0.30 m、接触 0、连续停止 ≤5 s | 逐轮记录 |
| AC-3 | **行人迎面**：行人以 0.30 m/s 迎面走来，3 次，**3/3 均**表面间距 ≥0.30 m、接触 0；单次连续停车 ≤5 s、累计停车 ≤15 s（总时长仅记录） | 逐轮记录（口径 §判定口径） |
| AC-4 | **行人横穿**：行人横穿走廊 3 次，表面间距 ≥0.30 m，接触 0，单次连续停车 ≤5 s、累计停车 ≤15 s（总时长仅记录） | 逐轮记录 |
| AC-5 | **扇区覆盖**：障碍置于正前方 ±50°（左右各 2 处、距 1.0 m），必须触发减速/让位/停车，从障碍出现到首次速度下降 ≤0.30 s | 打点测量 |
| AC-6 | **安全距离下界**：任意轮次任意时刻，车体到障碍物表面距离的最小值 ≥0.30 m（**2026-12-17 用户裁决 D-054：仅 AC-1~AC-4 这些"避让行驶轮次"计入；AC-11 窄缝轮是物理不可通行场景，停车点距闸口 0.196 m 属几何必然，不计入**） | Gazebo 真值比对（口径 §判定口径） |
| AC-7 | **速度上限**：`/cmd_vel` 线速度峰值 ≤0.50 m/s，角速度 ≤0.80 rad/s | 话题记录 |
| AC-8 | **无回归**：4 个停靠点仍能依次到达（T-0003 已取消，原「产出识别结果」要求作废，D-044）；`/scan` ≥9 Hz、`/odom` ≥20 Hz；控制面急停仍在 0.5 s 内零速 | 一轮完整巡检 |
| AC-9 | **可复跑**：`scripts/run_t0004_eval.sh` 一条命令跑完 AC-1~AC-4，输出 CSV（场景、轮次、表面最小间距、接触次数、最长连续停止、总时长、峰值速度），QA 独立复跑结论一致 | 两方各跑一次 |
| AC-10 | **纯激光可证**：`ros2 node info <避让节点>` 的订阅列表中只有 `/scan`、`/odom`（及控制面相关），**无任何相机话题** | 一条命令 |
| AC-11 | **阻塞上报**：当可通行宽度 < 车宽 + 0.60 m（物理不可通行）时，车须在 **2 s 内停稳**，`/inspection/state.detail` 以 `blocked` 开头，且随后 5 s 位移 ≤0.05 m；**禁止以反复倒车/蹭行代替判定** | 构造窄缝场景一轮 |
| AC-12 | **轨迹贴合度**（2026-12-17 新增，D-045；用户当日将最大偏差放宽至 0.30 m）：非避让段横向偏差 **P95 ≤0.10 m 且最大 ≤0.30 m**；绕行结束 **3 s 内**回到 ≤0.15 m；航向与路径切线夹角 **P95 ≤8°**；`/odom` 与 Gazebo 真值位置差 **60 s 内 ≤0.15 m**（定位可用性） | 一轮巡检 + 真值对照 |

### 判定口径（RQ 2026-12-17 定稿 · D-043，DEV 与 QA 共用）

**1. 距离 `d(t)` 怎么算（AC-2 / AC-3 / AC-6 共用）**

- **只用 Gazebo 真值**：从 `/gazebo/model_states` 取车与障碍位姿，**不用 `/scan` 读数反推**（避免"自己算的数自己判"）。
- 车体取 URDF footprint 矩形在 xy 平面的投影；障碍取实际几何表面（箱子/墙用矩形、垃圾桶用外接圆、花盆用球半径、行人用 box 组合的并集边界）。
- `d(t)` = 两者在水平面最近点的欧氏距离，**10 Hz 采样**（与 `/odom` 同频）；整轮取 `d_min = min d(t)`。
- 启动后 1.0 s 内的瞬态不计入（初始位姿未稳定）。
- 判定：`d_min ≥ 0.300 m` → PASS；`0.250 ~ 0.300 m` → **FAIL**（差多少都算差）；`d_min < 0.050 m` 或出现 Gazebo contact 事件 → 记「接触 1 次」并直接 FAIL。

**2. AC-2 的布置与"通过"**

- 3 个 0.4×0.4×0.6 m 箱子**同时**摆放；x 随机（避开 4 个停靠点 ±0.6 m、彼此间隔 ≥2.0 m），y 在中心线 ±0.4 m 内。
- 布置后必须先满足 AC-1 的宽度规则（任一横截面可通行宽度 ≥ 车宽 + 0.70 m），否则该布置作废、QA 重摆并记录。
- **"通过" = 整轮巡检完成且 4 个停靠点全部到达**；不做逐箱"越过"判定，避免歧义。
- 5 轮中，每一轮 × 每一个箱子都要 ≥0.300 m 才算 AC-2 PASS；评测后删除箱子，场景回到 26 个模型。

**3. AC-3 让行口径（0.80 / 1.20 m 作废）**

- **作废**「让行横距 0.80 m」「1.20 m」：二者是 DEV 调参的中间量，既不是题目要求，也不是判据，不得出现在 PASS/FAIL 结论里。
- 唯一距离判据：`d_min`（车体到行人表面）≥0.300 m，**3/3 次全过**。
- 行人脚本：沿 y=0 以 0.30 m/s 迎面走向车，起点距车 6.0 m；行至距车 1.0 m 处停住并侧向退出走廊（避免无限对撞），每轮 1 个行人。
- 停车指标：连续 ≤5 s、累计 ≤15 s；**不判**让行侧偏量、绕行弧长、整轮总时长。

### 允许路径

- 改造 `corridor_patrol` 的避让策略，或新增 `src/corridor_avoid/`（新建包须在卡内说明）
- `config/corridor_params.yaml` 仅新增 `avoidance.*`（`safety_m=0.30`、`front_sector_deg≥100`、`slow_radius_m`、`max_linear_mps=0.50`）
- **允许删除预置让位点**（`pass_ball_*`）及其 AVOID 分支；删除须在自测文档说明替代逻辑
- launch 仅新增/替换行；证据落 `docs/evidence/t0004/`、`DEV_SELFTEST.md` 逐条对 AC

### 不做

- SLAM、Nav2、全局代价地图、视觉+激光融合、行人重识别/轨迹预测
- 改动 T-0001 场景几何、传感器数量与位置；改公告栏/障碍物布局
- 用"把速度降到很低"或"无限停车"绕过 AC-3/AC-4 的时长约束

### 已确认（2026-12-15 用户，D-037，不再变更）

1. 前向扇形 **±60°（总 120°）**，下限 ±50°
2. 安全距 **0.30 m，按车体到障碍物表面计**（Gazebo 真值核对）
3. 反应延迟 **≤0.30 s**；连续停止 **≤5 s**；累计停车 **≤15 s**（2026-12-17 用户确认，D-042）；原「总时长 ≤1.5×基线」**降为记录项，不判 FAIL**
4. **纯激光**：避让节点不得订阅任何 `/camera/*`，深度相机只服务公告栏识别

以上同时写入 `INTERFACES.md` §0/§4：`avoidance.min_distance_m=0.3`、`avoidance.max_linear_mps=0.5`、`avoidance.front_sector_deg=120`、`avoidance.react_latency_s=0.30`、`avoidance.max_stop_s=5.0`、`avoidance.time_budget_ratio=1.5`。

### 主观项（QA 不代判）

- HN-1：绕行动作看起来"像有人在开车"还是"抖动抽搐"（用户判）
- HN-2：行人靠近时的减速/让行是否有礼让感（用户判）

### P1 自动巡检路径跟随（2026-12-14 用户选定，D-035）

- **用户口径**：网页点「开始巡检」，小车自动沿走廊到 4 块公告栏停靠；本轮**不做绕行避障**（前方有障碍只停车等待），因此**不覆盖**上面的 AC-1/AC-2 避让条款。
- **交付物**：新包 `src/corridor_patrol/`（`patrol_node`）；`corridor_control` 新增 `/patrol/cmd_vel` 订阅与 RUNNING 限幅转发；网页 `app.js` 心跳扩到「手动 + 自动运行」（否则 START 后 10 s 被租约停车）；launch 新增 patrol 节点段；`corridor_params.yaml` 新增 `corridor_patrol.patrol.*`；`INTERFACES.md` §8 新增 `/patrol/cmd_vel`（D-035）。
- **实现要点**：消费 `/inspection/enabled`（transient_local）+ `/odom`（world 同源）；航点为「4 个公告栏停靠点 + 去/回各 2 个篮球固定让位点（横向 ±0.80 m）+ 回起点」共 9 个，停靠点执行「转向→到位（残差 ≤0.15 m）→转身对准板面（≤0.10 rad 或 4 s 超时）→停靠 3 s」，让位点直接经过不停；一轮结束后停 5 s 自动下一轮；`/inspection/enabled=false` 立即零速；反应式 `AVOID`（障碍物不在计划内时）按左右自由空间让位，8 s 超时、1.2 s 冷却。
- **看板对齐（D-037）**：`web/js/world.js` 的世界模型与 `route` 已按 `corridor.world` 与巡逻航点重写，看板「计划路径」与真实轨迹一致。
- **避障道具（D-036）**：世界新增 `basketball_0 (-4,0,0.12)`、`basketball_1 (4,0,0.12)` 两个静态篮球（半径 0.12 m，激光可扫到），世界模型数 24 → 26；T-0001 AC-2 要求的要素与间距未变。
- **DEV 自测（2026-12-14，headless，干净环境）**：START → 9 个航点（4 停靠 + 4 让位 + 回起点）依次执行，**130.9 s** 回起点（终点 (-7.71, 0.06)）；每站驻留约 10.5 s（对准 + 停靠 + 起步）；`/cmd_vel` 峰值线速度 **0.30 m/s**、角速度 0.60 rad/s；`/cmd_vel` 发布者 **1**；PAUSE 后 1.5 s 速度 0.000、3.5 s 漂移 **0.000 m**；RESUME 续跑 0.178 m/3 s；急停期间 START 返回 `estop`；STOP → IDLE、速度 0；**与两个篮球最小通过距离 0.695 / 0.649 m（无净距告警）**；启动日志 `[ERROR]` **0**。证据 `docs/evidence/t0004_patrol/`。
- **已知限制**：绕行为「单障碍侧向让位」，不做多障碍全局重规划与行人预测；行人/垃圾桶持续挡路时会反复让位或等待；`/inspection/state.progress` 与 `recognized` 未接 patrol（仍为 0）；mission 完成后控制面仍显示 RUNNING（靠循环巡检规避空转）。

- **变更记录**：2026-12-14 用户选定最小可用巡检与 `/patrol/cmd_vel` 通道（D-035）→ DEV 实现 P1 并自测通过（4 站停靠 + 循环 + 控制面联动）；同日用户要求在巡检路线加 2 个篮球，DEV 新增 `basketball_0/1` 并把「只停车」升级为最小绕行（D-036），整轮 137.8 s、两球最小通过距离 0.397/0.376 m、0 ERROR。动态行人避让等正式 AC 仍待做。
- **QA 回填（2026-12-14，QA-R8，仅行为核验，非 AC 判定）**：独立全轮实测——4 站停靠位置误差 **0.106~0.127 m**（≤0.15）、驻留朝向抽测 **0.071/0.076 rad**（≤0.10）、一轮 **140.7 s** 回起点、`/cmd_vel` 峰值 **0.300/0.600**、两球最小距离 **0.404/0.372 m**、绕行 **3 次**、PAUSE 零速且漂移 0.0001 m、RESUME 0.479 m/3 s、急停 0.08 s 零速且 START 返回 `estop`、`/cmd_vel` 与 `/patrol/cmd_vel` 各 1 发布者、世界 26 模型、0 ERROR；`progress` 仍为 0（已知限制）。证据 `reports/QA-R8.md` / `reports/evidence/r8/`。**T-0004 AC-1~AC-3 未冻结，本结果不构成 AC 通过**；建议 RQ 明确 P1 是否单独出卡。
- **DEV R2 自测（2026-12-15 接力 R-05，按 D-037/D-041 冻结卡）**：新增 `avoidance.brake_lead_s=0.40`（按 `v ≤ (表面距 − 0.30 − 0.03)/brake_lead_s` 反解允许速度，修 R1 的 0.208 m 违规）、`avoidance.blocked_width_m=0.88`（前向窗口最大连通可通行宽度不足即锁存 blocked：零速、禁倒车，恢复 ≥ 阈值+0.05 才解除）；让位车道被新进窗口障碍挡住时带 1.0 s 滞回换侧；需横移 >0.50 m 且障碍 <1.40 m 时先倒车腾空间（≤3.5 s）。评测侧 `scenario_ac1` 按 AC-1 宽度规则重摆（垃圾桶 (−1.0,0) r0.15 + 花盆 (1.4,0) r0.18，横截面 2.70/2.64 m ≥0.98），新增 `scenario_ac11`（窄缝 0.70 m）。
  **实测（headless，真值 `/gazebo/model_states`）**：baseline 一轮 **170.7 s**（0.30/0.80，最长停车 1.0 s）；AC-1 无 3 cm 余量时表面最小距 **0.294 m**、接触 0、最长停车 2.2 s、整轮 **214.4 s（=1.26× 基线）**；AC-1 加 3 cm 余量后表面最小距 **0.329 m**、接触 0，但最长停车 **22.8 s**、**320 s 超时未跑完**；AC-11 窄缝场景停后 5 s 位移 **0.013 m**、停后无倒车，但 `/inspection/state.detail` 实测为空串。**结论：AC-1 仍未过（时长/停车项），AC-11 因 detail 接口未冻结受阻，不转 REVIEW，卡片维持 DOING。** AC-2/AC-3/AC-4/AC-5 本轮**未测**；AC-10 成立（`ros2 node info` 订阅无 `/camera/*`）。证据 `docs/evidence/t0004/r2/`，自测记录 `docs/DEV_SELFTEST.md` §T-0004-R2，巡检留痕 `reports/RELAY-R05.md`。
- **问题单 RQ-05-01（RQ → 用户，打开）**：AC-11 要求 `/inspection/state.detail` 以 `blocked` 开头，但该字段只由 `inspection_control_node` 发布，`INTERFACES.md` §8 无 patrol → 控制面的阻塞通道。需用户/RQ 二选一：①在 §8 新增 `patrol → 控制面` 阻塞上报并规定 `detail` 文案；②明确 AC-11 的替代判据（只判 2 s 停稳 + 5 s 位移 ≤0.05 m + 无倒车）。未裁定前 DEV 不据此判 AC-11 通过。另注：当前源码已出现未冻结话题 `/patrol/blocked`（`std_msgs/Bool`）与 `docs/DECISIONS.md` 的 D-042（control 侧写 `detail="blocked: no passable width"`），但本轮只重建了 `corridor_patrol`，`detail` 实测仍为空串，故本卡不据此判通过，等 §8 冻结 + 全量重建后由 QA 复验。
- **已知缺陷 DEV-05-01（下一轮输入）**：3 cm 数值余量把通过时的表面距压在 0.33~0.40 m，`brake_lead_s` 反解出的允许速度仅 0.08~0.18 m/s，叠加「横移限速 0.10」导致整轮退到 320 s 超时。修法（不改 AC）：把让位车道横向偏置从 `robot_radius + need + 0.03`（0.51）提到 0.56~0.58，使通过时表面距 ≥0.45 m。
- **QA 回填（2026-12-16，QA-R9）**：按 AC-9 原样执行 `bash scripts/run_t0004_eval.sh logs/qa_r9_eval.csv baseline,ac11,ac1,ac2,ac3,ac4,ac5`，结果 **5 PASS / 5 FAIL / 1 待裁决**：
  - PASS：AC-1（0.583 m / 0 接触 / 1.0 s / 194.5 s / 宽度 1.32）、AC-4（1.256 m / 3 次 / 179.0 s ≤248.9）、AC-7（0.30 / 0.80）、AC-10（订阅无 `/camera/*`）、AC-11（停稳 0.0 s、5 s 位移 0.000 m、`detail` 正确）。
  - FAIL：**AC-2** 320 s 未跑完整轮（passes=21，极限环）；**AC-3** 最长停车 **20.4 s**、400 s 超时、仅 1 次交会（DEV r26 为 2.5 s/3 次/209.5 s）；**AC-5** 反应 **0.34/0.32 s** 超 0.30（2/4 次）；**AC-8** 4 停靠点/频率/急停均过，但无 T-0003 识别输出（仅 T-0002 检测 273 条），字面不满足；**AC-9** 与 DEV r26 结论不一致（AC-3/AC-5 反转）。
  - 待裁决：**AC-6** AC-1~AC-4 最小 0.304 m（PASS）；若含 AC-11 轮次则 0.227 m（FAIL）。
  - 证据 `reports/QA-R9.md`、`reports/evidence/r9/`；问题单 QA-R9-01~03（DEV）、QA-R9-04~06（RQ）。复验时须显式 `mode:=patrol`（T-0008 并入后默认模式已变）。
- **QA 复核（2026-12-17，QA-R11，D-051 后）**：同一命令独立复跑 → **9 PASS / 1 FAIL（AC-8）/ AC-6 待裁决**。baseline 170.2 s（上限 255.3）；AC-1 **209.2 s/1.0 s/0.585 m**、AC-2 **210.7 s/1.0 s/0.440 m**、AC-3 **216.3 s/2.0 s/0.350 m/3 次**、AC-4 **180.3 s/1.332 m**、AC-5 **0.04/0.18/0.16/0.10 s**、AC-7 0.30/0.80、AC-11 PASS；AC-10 沿用 R9（订阅无 `/camera/*`）。**AC-9 PASS**：与 DEV r38 逐条结论一致。**AC-8 仍 FAIL**：T-0003 尚未产出 `NoticeResult`，`/recognition/notice_results` 无发布者。AC-6：AC-1~AC-4 最小 0.350（PASS）/含 AC-11 的 0.226（FAIL）。QA-R10-01/02 关闭，QA-R10-03/04/05 保持。证据 `reports/QA-R11.md`、`reports/evidence/r11/`。
- **QA 复核（2026-12-17，QA-R12，D-052 后）**：同一命令独立复跑 → **8 PASS / 2 FAIL / AC-6 待裁决**。baseline 170.2 s；AC-1 **0.532 m/211.1 s/1.0 s**、AC-2 **0.424 m/212.3 s/1.0 s**、AC-3 **0.566 m/173.4 s/连续 1.0 s/累计 1.7 s**、AC-4 **0.578 m/192.0 s/1.8 s/4.4 s**、AC-5 **0.06/0.16/0.22/0.18 s**、AC-7 0.30/0.80、AC-10 PASS。**AC-11 FAIL**：停稳 0.0 s、5 s 位移 0.002 m 达标，但 `detail` 为空串（R11/r42 正常，疑阻塞上报时序竞态）。**AC-8 FAIL**：T-0003 仍无 `NoticeResult` 发布者。**AC-9 FAIL**：AC-11 结论与 r42 翻转，其余一致。AC-6：AC-1~AC-4 最小 0.424（PASS）/含 AC-11 的 0.196（FAIL）。证据 `reports/QA-R12.md`、`reports/evidence/r12/`；问题单 QA-R12-01~04。
- **QA 复核（2026-12-17，QA-R13，r43/D-044 后）**：同一命令独立复跑 + `mode:=patrol` 一轮 → **10 PASS / 0 FAIL / AC-6 待裁决**。baseline 178.3 s（上限 267.5）；AC-1 **226.0 s/0.497 m/1.0 s**、AC-2 **232.1 s/0.414 m**、AC-3 **180.4 s/0.547 m/连续 0.9 s/累计 1.8 s**、AC-4 **197.3 s/0.569 m/1.9/3.7 s**、AC-5 **0.20/0.14/0.10/0.18 s**、AC-7 0.30/0.80；AC-8 独立取证：4 停靠点 8.6/40.3/62.9/95.2 s、误差 0.023~0.064 m、`/scan` 11.86 Hz、`/odom` 99.79 Hz、急停 0.00 s；AC-10 订阅无 `/camera/*`；**AC-11 PASS**（停稳时 `detail='blocked: no passable width'`、位移 0.002 m）；**AC-9 PASS**（与 r43/r42 一致）。AC-6：AC-1~AC-4 最小 0.414（PASS）/含 AC-11 的 0.196（FAIL）。QA-R12-01/02 关闭，QA-R12-03/QA-R10-05 保持。证据 `reports/QA-R13.md`、`reports/evidence/r13/`。
- **AC-6 裁决与收口（2026-12-17 用户，D-054）**：用户裁决 **AC-6 只计 AC-1~AC-4 等"避让行驶轮次"的最小表面距，AC-11 窄缝轮不计入**（窄缝是物理不可通行场景，"停车点离闸口 0.196 m"是几何必然，不是避让回归）。据此 QA-R13 的 10 PASS + AC-6（AC-1~AC-4 最小 **0.414 m** ≥0.30）→ **T-0004 AC-1~AC-11 全过，卡转 PASS（用户 G8 收口）**。问题单 QA-R12-03 / QA-R10-04 关闭；QA-R10-05（AC-2 随机摆位仍为固定坐标）作为**后续增强**保留，不影响本卡结论。

- **DEV R9（2026-12-17，QA-R12 收尾）**：①**AC-11 `detail` 竞态修复**（QA-R12-01）——`patrol_node` 的 `on_enabled(false)` 不再清空阻塞锁存，只在 `reset_mission()`（新任务开始）或空隙恢复时发 false；`on_timer()` 每 1 s 重发当前阻塞态。r43 实测：阻塞→停稳 **0.0 s**、停后 5 s 位移 **0.003 m**、`detail='blocked: no passable width'` → AC-11 **PASS**（`logs/r43_ac11.csv`，baseline 173.6 s）。②**AC-8 三项证据**（D-044 新文本）——新增 `scripts/t0004_ac8_probe.py` + `scripts/run_t0004_ac8_probe.sh`（一条命令自起仿真并收尾），实测 **停靠 4/4**（7.4/38.9/61.1/94.4 s）、`/scan` **11.31 Hz**、`/odom` **92.06 Hz**、急停 `/cmd_vel` 归零 **0.00 s**（急停前 0.19 m/s）→ AC-8 三项 **PASS**；AC-8b 随 D-044 作废，QA 文本待同步。证据 `docs/evidence/t0004/t0004_eval_r43_ac11.csv`、`t4_r43_ac11.log`、`t0004_ac8_probe2.log`，记录见 `docs/DEV_SELFTEST.md` R9。

## T-0005 · 阶段 5 记录与轨迹收口（AC 已冻结）

- **任务编号**：T-0005
- **当前负责人**：DEV（已交付）
- **AC 状态**：**已冻结**（2026-12-17 用户 G2，D-054）：AC-1~AC-4 按 D-053 现状冻结（bag 9 话题、**不含 `/tf`、`/tf_static`**），QA 可直接按冻结文本复判。
- **目标**：能复现、能追溯。
- **AC（2026-12-17 G2 冻结，D-054）**：
  - AC-1 rosbag 录制话题 = 冻结清单，`ros2 bag info` 话题数与时长与运行一致。
  - AC-2 结构化日志 ≥ 10 Hz，字段 = 冻结表，必填字段无空值。
  - AC-3 RViz Path 与日志抽 3 个时间点比对，位置误差 ≤ 0.05 m。
  - AC-4 `bags/`、`logs/` 落在 `<ws>/` 下、不入仓库，文件内无密钥。

### DEV 交付与自测（2026-12-17，D-053）

- **交付物**：
  - `corridor_bringup/src/record_node.cpp`：结构化日志节点，launch 参数 `record:=true`（默认开）；
    字段严格按 `INTERFACES.md §5` 的 16 列，`state` 行 10 Hz（`logging.rate_hz`），识别类字段留空不填 0；
    落盘 `<ws>/logs/run_YYYYmmdd_HHMMSS.csv`（目录由 launch 从 install 路径上溯得到，源码无个人路径）。
  - `corridor_bringup/src/odom_path_publisher.cpp`：**轨迹显示收口**——由"每帧 /odom 都追加、上限 4000 点（≈40 s）"改为
    **10 Hz 抽稀、上限 20000 点（2000 s）**，一轮 170 s 巡检整轮可见，且与日志同频便于逐点比对。
  - `scripts/run_t0005_record.sh`：一条命令起 headless 仿真 + `ros2 bag record` + 结构化日志 + `/trajectory` 3 点采样 + 自检。
  - `scripts/t0005_drive.py`（START/心跳/3 点采样/STOP）、`scripts/t0005_check.py`（AC-1~AC-4 判定）。
- **rosbag 清单（D-053，提请 G2 冻结）**：`/scan`、`/camera/color/image_raw`、`/camera/color/camera_info`、
  `/camera/depth/image_raw`、`/camera/depth/points`、`/odom`、`/perception/notice_detections`、`/perception/debug_image`、
  `/cmd_vel` 共 9 个；**不含 `/tf`、`/tf_static`**（§1 原标注未冻结）与 `/recognition/notice_results`（T-0003 取消）。
- **自测（headless，`mode:=patrol`，一条命令）**：AC-1 bag **9 话题**、时长 43.6 s 与运行一致；AC-2 表头逐列符合 §5、
  state **10.00 Hz**、必填空缺 0；AC-3 轨迹 3 点误差 **0.0005 / 0.0020 / 0.0094 m**（≤0.05）；AC-4 `bags/`、`logs/` 均在
  `<ws>/` 下、不在 `src/`、无密钥命中。**AC-1~AC-4 全 PASS**。证据 `docs/evidence/t0005/`，记录见 `docs/DEV_SELFTEST.md` §T-0005。
- **状态**：**REVIEW**（2026-12-17 用户 G2 冻结 AC-1~AC-4、DEV 自测 4/4 PASS；待 QA 按冻结文本复判，复判通过后即可转 PASS）。
- **QA 复核（2026-12-17，QA-R14）**：原样执行 `bash scripts/run_t0005_record.sh 60 patrol`，再用自写脚本从原始 CSV/baginfo/JSON 独立复算 → **4/4 PASS**。AC-1 bag **9 话题=冻结清单**（无缺无多）、时长 **64.114 s**、15291 条；AC-2 表头 16 列逐字一致、state **690 条/68.9 s=10.00 Hz**、必填空值 **0**、frame_id 非 map **0**、时间戳无逆序；AC-3 3 点误差 **0.0007/0.0005/0.0120 m**（≤0.05）；AC-4 落盘在 `<ws>/logs`、`<ws>/bags`，密钥命中 **0**，ws 非 git 仓库；启动 `[ERROR]` **0**。观察：64 s bag **3.1 GiB**（170 s 轮次约 8 GiB，T-0006 前需留磁盘）。证据 `reports/QA-R14.md`、`reports/evidence/r14/`。状态：**REVIEW（QA 4/4 PASS，待 OPS G7 / 主控 G8）**。
- **OPS G7（2026-12-17，通过）**：删 `build/ install/ log/` 从零构建 **8 包 0 error（58.0 s）** → 一条命令 `bash scripts/run_t0005_record.sh 60 patrol` 自动跑完并输出「自检总判定：PASS」。OPS 独立复算（不复用 DEV 自检逻辑）：bag **9 话题=冻结清单**、时长 **65.635 s**、**14 445** 条；CSV **16 列**、`state` **703** 行、0.100→70.300 s（**10.01 Hz**）、必填列空值 **0**；traj 3 点误差 **0.0010 / 0.0004 / 0.0062 m**；落盘 `<ws>/bags`、`<ws>/logs`，密钥命中 **0**；启动 `[ERROR]` **0**。容量：60 s 产 **2.5 GiB**，`/home` 余 922 GiB、`bags/` 已累积 6.2 GiB，**T-0006 长跑前需加清理策略**。详见 `docs/ENV.md` §9.3。**→ 待主控 G8 收口。**

## T-0006 · 阶段 6 环境复现与交付（AC 草案，OPS 主责）

- **AC 草案**：
  - AC-1 干净环境按 `docs/ENV.md` 从零安装后，一键脚本起 Gazebo + 节点 + RViz2。
  - AC-2 ENV.md 中包名、路径、命令与实际文件逐条一致。
  - AC-3 依赖清单登记缺失项（如 `pcl-ros`）与安装结论；脚本无绝对路径硬编码。
  - AC-4 未擅自引入 Docker / 数据库 / Redis。
  - AC-5（交付包规则，2026-12-19 用户口径）只交 `src/` 源码（launch、config、package.xml、CMakeLists 全保留）；`build/`、`install/`、`log/` 为 colcon 产物，交付时删除、编译可重建；`bags/`、`logs/`、`__pycache__`、`.vscode`、`.idea` 不提交；若要求交完整工作空间，则保留目录结构、仅清 `build/`、`install/`、`log/`。

---

## 附：待用户拍板（写进 `docs/DECISIONS.md` 前不生效）

| 编号 | 问题 | 我的建议 |
| --- | --- | --- |
| D-01 | 识别范围：只做"4 类公告 ID 分类 + 查表文本"，还是必须真 OCR 读出文字？ | 先只做 ID 分类 + 查表，OCR 不进主链路（C++ 主链路 + 无 OCR 依赖） |
| D-02 | 工作空间落点：新建 `/home/wyf/corridor_bulletin_ws`，还是塞进旧工作空间 | 新建专用空间 |
| D-03 | 是否允许复用旧包配置片段（相机/雷达 xacro、world 写法） | 允许参考，不复制整包 |
| D-04 | 是否授权安装 `pcl-ros` / OCR 依赖 | 本轮不装，先不引入 |
| D-05 | 走廊 20×3×3 m、公告栏 4 块、行人 1~2 个、垃圾桶/花盆各 2、窗户 4 处是否按此定稿 | 按此定稿 |

---

## T-0007 · 巡检控制面（设计已出，AC 草案）

- **任务编号**：T-0007
- **当前负责人**：DEV（等接口冻结后开工）
- **AC 状态**：**已冻结**（2026-12-13，D-023），接口见 `docs/INTERFACES.md` §8
- **一句话目标**：网页上的按钮能真正控制仿真机器人——开始/暂停/继续/停止/重置、手动行走、调速、急停，并且所有动作有可判定的状态反馈与安全兜底。
- **交付物**：`corridor_control` 包、`corridor_interfaces` 新增 1 msg + 2 srv、launch/参数增量、前端按钮与 roslib 服务调用、`DEV_SELFTEST.md` 逐条对应 AC-C1–AC-C8。
- **不做**：鉴权/TLS、公网暴露、多机器人、语音；自动巡检的路径跟随与避障仍归 T-0004，本卡只输出 `/inspection/enabled` 开关量。
- **AC**：见 `docs/CONTROL.md` 第 6 节（AC-C1 接口合规、AC-C2 手动可动、AC-C3 看门狗、AC-C4 急停、AC-C5 状态一致、AC-C6 限幅、AC-C7 互斥、AC-C8 未就绪时诚实拒绝）。
- **阻塞项**：无（接口已冻结）
- **状态**：REVIEW（QA-R5 2026-12-13：AC-C1~C8 **8/8 PASS**；**OPS G7 2026-12-13 通过**；待主控 G8 收口）
- **QA 回填（2026-12-13，QA-R5）**：按 `docs/CONTROL.md` §6 独立复验（未复用 DEV 自测脚本），8 条全 PASS：状态 10.00 Hz/60 s、手动 10 s 位移 1.974 m、看门狗 1.58 s、急停即时零速且解除后需 STOP、10 次操作 0.1 s 内一致、限幅 0.500/0.800、双客户端 1 accept + 1 busy 且 10.0 s 释放、无 patrol 时诚实拒绝。证据 `reports/QA-R5.md` 与 `reports/evidence/r5/`；未关闭单 0 张。
- **QA 观察（不阻塞）**：① `/control/heartbeat` 无 `client_id`，任意客户端心跳都能续看门狗/租约，复验时需隔离网页客户端；② `control.estop_hold_s` 已声明但未使用（急停期间持续零速，比规范更严格）；③ 网页前端不在 AC 范围，DEV 浏览器自测未由 QA 复核。
- **OPS G7（2026-12-13，通过）**：删 `build/ install/ log/` 从零构建 **5 包 0 error**（`corridor_control` 28.6 s）→ `start_corridor.sh --headless` 一条命令起 **17 节点**（含 `/inspection_control`、`/rosbridge_websocket`）→ `/inspection/state` **10.000 Hz**、`/odom` 99.76 Hz、`/scan` 11.88 Hz；`START` 返回 `accepted=false/patrol_unavailable` 且状态保持 IDLE；`/cmd_vel` 1 pub（控制面）+1 sub（diff_drive）；网页 8088 + rosbridge 9091 在 Windows 浏览器实测「空闲 · idle」且「rosbridge 已连接」。脚本无硬编码路径、无密钥、`bags/logs` 在 ws 根、未引入 Docker/DB/Redis。**端口提醒：8080 被其他项目占用，看板用 8088**。详见 `docs/ENV.md` §4.2、§9.2。

---

## T-0008 · SLAM 建图 + Nav2 点位导航（替代固定航点巡检）

- **任务编号**：T-0008
- **当前负责人**：DEV
- **AC 状态**：**已收口**（用户 2026-12-17 G8；AC 见下表 6/6 PASS，不再改动）
- **目标**：看板地图上由人**自己点设路径点**，小车用 **SLAM 静态地图 + Nav2** 以**最短路径**逐个到达，取代固定航点巡检。
- **用户会看到什么**：地图上点几下出现目标点队列 → 点「开始巡检」→ 小车沿 Nav2 规划的最短路径绕开两个篮球与道具，逐个到达目标；地图上同时画出规划路径（实线）与实走轨迹（绿线），并显示剩余距离。
- **允许改动路径（WSL）**：新建 `src/corridor_navigation/**`；`src/corridor_bringup/launch/corridor.launch.py`（新增 `mode` 参数与条件节点段）、`src/corridor_bringup/config/corridor_params.yaml`（只新增导航键）。Windows 侧：`web/**`、`docs/**`。
- **不做范围**：真实机器人；多机；动态行人预测式避让（仍属 T-0004 未关闭 AC）；重做 T-0003 识别链路；改动 `/cmd_vel` 单一发布者与急停/限幅约束。

### 验收矩阵（2026-12-17 G8 收口：6/6 PASS）

| 编号 | 验收条款 | 验证方式 | 结论 |
| --- | --- | --- | --- |
| AC-N1 | 静态地图可用：`maps/corridor.pgm|yaml` 分辨率 0.05 m、覆盖 x∈[-10.2,10.2]、走廊/墙体/4 板/4 道具/2 篮球齐全 | 文件 + 栅格校验 | PASS（408×68 px，origin(-10.2,-1.7)，ASCII 栅格抽样障碍位置与 world 一致） |
| AC-N2 | `mode:=nav` 起场景后：`/map` 可用、`map→odom` 存在、TF 链完整、Nav2 生命周期节点全部 active、`/cmd_vel` 发布者 1 | 命令输出 | PASS（map/odom/base_footprint 链通，map_server/planner_server/controller_server/bt_navigator 全 active，`/cmd_vel` 1 发布者 1 订阅者） |
| AC-N3 | 点位导航：下发目标 ≤0.15 m 到达；多目标按队列逐个到达 | 实测 | PASS（单程 (-8,0)→(6.5,0.55) 误差 **0.108 m**、49.4 s；队列第二点 (-7.5,-0.55) 误差 **0.112 m**） |
| AC-N4 | 最短路径 + 避障：规划长度 ≤ 直线×1.30，与两篮球净距 ≥0.30 m | 路径点 + 轨迹解析 | PASS（规划 14.739 m vs 直线 14.510 m = **1.016**；最小球距 **0.405 / 0.466 m**；去程即从两球之间穿过） |
| AC-N5 | 安全：PAUSE 零速、RESUME 续走、STOP 停且清空、急停生效期间不位移且 START 返回 estop | 实测 | PASS（PAUSE 后 2 s 速度 0、4 s 漂移 0.016 m；RESUME 3 s 走 0.838 m；急停后漂移 0.016 m、START 返回 `estop`；STOP→IDLE 且 /nav/clear_goals 清队列） |
| AC-N6 | 默认入口不退化：`corridor.launch.py`（默认 `mode:=nav`）0 ERROR；旧固定航点巡检仅 `mode:=patrol` 启动 | 日志 | PASS（启动 0 ERROR；正常导航窗口 0 ERROR；仅 PAUSE/急停取消目标时 Nav2 产生 1 条 `bt_navigator ... Failed to get result` 取消日志） |

- **自测结论（2026-12-14）**：6 项全 PASS，证据见 `docs/evidence/t0008_nav/`、记录见 `docs/DEV_SELFTEST.md` §T-0008。
- **已知限制**：①地图为场景几何生成的**先验图**（非激光实测），改场景须同步改 `make_map_from_world.py` 并重生成；②定位用仿真里程计（world 同源），换真机需启用 AMCL 并解决其静止不更新 `map→odom` 的问题；③PAUSE/急停取消目标时 Nav2 会打 1 条 `Failed to get result` ERROR（取消路径日志，不影响停车）；④网页端到端点击复验受本机浏览器视口不可用阻塞，改为「网页同款 1 Hz 心跳」CLI 等价验证（`nav_web_emul.json`），点图设点已在浏览器实测通过。

- **交付物**：`corridor_navigation` 包（`config/nav2_params.yaml`、`config/slam_params.yaml`、`launch/nav.launch.py`、`launch/mapping.launch.py`、`scripts/nav_bridge_node.py`、`scripts/mapping_drive.py`、`maps/`）；`corridor_bringup` 的 `mode` 参数；看板点图设点与规划路径显示；`docs/DEV_SELFTEST.md` 章节与 `docs/evidence/t0008_nav/`。
- **与旧卡关系**：T-0004 的 P1 自动巡检（固定 9 航点）被本卡**替代**（用户 D-038 第②项），代码保留在 `corridor_patrol`，仅 `mode:=patrol` 启动，不再默认运行。
- **README 入口说明（2026-12-17，D-042 P2-7 落实）**：项目根新建 `README.md`，三行写清两个入口——`ros2 launch corridor_bringup corridor.launch.py`（= `mode:=nav`，Nav2 点位导航）与 `mode:=patrol`（固定航点巡检），并注明两者互斥、headless 用 `gui:=false use_rviz:=false`。
- **重置功能补齐（2026-12-17，D-055，用户反馈"点重置只有日志、画面无变化"）**：根因是控制面 `CMD_RESET` 只清 `progress/recognized/detail`，不给下游任何动作。现控制面接受 RESET 后发一次 `/inspection/reset`：`nav_bridge` 清空目标队列/计数并用 `/gazebo/set_entity_state` 把 `corridor_robot` 搬回出生点 `(-8.0, 0.0, yaw=0)`；`odom_path_publisher` 清空 `/trajectory`；`corridor_patrol` 重置任务；网页同时清本地 `plan/goals/path/nav` 残影。自检（headless、隔离域）：车先搬到 (1.5,0)+队列 1 点 → RESET 后 `/odom` **(-8.000, -0.000)**、`/nav/goals` **0**、`/trajectory` 只含回位后的点（max_x -8.00）、`/cmd_vel` **0.000**、state 保持 IDLE → **4/4 PASS**。
  **补充（同日后半段，用户反馈"车重置了但目标点没重置"）**：残留的是地图上的**蓝色规划线 + 绿色已走轨迹**——轨迹是网页本地 `state.path` 累积，之前没清；已补 `app.js` 重置时清 `path`、`rosbridge.js` 对 `/odom` 相邻帧位移 >1.0 m 判"传送"自动清轨迹且不计里程、`index.html` 脚本版本 `20261214a→20261217b`（否则浏览器用缓存旧 JS）。**浏览器实测通过**：开始→停止→重置后日志出现「已重置」，蓝线/绿轨迹全部消失，0 报错。复跑：`bash scripts/run_t0008_reset_check.sh`；记录见 `docs/DEV_SELFTEST.md` §T-0008 重置功能。
- **导航跟随/激光避障改造（2026-12-17，D-056，用户反馈"一直直走、不按目标点走、雷达避障没生效"）**：实测全局 `/plan` 已绕开篮球，但 Nav2 的 RPP 控制器不跟路径（`rotate_to_heading=true` 绕障后原地自转不停，`false` 又反向顶墙、两目标 `failed`）。改为 `nav_bridge` **自己闭环驱动**：20 Hz `/odom` 航向-距离控制 + `/scan` 前向 ±31.5° 扇区比例降速/让空侧转向（`0.80 m` 起降速、`0.34 m` 停车原地转），到点 0.18 m、到点/空队列立即发零速；`nav.launch.py` 把 Nav2 controller/behavior 的 `/cmd_vel` remap 到 `/nav/cmd_vel_unused` 防抢方向盘；`/plan` 改由导航桥发"剩余航线"供看板画蓝线。`/cmd_vel` 单一发布者、限幅、急停、租约、重置链路均不变。**实测（隔离域，两点 (0,0.55)→(5,0.55)）**：63 s 内 done=2 / failed=0，两点均 0.18 m 内到达，距篮球中心最近 **0.41 m**（表面距 ≈0.15 m，无接触），到点后 `/patrol/cmd_vel=(0,0)`。证据 `docs/evidence/t0008_nav/nav_follow_test.log`；复跑 `bash scripts/_run_nav_fix_iso.sh`。

- **全量 C++ 化（2026-12-19，D-058，用户要求"所有代码换成 C++"）**：运行时 Python 全部改写为 C++，接口/行为不变。①`nav_bridge_node.py`（366 行）→ `nav_bridge_node.cpp`（话题/服务/QoS/参数名/JSON 字段逐项同名）；②4 个 `*.launch.py` → `*.launch.xml`（参数默认值不变，7 个 `scripts/*.sh` 入口同步改 `.xml`）；③`gen_textures`、`make_map_from_world`、`sample_notice_detections` 三个工具转 C++，`src/` 下已无 Python；④`colcon build` 8 包全过、XML 启动 23 进程 0 ERROR、`make_map_from_world` 输出与仓库地图二进制一致、两点导航与 RESET 实测通过；⑤保留项：`spawn_entity.py`/`xacro` 属官方工具，网页 JS 为浏览器端。详见 `docs/DECISIONS.md` D-058。

---

## 附：RQ→DEV→QA→OPS 接力巡检记录

> 每轮重读本文件与 `TEAM.md` 后判定"RQ 是否有可交卡 / DEV 是否有待 QA 卡"，每轮最多推进一步；无动作时只留痕、不打扰。
> **2026-12-15 用户调整**：巡检改为**每 30 分钟**、按 **RQ → DEV → QA → OPS** 岗位顺序推进，每轮先判定"当前处于哪个岗"，只做该岗的一步。新规则全文见本节末尾「巡检任务说明（待粘进自动化任务）」。

| 轮次 | 时间 | RQ 有可交卡（已冻结 + 前置满足） | DEV 有待 QA 卡 | 接力动作 | 留痕 |
| --- | --- | --- | --- | --- | --- |
| R-01 | 2026-12-14 | 否 —— T-0003 已冻结但前置 `T-0002 PASS` 未满足；T-0004 待用户确认 4 项阈值；T-0008 的 AC 仍为草案 | 否 —— T-0002 停在 REVIEW 等 OPS G7 + 用户 G8（QA-R7 已 8/8 PASS）；T-0008 停在 REVIEW 等用户 G2/G8 | **无动作**（不自行改 PASS、不越权改 AC、不另起 Gazebo） | `reports/RELAY-R01.md` |
| R-02 | 2026-12-14 | 否 —— 与 R-01 同：无"AC 已冻结且前置满足"的卡（T-0002 仍 REVIEW、T-0003 前置未满足、T-0004 待用户确认、T-0008 AC 仍草案） | 否 —— 与 R-01 同：T-0002/T-0008 均停在 REVIEW 等 OPS/用户，无待 QA 的卡 | **无动作**（状态无变化；已有 `gzserver` PID 15046 在跑，不另起仿真） | `reports/RELAY-R02.md` |
| R-03 | 2026-12-14 | 否 —— 状态行与 R-02 完全一致，无新冻结卡（T-0002 仍 `REVIEW（QA-R7 8/8 PASS，待 OPS G7 与主控 G8）`） | 否 —— 无新的"已交付待 QA"卡（`reports/` 无新增 QA/OPS 报告，最新仍 `QA-R8`） | **无动作**（已有 `gzserver` PID 2711 在跑，不另起仿真；连续三轮同因：T-0002 的 G7/G8 未落 + 两处用户确认项未表态） | `reports/RELAY-R03.md` |
| R-04 | 2026-12-15 | 否 —— 看板无变化（T-0002 仍 `REVIEW（QA-R7 8/8 PASS，待 OPS G7 与主控 G8）`；T-0003 前置未满足；T-0004 待用户确认；T-0005/0006 前置未满足；T-0008 AC 仍草案） | 否 —— 无"已交付 + 自测 + 待 QA"的卡；`reports/` 自 R-03 起无新增 QA/OPS 报告 | **无动作**（无仿真在跑，但无获授权仿真动作；复核后确认 T-0005/0006 出卡需用户点头、T-0008 无口径缺口，RQ 不代行） | `reports/RELAY-R04.md` |
| R-05 | 2026-12-15 | **是 —— T-0004**：状态行 `DOING（AC 已冻结 D-037；D-041 补 AC-1 宽度规则 + AC-11）`，无待用户确认阈值，前置「T-0002 QA-R7 8/8 通过」成立 | 否 —— 无"已交付 + 自测 + 待 QA"的卡（T-0002/T-0008 仍等 OPS/用户；T-0004 R1 交付未过 AC） | **接力：交 DEV 继续实现 T-0004（修刹车 + 重测）**——新增 `brake_lead_s=0.40`、`blocked_width_m=0.88`、换侧滞回与倒车腾空间；AC-1 表面最小距 0.208 → **0.329 m**、接触 0，但整轮 320 s 超时（最长停车 22.8 s），AC-1 仍未过；AC-11 因 `detail` 接口未冻结受阻（开单 **RQ-05-01**，等用户/RQ）；卡维持 DOING，不转 REVIEW | `reports/RELAY-R05.md`、`docs/evidence/t0004/r2/` |
| R-06 | 2026-12-15 | 否 —— 无新增冻结卡（T-0003 仍等 `T-0002 PASS`；T-0008 AC 仍草案） | 否 —— 无"已交付 + 自测 + 待 QA"的卡（T-0004 仍 DOING 且 R2 自测未过；T-0002/T-0008 仍等 OPS/用户） | **无实质动作**（按新规则判定的「当前岗」= DEV：T-0004 差 AC-1 时长/停车与 AC-11 接口；同一轮按用户要求把巡检规则改为每 30 分钟、RQ→DEV→QA→OPS 顺序，并留痕；未起仿真、未改 AC） | 本条 + 下一节 |

### 巡检任务说明（2026-12-15 用户调整：每 30 分钟、RQ → DEV → QA → OPS）

> 用途：替换定时任务里的旧说明。本会话的工具集里**没有** `Schedule`（定时任务管理）能力，无法直接改写任务本身，故把替换文本留在项目文件内，由用户粘进自动化任务或在有该能力的会话里应用。旧任务在替换前仍按 RQ/DEV 两岗巡检。

```
「校园走廊公告栏多模态感知与内容识别」项目的 RQ→DEV→QA→OPS 顺序接力巡检（本机执行，每 30 分钟一次）。

位置与依赖：
- 项目文档在 Windows 目录 d:\Trae\校园走廊公告栏多模态感知与内容识别，其中 TASKS.md（卡片与状态）与 TEAM.md（岗位职责、交接与判归属规则）是唯一判定依据，另有 docs/ 与 reports/。
- 代码工作空间在 WSL 发行版 Ubuntu-22.04 的 /home/wyf/corridor_bulletin_ws，需要读写代码或跑仿真时用 `wsl -d Ubuntu-22.04` 进入。
- 定时任务本身不要在运行期间创建、修改、删除。

每轮按顺序执行：
1. 重新读 TASKS.md 与 TEAM.md 当前内容，确认各卡状态与交接规则；不要沿用上一轮的旧结论。
2. 判定「当前处于哪个岗」，按 RQ → DEV → QA → OPS 的顺序取第一个有活可干的岗：
   - RQ：有卡未冻结、或验收口径有缺口（缺"怎么测/什么算过"）。
   - DEV：有已冻结卡尚未交付（未写明自测结果，或状态未转 REVIEW）。
   - QA：有卡已交付待复验（状态 REVIEW 且尚无覆盖本轮结论的 reports/QA-R{n}.md）。
   - OPS：QA 已判 PASS 但缺 OPS 环境核对结论（干净构建 + 一条命令启动）。
   - 四岗都无活（全部等用户 G8）→ 本轮不动，只留痕。
3. 只推进该岗的一步（每轮最多一步，不跨岗并行）：
   - RQ：按 TEAM.md 的写法出卡或补口径，每条 AC 必须可判定、有"怎么测"与"什么算过"、证据落点；冻结权在用户，RQ 不得自行冻结。
   - DEV：按冻结卡在 WSL 实现并自测，自测结果如实写进 docs/DEV_SELFTEST.md（含未做到的部分），完成后把卡片状态转 REVIEW。
   - QA：按 AC 逐条黑盒复验，写 reports/QA-R{n}.md（逐条 PASS/FAIL + 证据 + 问题单 + 归属），不改代码、不放宽标准、不代用户判主观项。
   - OPS：在干净环境核对（删 build/install/log 从零构建 + 一条命令起 Gazebo/节点/RViz），把结论写进 docs/ENV.md；不改业务代码、不改场景、不调算法参数。
4. 把本轮判定（卡片号 + 状态行依据 + 当前岗）与是否接力、做了什么，写进 reports/RELAY-R{nn}.md 与 TASKS.md 对应卡片/变更记录区，并在看板「接力巡检记录」表加一行。

硬性约束：
- 不替用户做决定：AC 冻结、场景取舍、识别范围、接口大改、git 提交/推送、对外部署、主观效果，一律等用户。
- 不降低或改写已冻结的 AC；不跨岗位越权（RQ 不写功能代码，DEV 不改验收标准，QA 不改代码，OPS 不改业务逻辑）。
- 如果本机已有仿真在跑（OPS G7 或 QA 正在跑 Gazebo），不要同时再起第二个 Gazebo；该轮只做静态判定与纸面推进，仿真动作留到下一轮。
- 缺验收口径、前置未满足、需要用户确认参数时保持静默：不催促、不打扰，只记录「等用户确认」或「等前置」。
- 全过程静默：无动作或等待用户时不推送通知，只在项目文件里留痕。

参考现状（仅作起点，必须以文件当前内容为准）：T-0001/T-0007 已 PASS；T-0002 QA-R7 8/8 PASS、卡片 REVIEW 待 OPS G7 + 用户 G8；T-0003 已冻结但前置 T-0002 PASS 未满足；T-0004 已冻结（D-037/D-041），DEV 进行中，R2 表面距 0.329 m 达标但整轮超时、AC-11 待接口裁定；T-0008 自测完成待用户 G8。
```
