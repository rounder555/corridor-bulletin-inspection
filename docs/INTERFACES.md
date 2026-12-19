# INTERFACES · 接口冻结表（题目18）

> **冻结状态：已统一并经用户确认（2026-12-07；依据 D-007 → D-015 → D-016 → D-017/D-018）。**
> 本文件只有三种状态：**已冻结**（DEV 不得改名/删字段，QA 按此核验，OPS 不改）、**本轮基线**（已冻结且构成下一轮验收依据）、**未冻结**（仅占位，不得作为验收依据）。
> 改任何一项：先改本文件 → 用户确认（`TEAM.md` 2.4 第 4 项）→ 记入 `docs/DECISIONS.md`。
> 依赖技术约束见 `TEAM.md` 8.1：ROS 2 Humble + C++（ament_cmake）+ Gazebo Classic 11.10.2，`use_sim_time:=true`。

---

## 0. 冻结状态总表

| 节 | 内容 | 状态 | 依据 | 适用轮次 |
| --- | --- | --- | --- | --- |
| §1 | 话题名 / 类型 / 频率下限 / QoS | 已冻结 | G2 D-007 | T-0001 起全部 |
| §2 | `NoticeDetection` 字段 | 已冻结 | G2 D-007 | **T-0002 基线** |
| §2 | `NoticeResult` 字段 | 已冻结 | G2 D-007 | **不实现（T-0003 取消，D-044）** |
| §3 | frame 名与 TF 链 | 已冻结 | G2 D-007 + D-010 | T-0001 起全部 |
| §4 | 全部键名 | 已冻结 | G2 D-007 | 全部 |
| §4 | `sync.max_dt_ms = 50` | 已冻结（用户确认） | D-017 / D-018 | **T-0002 基线** |
| §4 | `camera.fps=20`、`lidar.fps=12` | 允许范围内取值，已记录 | D-011 / D-015 | T-0001 实测 |
| §4 | `recognition.conf_threshold = 0.6` | 已冻结 | D-031 | T-0003 基线 |
| §4 | `avoidance.min_distance_m=0.3`（按表面计）、`avoidance.max_linear_mps=0.5`、`avoidance.front_sector_deg=120`、`avoidance.react_latency_s=0.30`、`avoidance.max_stop_s=5.0`、`avoidance.time_budget_ratio=1.5`（2026-12-17 起仅记录、不判 FAIL，见 D-042） | 已冻结 | D-037 / D-042 | T-0004 基线 |
| §4 | `logging.rate_hz = 10` | 未冻结 | — | T-0005 冻结 |
| §5 | 记录字段清单与语义 | 已冻结 | G2 D-007 | **T-0005 基线** |
| §5 | rosbag 是否含 `/tf`、`/tf_static` | 未冻结 | — | T-0005 冻结 |
| §6 | 目录约定 | 已冻结 | G2 D-007 | 全部 |
| §7 | 三条启动入口命令 | 已冻结 | D-016 | T-0001 复验起 |
| §8 | 变更流程 | 已冻结 | G2 D-007 | 全部 |

底线：**只有「已冻结 / 本轮基线」条目可作为 QA 判定依据**。标「未冻结」的条目，QA 不得据其判 FAIL，DEV 也不得据其自证通过；若某轮需要它，先由 RQ 改本表再由用户确认。

---

## 1. 话题

| 话题 | 类型 | 发布方 | 订阅方 | 频率下限 | 备注 |
| --- | --- | --- | --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | Gazebo ray sensor | 感知、避让、RViz | 9 Hz | 360 点，0.1~10 m |
| `/camera/color/image_raw` | `sensor_msgs/Image` | Gazebo camera | 感知、识别、RViz | 14 Hz | 640×480，RGB8 |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | 同上 | 感知、识别 | 与图像同频 | K 必须与 `config/` 一致 |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Gazebo depth sensor | 感知、识别 | 14 Hz | 640×480，32FC1 或 16UC1（mm，需在 `config/` 注明） |
| `/camera/depth/points` | `sensor_msgs/PointCloud2` | 同上 | 感知、识别 | 5 Hz | frame 见第 3 节 |
| `/odom` | `nav_msgs/Odometry` | 差速驱动插件 | 避让、记录、RViz | 20 Hz | 输出 world 系位姿 |
| `/perception/notice_detections` | `corridor_interfaces/msg/NoticeDetection` | 感知 | 识别、记录 | 5 Hz | T-0002 交付 |
| `/perception/debug_image` | `sensor_msgs/Image` | 感知 | RViz（仅可视化） | 5 Hz | T-0002 可视化，640×480 rgb8，只在有候选的帧发布（D-029，用户 2026-12-13 批准；**不参与任何 AC 判定**） |
| `/recognition/notice_results` | `corridor_interfaces/msg/NoticeResult` | 识别 | 记录、RViz | — | **不实现（T-0003 取消，D-044）** |
| `/cmd_vel` | `geometry_msgs/Twist` | 避让 | 差速驱动插件 | 10 Hz | 峰值线速度 ≤ 0.5 m/s |
| `/tf`、`/tf_static` | `tf2_msgs/TFMessage` | 各节点 / robot_state_publisher | 全体 | — | 不可改名 |

**QoS 约定**：传感器类话题一律 `reliability=best_effort`、`depth=5`；`/odom`、自定义消息用 `reliable`、`depth=10`。QA 用 `ros2 topic info --verbose` 核对。
`/perception/debug_image` 例外：`reliable`、`depth=1`（大图防积压），同样不作为验收依据。

---

## 2. 自定义消息（新包 `corridor_interfaces`）

```
# corridor_interfaces/msg/NoticeDetection.msg
std_msgs/Header header          # stamp = 触发帧时间（仿真时钟），frame_id = 见第 3 节
string detection_id             # 帧内唯一，如 "f00123_d0"
uint8 candidate_type            # 1=公告栏  2=指示标识
float32[4] bbox_norm            # x_min, y_min, x_max, y_max，图像归一化 0~1
float32 depth_m                 # 深度相机中心距，无效填 -1.0
float32 range_m                 # 雷达测距，无效填 -1.0
float32 confidence              # 0.0~1.0
```

```
# corridor_interfaces/msg/NoticeResult.msg
std_msgs/Header header          # frame_id = map
string notice_id                # notice_01 ~ notice_04；未知填 ""
string notice_text              # 纹理对照表里的标题文本；未知填 ""
float32 confidence              # 0.0~1.0
geometry_msgs/PoseStamped pose  # 公告栏中心在世界系的位置与朝向
uint8 status                    # 0=OK  1=LOW_CONF  2=UNKNOWN
```

**约束**：`status != 0` 的结果也必须发布，不得静默丢弃（对应 T-0003 AC-3）。

---

## 3. TF 与命名

必须存在的链路：

```
map → odom → base_footprint → base_link → laser_link
                                        → camera_link → camera_color_optical_frame
                                                      → camera_depth_optical_frame
```

| 项 | 冻结值 |
| --- | --- |
| 世界系 | `map` |
| 里程计系 | `odom` |
| 底盘投影 / 底盘 | `base_footprint` / `base_link` |
| 雷达 | `laser_link` |
| 相机安装 | `camera_link` |
| 彩色光学系 | `camera_color_optical_frame` |
| 深度光学系 | `camera_depth_optical_frame` |
| 点云 `frame_id` | `camera_depth_optical_frame` |
| 雷达 `frame_id` | `laser_link` |
| 图像 `frame_id` | `camera_color_optical_frame` |

- 光学系遵循 REP-103（z 向前、x 向右、y 向下），由 `camera_link` 的静态变换给出。
- `map → odom` 本轮可以是静态单位变换，但**必须存在**，不得靠节点内部坐标替代。
- 任何 `frame_id` 改名都算接口变更。

---

## 4. 参数（`config/corridor_params.yaml`，键名冻结、值可调）

| 键 | 含义 | 默认 / 允许范围 |
| --- | --- | --- |
| `camera.width`、`camera.height` | 彩色与深度分辨率 | 640 × 480（不得超过） |
| `camera.fps` | 相机帧率 | 15 |
| `lidar.samples` | 雷达采样点数 | 360 |
| `lidar.range_min`、`lidar.range_max` | 雷达量程 | 0.1 / 10.0 m |
| `lidar.fps` | 雷达频率 | 10 |
| `sync.max_dt_ms` | 彩色-深度最大允许时间差 | 50 ms（**T-0002 基线·已冻结**，D-018） |
| `recognition.conf_threshold` | 低置信度阈值 | 0.6（已冻结，D-031） |
| `avoidance.min_distance_m` | 最小安全距离（车体到障碍物表面） | 0.3 m（已冻结，D-037） |
| `avoidance.max_linear_mps` | 峰值线速度 | 0.5 m/s（已冻结） |
| `logging.rate_hz` | 结构化日志频率 | 10 |

> 注：本节「键名冻结、值可调」。本轮实现取值 `camera.fps=20`、`lidar.fps=12`（为在软件渲染环境下满足 AC-5 的 ≥14 / ≥9 Hz 实测下限，见 DECISIONS D-011），键名与话题/frame 未变，属允许范围内的取值调整，不构成接口变更。只有标「T-000x 基线」的数值已冻结，其余数值在该轮开工前由 RQ 冻结。

---

## 5. 记录字段（CSV / JSONL，一行一条）

```
timestamp, record_type, frame_id, robot_x, robot_y, yaw,
linear_vel, angular_vel,
notice_id, notice_text, confidence, notice_status,
notice_x, notice_y, notice_z,
aligned_rgb_depth_dt_ms
```

| 字段 | 说明 |
| --- | --- |
| `timestamp` | 仿真时钟，秒，保留 3 位小数 |
| `record_type` | `state`（周期性状态）/ `recognition`（识别事件） |
| `frame_id` | 位姿参考系，固定 `map` |
| `notice_id` / `notice_text` / `notice_x/y/z` | 无识别结果时留空，不得填 0 冒充 |
| `notice_status` | 与 `NoticeResult.status` 同义：0/1/2 |
| `aligned_rgb_depth_dt_ms` | 该条所用数据对的时间差，单位 ms |

- 频率 ≥ 10 Hz（`state` 行）。
- 文件命名 `run_YYYYmmdd_HHMMSS.csv`，落盘 `<ws>/logs/`。
- rosbag 落盘 `<ws>/bags/`，录制话题 = 第 1 节中除 `/tf`、`/tf_static` 外的全部话题（是否含 `/tf`、`/tf_static` 未冻结，T-0005 开工前冻结）。
- 两个目录都不入仓库，文件内不得出现密钥、Token、个人路径。

---

## 6. 目录约定（摘要，完整版见 `TEAM.md` 5.4）

```
<ws>/src/corridor_<pkg>/          package.xml / CMakeLists.txt / src / include /
                                  launch / config / rviz / urdf / worlds / models
<ws>/scripts/                     OPS 维护的启动脚本
<ws>/bags/  <ws>/logs/            记录落盘，不入库
d:\Trae\校园走廊公告栏多模态感知与内容识别\
    TEAM.md  TASKS.md
    docs/    REQUIREMENTS 类文档（本文件、ENV.md）
    reports/ QA 报告
```

- `launch/`、`rviz/`、`urdf/`、`worlds/`、`models/` 必须在包内，并通过 `install(DIRECTORY ...)` 装到 `share/<pkg>/`。
- 代码不放 `/mnt/d`。

---

## 7. 启动入口（2026-12-07 冻结，D-016）

| 用途 | 冻结命令 | 实现位置 |
| --- | --- | --- |
| 场景 + 机器人 + 传感器（QA 判 AC-1~AC-9、AC-11 的入口） | `ros2 launch corridor_bringup corridor.launch.py` | `corridor_bringup/launch/corridor.launch.py` |
| 仅场景层（G7 允许的辅助入口） | `ros2 launch corridor_gazebo gazebo.launch.py` | `corridor_gazebo/launch/gazebo.launch.py` |
| 一键全流程（含 Gazebo GUI + 节点 + RViz2，AC-12） | `bash <ws>/scripts/start_corridor.sh` | `<ws>/scripts/start_corridor.sh`（OPS 维护，内部 exec 第一条命令） |

约束：

- 上述三个入口名**已冻结**，DEV 不得改名或删除；需要调整结构时用 `IncludeLaunchDescription` 包装，保持入口名不变。
- AC-1 的判定命令为第一条，QA 与 OPS 必须用同一条命令取证；`ros2 launch corridor_gazebo gazebo.launch.py` 只作排障用，不能替代 AC-1 取证。
- 不再要求存在 `world.launch.py`；`corridor_*` 通配写法作废（原 AC-1 表述已于 2026-12-07 由 RQ 裁决修正）。

## 8. 控制面（2026-12-13 已冻结，D-023）

设计全文见 `docs/CONTROL.md`。以下名称、字段、默认值均已冻结，QA 可按此判定。

| 项 | 名称 | 类型 | 状态 |
| --- | --- | --- | --- |
| 服务 | `/inspection/command` | `corridor_interfaces/srv/InspectionCommand` | 已冻结 |
| 服务 | `/inspection/estop` | `corridor_interfaces/srv/EmergencyStop` | 已冻结 |
| 话题 | `/inspection/state` | `corridor_interfaces/msg/InspectionState`（≥5 Hz，transient_local） | 已冻结 |
| 话题 | `/control/cmd_vel` | `geometry_msgs/Twist` | 已冻结 |
| 话题 | `/control/heartbeat` | `std_msgs/Empty`（1 Hz） | 已冻结 |
| 话题 | `/inspection/enabled` | `std_msgs/Bool`（transient_local） | 已冻结 |
| 话题 | `/inspection/reset` | `std_msgs/Empty`（transient_local；RESET 时由控制面发一次） | **新增**（D-055，2026-12-17）：`nav_bridge` 清目标队列并把车搬回起点、`odom_path_publisher` 清 `/trajectory`、`corridor_patrol` 清任务 |
| 话题 | `/patrol/cmd_vel` | `geometry_msgs/Twist`（patrol → 控制面；仅 RUNNING 下限幅转发到 `/cmd_vel`） | **已冻结**（D-035，2026-12-14） |
| 参数 | `control.max_linear_mps=0.50`、`control.default_speed_mps=0.30`、`control.max_angular_rps=0.80`、`control.watchdog_s=1.50`、`control.estop_hold_s=0.50`、`control.sim_only=true` | — | 已冻结 |

约束（提案中不可裁剪的部分）：限幅、心跳看门狗、急停强制零速、单客户端互斥、`sim_only` 保护。详细条款与 AC-C1–AC-C8 见 `CONTROL.md`。

## 9. 导航接口（2026-12-14，D-038）

| 项 | 名称 | 类型 | 说明 |
| --- | --- | --- | --- |
| 话题 | `/goal_pose` | `geometry_msgs/PoseStamped`（`frame_id=map`） | 看板点图设点 → 导航桥；可连续追加，最多排队 20 个 |
| 话题 | `/nav/goals` | `nav_msgs/Path`（`map`） | 导航桥回显「当前目标 + 队列」，看板据此画目标点 |
| 话题 | `/nav/status` | `std_msgs/String`（JSON） | `{"state","enabled","index","total","remaining_m","done","failed"}`，2 Hz；state ∈ idle/navigating/paused/succeeded |
| 话题 | `/plan` | `nav_msgs/Path`（`map`） | 导航桥发布的**剩余航线**（当前位置 → 当前目标 → 队列各点，2 cm 插值），看板画实线（D-056 起由 `nav_bridge` 发，不再是 Nav2 planner 输出） |
| 话题 | `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | 导航模式下的定位结果，看板用它画机器人位置（优先于 `/odom`） |
| 服务 | `/nav/clear_goals` | `std_srvs/Empty` | 清空目标队列（运行中会先取消当前目标） |
| 订阅 | `/inspection/reset` | `std_msgs/Empty` | D-055：收到即清队列 + `set_model_state` 把 `corridor_robot` 搬回出生点 `(-8.0, 0.0, yaw=0)` |
| 订阅 | `/odom`、`/scan` | `nav_msgs/Odometry`、`sensor_msgs/LaserScan` | D-056：导航桥直接闭环驱动用的位姿与激光（前向 ±31°、左右 17~69° 扇区取最近距离判避障） |
| 输出 | `/patrol/cmd_vel` | `geometry_msgs/Twist` | D-056：导航桥以 20 Hz 发布速度，经控制面限幅转发；Nav2 controller/behavior 的 `/cmd_vel` 已 remap 到 `/nav/cmd_vel_unused` |
| 动作 | `navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | **自 D-056 起导航桥不再使用**（Nav2 的 RPP 在本仿真里跟踪不收敛），保留动作服务器以备后续接入 |
| 参数文件 | `corridor_navigation/config/nav2_params.yaml`、`slam_params.yaml` | — | 导航/建图参数 |
| 启动入口 | `ros2 launch corridor_bringup corridor.launch.py mode:=nav|map|patrol` | — | `nav`（默认）= 静态图 + AMCL + Nav2；`map` = slam_toolbox 建图；`patrol` = 旧固定航点巡检 |

约束：导航模式下 `map→odom` 由 AMCL 发布（建图模式由 slam_toolbox 发布），**不再启动** T-0001 的静态 `map→odom`；速度输出按 D-056：`nav_bridge` → `/patrol/cmd_vel`（Nav2 的 controller/behavior 已 remap 到 `/nav/cmd_vel_unused`），`/cmd_vel` 仍只有 `inspection_control` 一个发布者（D-035 / D-038 / D-056）。

## 10. 变更流程

1. 任何一方提出 → 写进本文件对应表格并标注 `[提案]`。
2. RQ 复核，确认不影响已有 AC；影响则同步改 `TASKS.md` 的 AC。
3. 用户确认后去掉 `[提案]`，记入 `docs/DECISIONS.md`（编号 D-xxx）。
4. 未走完 1~3 的任何改动，QA 一律按旧版核验并开单。
