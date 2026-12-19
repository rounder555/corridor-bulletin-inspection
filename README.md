# 校园走廊公告栏多模态感知与巡检

基于 **ROS 2 Humble + Gazebo Classic 11** 的校园走廊巡检仿真：机器人在 20×3×3 m 走廊中沿航点巡检 4 块公告栏，使用激光雷达做反应式避障，并通过 RViz 与网页监控端实时查看轨迹、点云、相机画面与运行状态。

## 功能

| 模块 | 内容 |
| --- | --- |
| 场景 | 走廊墙面、公告栏 ×4（纹理区分）、垃圾桶、花盆、窗户、地面安全标线、指示标识、简易行人 |
| 感知 | 激光雷达（`/scan`）走廊边界与障碍；彩色 + 深度相机对齐；公告栏候选区域检测（区域级） |
| 巡检 | 航点路径跟随、4 个停靠点减速对准、纯激光反应式避障（前向 ±60°，车体到障碍表面 ≥0.30 m） |
| 控制面 | 状态机（IDLE/RUNNING/PAUSED/MANUAL/FAULT）、速度限幅、心跳看门狗、急停 |
| 记录 | rosbag（9 个话题）+ 10 Hz 结构化 CSV 日志 + 轨迹保留 2000 s |
| 展示 | RViz 配置；网页监控端（本地模拟 / rosbridge 两种数据源） |

## 环境要求

- Ubuntu 22.04（WSL2 可用）
- ROS 2 Humble
- Gazebo Classic 11
- 可选：`ros-humble-rosbridge-suite`（网页接真实数据）、`ros-humble-navigation2` `ros-humble-slam-toolbox`

## 编译

```bash
mkdir -p ~/corridor_ws && cp -r src scripts docs ~/corridor_ws/
cd ~/corridor_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## 运行

```bash
# 带 Gazebo GUI 与 RViz
ros2 launch corridor_bringup corridor.launch.py

# 无界面（QA / 录制用）
ros2 launch corridor_bringup corridor.launch.py gui:=false use_rviz:=false

# 一键脚本
bash scripts/start_corridor.sh
```

网页监控端：

```bash
python -m http.server 8123 --directory web
# 浏览器打开 http://127.0.0.1:8123/
```

网页默认数据源为 `ROS 2 / rosbridge`；未启动 ROS 时在页面顶栏切到「本地模拟」即可浏览演示流程。接真实数据需另起：

```bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9091
```

## 目录结构

```text
src/
├── corridor_interfaces/    自定义消息与服务定义
├── corridor_description/   机器人 URDF/xacro、传感器、TF
├── corridor_gazebo/        走廊场景 world 与模型
├── corridor_perception/    公告栏候选检测（C++）
├── corridor_patrol/        巡检路径跟随与避障（C++）
├── corridor_control/       控制面：状态机/限幅/看门狗/急停（C++）
├── corridor_navigation/    SLAM 与 Nav2 集成（Python + 配置）
└── corridor_bringup/       launch 入口、记录、轨迹、行人驱动
scripts/                    启动、评测、录制脚本
docs/                       接口冻结表、控制面、环境、决策记录、验收任务
web/                        网页监控端（纯静态，零依赖）
```

## 话题与服务（摘要）

| 名称 | 类型 | 说明 |
| --- | --- | --- |
| `/scan` `/odom` `/camera/*` | 标准消息 | 传感器输入 |
| `/perception/notice_detections` | `corridor_interfaces/NoticeDetection` | 公告栏候选区域与实测距离 |
| `/patrol/cmd_vel` | `geometry_msgs/Twist` | 巡检节点请求速度 |
| `/cmd_vel` | `geometry_msgs/Twist` | 控制面限幅后下发给底盘（唯一发布者） |
| `/inspection/command` | `corridor_interfaces/InspectionCommand` | 开始/暂停/继续/停止/调速/切换手动 |
| `/inspection/state` | `corridor_interfaces/InspectionState` | 状态、模式、限速、进度、空闲距离 |
| `/inspection/estop` | `corridor_interfaces/EmergencyStop` | 急停与解除 |

完整字段见 `docs/INTERFACES.md`。

## 已知限制

- **公告栏内容识别未实现**：不输出 `/recognition/notice_results`，仅输出候选区域（题目中的“识别公告内容”一项未做）。
- rosbag 不含 `/tf`、`/tf_static`，回放时坐标系链不完整，只适合抽数比对。
- 定位使用里程计 + 航点，长距离存在累积漂移；轨迹贴合度判据见 `docs/TASKS.md` AC-12。
- 网页默认数据源为 rosbridge，未连 ROS 时需手动切换为「本地模拟」。

## 文档

- `docs/INTERFACES.md`：话题/消息/参数冻结表
- `docs/CONTROL.md`：控制面设计
- `docs/ENV.md`：环境搭建与故障排查（含 WSLg 白屏处置）
- `docs/DECISIONS.md`：关键决策记录
- `docs/TASKS.md`：任务卡与验收标准（AC）
