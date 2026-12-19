# ENV · 环境与启动说明

> 岗位：OPS ｜ 版本：**R2 定稿（2026-12-07，G7 环境核对后）** ｜ 历史：R1 初版 2026-11-21（QA-R1-02 / QA-R1-03）
> 对应任务：T-0001 收口（G7 环境核对）；T-0006「干净环境从零复现」仍待后续轮次
> 适用范围：WSL 发行版 `Ubuntu-22.04`（用户 `wyf`），工作空间 `/home/wyf/corridor_bulletin_ws`
> **仍未做 OS 级全新复现**：G7 做的是「零构建产物 + 无 ROS 环境变量」复现，未在全新 WSL 发行版从零 `apt` 安装（见第 8 节第 1 条）。

---

## 1. 环境基线（实测）

| 项 | 实测值 |
| --- | --- |
| WSL 发行版 | Ubuntu 22.04.5 LTS (jammy)，内核 `6.18.33.2-microsoft-standard-WSL2` |
| 用户 / 工作空间 | `wyf` / `/home/wyf/corridor_bulletin_ws`（D-002 已确认） |
| ROS 2 | Humble，`/opt/ros/humble`（apt，USTC 镜像） |
| 仿真器 | Gazebo Classic **11.10.2**（`gzserver` / `gzclient`） |
| gazebo_ros | 3.9.0（`ros-humble-gazebo-ros`） |
| RViz2 | 11.2.29 |
| 图形 | WSLg（`DISPLAY=:0`、`WAYLAND_DISPLAY=wayland-0`、`XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir`）；无 `/dev/dri`，软件渲染 |
| 资源 | 16 核 / 6 GiB 内存 / 根分区 931 GB 可用 |

---

## 2. 依赖清单

### 2.1 已有（本项目不动）

`ros-humble-desktop`、`ros-humble-gazebo-ros*`、`ros-humble-rviz2`、`colcon`、`rosdep`、`python3-opencv`、`numpy`、`PIL`、`scipy`、`libpcl-dev`、`ros-humble-pcl-conversions`。

### 2.2 本轮新增安装（OPS，为 QA-R1-02 截图能力）

安装命令（需要 root；本机 `wyf` 的 sudo 需密码，故从 Windows 侧以 root 进入）：

```powershell
wsl -d Ubuntu-22.04 -u root -- apt-get install -y imagemagick x11-apps x11-utils x11-xserver-utils xdotool
```

| 包 | 版本 | 用途 |
| --- | --- | --- |
| `imagemagick` | 8:6.9.11.60+dfsg-1.3ubuntu0.22.04.5 | `import` / `identify`：窗口截图与尺寸校验 |
| `x11-apps` | 7.7+8build2 | `xwd`、`xwininfo`：窗口树排查 |
| `x11-utils` | 7.7+5build2 | `xdpyinfo`：屏尺寸/位深 |
| `x11-xserver-utils` | 7.7+9build1 | `xrandr` 等 |
| `xdotool` | 1:3.20160805.1-4 | 按标题查找可见窗口 id |

> 均为本机环境依赖，不改动 `src/`、不改场景、不改接口。`xvfb` 曾试装，验证不需要后已卸载。

### 2.3 第二批（2026-12-07，无 GPU 时浏览器实时查看）

本机无 `/dev/dri`，WSLg 把 Gazebo/RViz 窗口标为 `[WARN:COPY MODE]` 且 Windows 侧白屏（见第 8 节第 8 条）。为让用户/QA 能实时查看，追加安装：

```powershell
wsl -d Ubuntu-22.04 -u root -- apt-get install -y xvfb x11vnc novnc python3-websockify
```

| 包 | 版本 | 用途 |
| --- | --- | --- |
| `xvfb` | 2:21.1.4-2ubuntu1.7~22.04.16 | 虚拟屏 `:99`，绕开 WSLg 呈现问题 |
| `x11vnc` | 0.9.16-8 | 把虚拟屏转成 VNC 流 |
| `novnc` | 1:1.0.0-5 | 浏览器端 VNC 客户端（`/usr/share/novnc`） |
| `python3-websockify` | 0.10.0+dfsg1-2build1 | VNC → WebSocket，端口 6080 |

### 2.4 明确不安装（按 D-001 / D-004）

`ros-humble-pcl-ros`、`pytesseract` / Tesseract C++、`easyocr`、`pyzbar`、`ros_gz*`。

---

### 2.5 rosbridge 网页桥（2026-12-11 安装，2026-12-13 G7 复核）

安装命令（需要 root，走 Windows 侧 root 进入）：

```powershell
wsl -d Ubuntu-22.04 -u root -- apt-get install -y ros-humble-rosbridge-suite
```

| 包 | 版本 | 用途 |
| --- | --- | --- |
| `ros-humble-rosbridge-suite` | 2.0.8-1jammy.20261105 | WebSocket 桥，含 `rosbridge_library`、`rosapi`、`rosbridge_server` |

启动：**默认随一键脚本一起起**（`corridor.launch.py` 的 `web` 默认 `true`，`rosbridge_port` 默认 `9091`）。手动起的等效命令（需先 source 工作空间，否则自定义消息 `corridor_interfaces` 无法导入）：

```bash
source /opt/ros/humble/setup.bash
source ~/corridor_bulletin_ws/install/setup.bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9091
```

端口说明：项目网页使用 **9091**（`web/js/config.js` 已对齐）。9090 保留给历史页面/其他工具，避免与残留标签页争抢带宽。

验证口径（2026-12-13 实测）：

- 启动后 `ss -ltn | grep 9091` 有监听（`0.0.0.0` 与 `[::]`）
- Windows 侧 `Test-NetConnection 127.0.0.1 -Port 9091` → `TcpTestSucceeded: True`
- `curl http://127.0.0.1:9091/` 返回 `400 Bad Request`（`TornadoServer/6.1`）属**正常**，该端口只接受 WebSocket Upgrade
- 浏览器页面状态栏出现「rosbridge 已连接 ws://127.0.0.1:9091」

注意：

- 默认监听 `0.0.0.0`，WSL2 localhost 转发可直连；若被防火墙拦截，再放行入站端口。
- 图像走原始 `sensor_msgs/Image`，**不要设 `compression: png`**：该版本 rosbridge 会静默不下发图像。
- 单客户端取图建议 `throttle_rate ≥ 1000`（1 fps）。640×480 rgb8 单帧约 1.37 MB，多客户端/后台标签页会触发 `Write queue full, dropping outgoing message`，进而拖慢 odom/scan；网页已按"标签页隐藏即退订相机"处理。
- 页面脚本带 `?v=` 版本号（`index.html`），改 JS 后需同步改版本号，否则浏览器缓存旧逻辑。
- 不要从一次性 `wsl.exe` 命令里用 `setsid nohup ... &` 拉起（实测进程被回收、日志为空）；要么交互终端运行，要么挂在持续会话里。
- 网页端 `web/js/config.js` 的 `dataSource` 已为 `rosbridge`；`/recognition/notice_results` 依赖 T-0003，未实现前该面板无数据属正常。

## 3. 构建

```bash
cd /home/wyf/corridor_bulletin_ws
source /opt/ros/humble/setup.bash        # 非交互 shell 不会自动 source
colcon build --symlink-install
```

预期：`Summary: 4 packages finished`（`corridor_interfaces` / `corridor_description` / `corridor_gazebo` / `corridor_bringup`）。
2026-12-07 G7 复测（删除 `build/ install/ log/` 后从零构建）：`Summary: 4 packages finished [31.6s]`，0 error，与 QA-R4 的 AC-11 一致。

---

## 4. 一键启动（AC-12 交付物）

脚本：`<ws>/scripts/start_corridor.sh`（由脚本自身位置推导工作空间，无绝对路径硬编码）

```bash
bash /home/wyf/corridor_bulletin_ws/scripts/start_corridor.sh            # Gazebo GUI + 节点 + RViz2
bash /home/wyf/corridor_bulletin_ws/scripts/start_corridor.sh --headless # 仅 gzserver + 节点
bash /home/wyf/corridor_bulletin_ws/scripts/start_corridor.sh --no-rviz  # GUI + 节点，不起 RViz2
bash /home/wyf/corridor_bulletin_ws/scripts/start_corridor.sh --build    # 先构建再启动
bash /home/wyf/corridor_bulletin_ws/scripts/start_corridor.sh gpu_accel:=false   # 其余参数透传 launch
```

退出码：`2` = 未找到 `/opt/ros/humble`；`3` = 工作空间未构建；`4` = 无图形环境（`DISPLAY`/`WAYLAND_DISPLAY` 均为空）。

脚本内固定做的事：① 显式 `source /opt/ros/humble/setup.bash`；② 校验并 `source <ws>/install/setup.bash`；③ GUI 请求时检查图形环境；④ `exec ros2 launch corridor_bringup corridor.launch.py`。

### 4.1 实测结果

| 场景 | 结果 | 证据 |
| --- | --- | --- |
| **G7：零构建产物 + 干净终端**（2026-12-07，`env -i`，`ros2` 不在 PATH，`--headless`） | 从零构建后启动成功；`/clock` **49.88 Hz**、`/scan` **11.89 Hz**、`/odom` **99.88 Hz**；节点 **14** 个（含 `world_properties_server`）；`/gazebo/get_world_properties` 返回 `success=True`、24 个模型；日志 `[ERROR]` **0** | `<ws>/logs/g7_build.log`、`g7_headless.log` |
| **G7：GUI 全链路**（2026-12-07） | `gzserver` + `gzclient` + 全部节点 + `rviz2` 全部存活；`capture_window.sh` 抓取 RViz（103 KB）与 Gazebo（75 KB）成功；`[ERROR]` **0** | `<ws>/logs/g7_gui.log`、`g7_rviz.png`、`g7_gazebo.png` |
| R1：干净终端 headless（2026-11-21，历史值） | `/clock` 49.9 Hz、`/scan` 11.89 Hz；`[ERROR]` 0 | `<ws>/logs/ac12_clean.log` |
| `--help` | 正常打印用法 | — |

`/rviz` 实际订阅：`/camera/color/image_raw`、`/scan`、`/trajectory`、`/robot_description`、`/clock`。

### 4.2 网页控制台（T-0007，2026-12-13 G7 实测）

`corridor.launch.py` 默认 `web:=true`，控制面节点与 `rosbridge_websocket`（9091）随一键脚本一起起。看板静态页在 **Windows 侧** `web/`（项目根），需另起静态服务器：

```bash
cd "/mnt/d/Trae/校园走廊公告栏多模态感知与内容识别/web"
python3 -m http.server 8088 --bind 0.0.0.0     # 前台，Ctrl+C 收尾
```

Windows 浏览器打开 `http://localhost:8088/index.html`。

端口说明：
- **8080 在本机已被另一个项目（页面标题「声景邮局」）占用，不要用**；本项目看板统一用 **8088**。
- 9091 三处一致：`corridor.launch.py` 的 `rosbridge_port` 默认值、`web/js/config.js` 的 `ws://127.0.0.1:9091`。
- `curl http://127.0.0.1:9091/` 返回 400 属正常（只接受 WebSocket Upgrade）。

实测（2026-12-13，headless 仿真 + 看板）：
- WSL 内 `curl 127.0.0.1:8088/index.html` → 200，`<title>校园走廊巡检监控 · Corridor Inspection Console</title>`
- Windows 侧 `Invoke-WebRequest http://localhost:8088/index.html` → 200（4499 bytes）；`Test-NetConnection 127.0.0.1 -Port 9091` → True
- 浏览器实测：状态文案「空闲 · idle · 0.30 m/s」，状态栏「rosbridge 已连接 ws://127.0.0.1:9091」，巡检日志「已连接 rosbridge」

---

## 5. WSLg 截图能力（QA-R1-02 交付物）

### 5.1 结论

- **根窗口抓取不可用**：`import -window root` 报 `Resource temporarily unavailable`，`xwd -root` 报 `BadMatch`（与 QA-R1 报告 2.3 节同根因：Xwayland rootless + 无合成器回读）。
- **逐窗口抓取可用**：`xdotool search --onlyvisible --name <关键字>` 取窗口 id，再 `import -window <id>`，**GL 内容可正常回读**（Gazebo 与 RViz2 均实测通过）。

### 5.2 脚本

`<ws>/scripts/capture_window.sh`

```bash
bash scripts/capture_window.sh --list                    # 列出可见窗口 id / 尺寸 / 标题
bash scripts/capture_window.sh out/rviz.png RViz         # 按标题抓取 RViz2
bash scripts/capture_window.sh out/gazebo.png Gazebo     # 按标题抓取 Gazebo GUI
```

依赖 `xdotool` + `imagemagick`（见 2.2）。窗口不存在或不可见时退出码 `6`。

### 5.3 使用约束

- 窗口必须是**已映射且可见**状态（GUI 启动后约 25~35 s 再抓；期间不要最小化）。
- 截图为窗口自身尺寸（RViz 1200×800；Gazebo 由窗口大小决定），不含 Windows 装饰边框。
- 同一标题多个窗口时取第一个；可用 `--list` 确认 id。

### 5.4 能力样例（OPS 拍摄，非 QA 判定证据；2026-12-07 G7 重拍）

| 文件 | 内容 |
| --- | --- |
| `docs/evidence/ops_capture_rviz.png` | RViz2：Displays 五项（Grid/RobotModel/TF/LaserScan/Image/Path）全部勾选、`Global Status: Ok`、Image 面板有走廊画面、LaserScan 与 Path 可见 |
| `docs/evidence/ops_capture_gazebo.png` | Gazebo GUI：侧栏 World/Layers/Models、3D 视图渲染正常 |

> AC-8 / AC-9 的正式截图仍由 QA 在复验时自行拍摄与判定；OPS 只提供能力。

### 5.5 无 GPU / WSLg 白屏时的浏览器实时查看

脚本：`<ws>/scripts/browser_view.sh`

```bash
bash <ws>/scripts/browser_view.sh                 # 默认 6080 端口
bash <ws>/scripts/browser_view.sh --port 6081
bash <ws>/scripts/browser_view.sh --stop          # 停仿真 + x11vnc + websockify + Xvfb
```

浏览器打开：`http://localhost:6080/vnc.html?autoconnect=1&resize=scale`

做法：`Xvfb :99`（1920×1080，`LIBGL_ALWAYS_SOFTWARE=1`）→ 在其中启动 `start_corridor.sh gpu_accel:=false` → Gazebo 左 1120 宽、RViz 右 800 宽 → `x11vnc -localhost` + `websockify 0.0.0.0:6080`。

实测（2026-12-07）：Xvfb/Gazebo/RViz/x11vnc/websockify 全部在线，`curl localhost:6080/vnc.html` 返回 200，虚拟屏根窗口截图为正常场景 + RViz 面板。

注意：
- 启动 `x11vnc` 前必须 `env -u WAYLAND_DISPLAY -u XDG_SESSION_TYPE`，否则 0.9.16 版检测到 Wayland 直接退出（脚本已处理）。
- 浏览器里看到的 Gazebo 默认机位在走廊外侧（Gazebo GUI 不认 `~/.gazebo/gui.ini` 的 `[camera] pose`，`gz camera` 在 11 也不支持设位姿），需在窗口内用鼠标拖拽进入走廊（左键旋转、中键平移、滚轮缩放）。
- 该实例与 WSLg 桌面窗口无关；关浏览器不会停仿真，要用 `--stop` 收尾。

---

## 6. 常见报错与处理

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| `source setup.bash: AMENT_TRACE_SETUP_FILES: unbound variable` | shell 开了 `set -u` 后 source ROS 脚本 | 启动脚本已在 source 期间 `set +u`，source 后再 `set -u` |
| `ros2 topic hz` 测不到相机/雷达数据 | 订阅默认 RELIABLE，插件发布为 BEST_EFFORT | 用 rclpy BEST_EFFORT 计数器（与 QA-R1 方法一致） |
| `QStandardPaths: wrong permissions on runtime directory /mnt/wslg/runtime-dir` | WSLg 权限 0777 | 无害告警，不处理 |
| `import -window root` 失败 / `BadMatch` | Xwayland rootless，根窗口不可 `X_GetImage` | 改用逐窗口抓取（第 5 节）；若标题出现 `[WARN:COPY MODE]`，先按下一行重启 WSL |
| **GUI 白屏 / 窗口标题带 `[WARN:COPY MODE]` / Windows 侧截图只得到桌面背景** | WSLg 的 RDP RAIL 会话卡在 COPY MODE：窗口句柄存在（`RAIL_WINDOW`、可见、未 cloaked），但画布从不呈现，`CopyFromScreen`/`PrintWindow` 都拿不到内容，X 侧 `XGetImage` 同样 `BadMatch` | **`wsl --shutdown` → 重新进入发行版 → 再启动 GUI**。实测重启后标题恢复为 `RViz (Ubuntu-22.04)`（无前缀），Gazebo/RViz 均正常呈现且 `CopyFromScreen` 可直接截取（证据：`reports/evidence/ops_wslg_fix_*.png`） |
| 重启后仍需截图取证 | — | `scripts/capture_window.sh` 仍可用；两种方式并存 |
| `rosbridge` 端口 9090 连不上 | 未启动，或进程随一次性 `wsl.exe` 会话被回收 | 在交互终端重新 `ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9090`；Windows 侧用 `Test-NetConnection 127.0.0.1 -Port 9090` 确认（返回 400 的正常说明见 2.3） |
| GUI 窗口抓不到 | WSLg GUI 窗口未就绪或已最小化 | 等待 30 s，`capture_window.sh --list` 确认 |
| 进程在命令结束后退出 | 直接 `&` 启动会被会话回收 | 用 `setsid nohup ... &`（仅调试需要；正常使用前台运行） |

---

## 7. 本轮问题单处理（对应 `reports/QA-R1.md`）

| 单号 | 归属 | 处理 | 当前状态 |
| --- | --- | --- | --- |
| QA-R1-03（`scripts/` 为空、无 `start_corridor.sh`） | OPS | 已交付 `<ws>/scripts/start_corridor.sh`；干净终端 headless 与 GUI 全链路均实测通过（4.1 节），G7 复现一致 | **QA-R2 已关闭**（AC-12 PASS） |
| QA-R1-02（无法取得 Gazebo/RViz2 截图） | OPS | 安装 5 个工具包（2.2 节）+ 交付 `capture_window.sh`，逐窗口抓取可回读 GL 内容，已出 RViz/Gazebo 样例（5.4 节），G7 重拍一致；2026-12-11 进一步定位白屏根因为 WSLg COPY MODE（第 8 节第 8 条，D-020），重启 WSL 后 Windows 侧原生窗口可直接查看/截图 | **QA-R2 已关闭**（AC-8 / AC-9 PASS）；白屏项已按 D-020 解决 |

不属于 OPS 的单（均已关闭）：QA-R1-01（窗户嵌墙，DEV，D-019 修复）、QA-R1-04/05/06（标准与验证方式，RQ，D-014/D-015/D-016/D-017 裁决）。

---

## 8. 未验证 / 待办（不当作结论）

1. **OS 级全新环境复现未做**：G7 做的是「删掉 `build/ install/ log/` + 清空 ROS 环境变量」的复现，未在全新 WSL 发行版里从零 `apt` 安装 ROS 2 / Gazebo。本机另有一个空的 `Ubuntu` 发行版可作严格干净环境，但在其中装 `ros-humble-desktop` + Gazebo 需网络与数 GB 磁盘、耗时较长，**需用户批准后**再由 OPS 执行（对应 T-0006 AC-1）。
2. **依赖安装需 root**：本机 `wyf` 的 sudo 需密码；自动化安装走 Windows 侧 `wsl -u root`。若换机器，安装命令需按 2.2 节重放。
3. **`scripts/` 现有 3 个脚本**（`start_corridor.sh`、`capture_window.sh`、`browser_view.sh`），未提供停止脚本给 `start_corridor.sh`（用 `Ctrl+C` 收尾即可；`browser_view.sh` 自带 `--stop`）。
4. **RViz 默认视角**：`corridor.rviz` 的 Orbit 视角（Distance=8、Target=Fixed Frame）启动后机器人不在视野中心；RobotModel 显示项已勾选但画面中未见整机。此为 DEV 的 `rviz/` 配置，OPS 不改；QA-R4 已按条款判 PASS，属体验项。
5. **D-011 / D-012 仍是 `[提案]`**：`update_rate` 与点云降采样属 DEV/RQ 决策，OPS 不介入；环境侧按实测频率接受现状（相机 ~15 Hz、激光 ~11.9 Hz）。
6. **工作空间不是 git 仓库**：`git status` 报 `not a git repository`，当前「`bags/`、`logs/` 不入库」无从执行；两者已在 `<ws>/` 根目录（不在 `src/`），若后续建仓需补 `.gitignore`。
7. **脚本内的绝对路径**：仅 `/opt/ros/humble/setup.bash`（TEAM AC-12 明确要求显式 source，属固定约定）；工作空间路径全部由脚本自身位置推导，`grep -n '/home/\|/mnt/' scripts/*.sh` 无命中。
8. **WSLg GUI 白屏（已于 2026-12-11 定位并解决，D-020）**：现象是窗口标题带 `[WARN:COPY MODE]`、Windows 侧全白/透明、`CopyFromScreen` 只截到桌面其他窗口、`PrintWindow` 全黑、X 侧 `XGetImage` 报 `BadMatch`。根因是 **WSLg 的 RDP RAIL 会话停留在 COPY MODE**（Xwayland 已回退软件渲染 `glamor: GBM Wayland interfaces not available`），句柄存在但画布不呈现，并非 GL 渲染失败（RViz 日志显示 `OpenGl version: 4.2` 正常）。
    - 处置：`wsl --shutdown` → 重新进入 `Ubuntu-22.04` → 重新启动 GUI。实测重启后标题恢复正常、RViz 与 Gazebo 均正常呈现，且 Windows 侧 `CopyFromScreen` 可直接截图（证据 `reports/evidence/ops_wslg_fix_rviz.png`、`ops_wslg_fix_gazebo.png`）。
    - 判据：`GetWindowText` 结果里**不再含** `[WARN:COPY MODE]`，即会话健康；含该前缀就先重启 WSL，不要浪费时间调 `gpu_accel`、`LIBGL_ALWAYS_SOFTWARE`、`QT_X11_NO_MITSHM`（这些均已试过无效）。
    - 复发可能：该状态随 WSLg 会话出现，长时间运行或异常退出后在同一次 WSL 生命周期内不会自愈；重启 WSL 是唯一可靠手段。`scripts/browser_view.sh` 与 `capture_window.sh` 仍作为兜底保留。
9. **端口 8080 已被其他项目占用**（本机 WSL 内另一个服务，页面标题「声景邮局」）：本项目看板改用 **8088**（4.2 节），不要用 8080 排查，否则会看到别人的页面。9091 当前无冲突。

---

## 9. G7 环境核对结论（2026-12-07）

| 核对项 | 结论 | 依据 |
| --- | --- | --- |
| ENV.md 的包名/路径/命令与实际一致 | 一致 | 4 个 `corridor_*` 包；入口 `ros2 launch corridor_bringup corridor.launch.py`（与 D-016 冻结入口一致）；`scripts/` 两脚本在位 |
| 零构建产物重建 | 通过 | 删除 `build/ install/ log/` 后 `colcon build --symlink-install` → 4 包 finished [31.6s]，0 error（`g7_build.log`） |
| 干净终端一键启动（无 ROS 环境变量） | 通过 | `env -i` 下 headless：`/clock` 49.88、`/scan` 11.89、`/odom` 99.88 Hz，14 节点，`[ERROR]` 0（`g7_headless.log`） |
| GUI 全链路启动 | 通过 | `gzserver`/`gzclient`/全部节点/`rviz2` 存活，`[ERROR]` 0（`g7_gui.log`） |
| 截图能力可重复 | 通过 | `capture_window.sh` 抓到 RViz 1200×800（103 KB）、Gazebo 2228×1295（75 KB），内容可读（5.4 节） |
| D-014 新增服务可用 | 通过 | `/gazebo/get_world_properties` 返回 `success=True`、24 个模型、`sim_time=55.52` |
| 脚本无工作空间绝对路径硬编码 | 通过 | `grep -n '/home/\|/mnt/' scripts/*.sh` 无命中 |
| 无密钥入库 | 通过 | `grep -rin 'password\|api_key\|secret\|token' scripts/` 无命中 |
| `bags/`、`logs/` 位置 | 符合 5.4 | 均在 `<ws>/` 根目录，不在 `src/` |
| 未擅自引入 Docker / 数据库 / Redis | 符合 | 未安装、未使用 |

**结论：T-0001 的环境与启动具备可复现性，G7 核对通过**，可交主控进入 G8（等用户人工确认 HN-1/2/3 与本轮范围）。残留风险：OS 级全新环境未验证（第 8 节第 1 条）、深度帧率余量约 0.3 Hz（QA-R4 观察项，不阻塞）。

### 9.2 T-0007 G7 环境核对（2026-12-13）

| 核对项 | 结论 | 依据 |
| --- | --- | --- |
| 零构建产物重建（含 `corridor_control`） | 通过 | 删 `build/ install/ log/` 后 `colcon build --symlink-install` → **5 包 finished [1min 14s]，0 error**（`corridor_control` 28.6 s） |
| 一条命令起控制面 | 通过 | `start_corridor.sh --headless` → **17 节点**，含 `/inspection_control`、`/rosbridge_websocket`；无需额外命令 |
| 控制服务可调用 | 通过 | `/inspection/command`、`/inspection/estop` 在位；`START` 返回 `accepted=False, message='patrol_unavailable'`，`state` 保持 `0`（状态不变） |
| 状态广播 | 通过 | `/inspection/state` **10.000 Hz**（min 0.099 / max 0.101 s），`total=4`、`mode=idle` |
| 底盘独占发布 | 通过 | `/cmd_vel`：Publisher 1（控制面）+ Subscriber 1（diff_drive） |
| 底盘与传感器未回归 | 通过 | `/odom` 99.76 Hz、`/scan` 11.88 Hz |
| 网页接入（Windows 浏览器） | 通过 | 8088 静态页 200；`Test-NetConnection 9091` True；浏览器「校园走廊巡检监控」→「空闲 · idle · 0.30 m/s」→「rosbridge 已连接 ws://127.0.0.1:9091」 |
| 依赖登记 | 通过 | `ros-humble-rosbridge-server 2.0.8` 写入 2.5 节；`corridor_control` 仅依赖 `rclcpp` / `std_msgs` / `geometry_msgs` / `corridor_interfaces` |
| 无硬编码 / 无密钥 | 通过 | `grep -E '/home/[a-z]|/mnt/[a-z]'`（排除 `/opt/ros`）0 命中；`password|api_key|secret|token` 0 命中 |
| `bags/`、`logs/` 位置 | 符合 | 均在 `<ws>/` 根目录；未新增仓库级依赖 |
| 未引入 Docker / DB / Redis | 符合 | 项目内无 docker/compose/redis 文件；系统自带 `/usr/bin/docker` 命令存在但本项目未使用、未启动 |
| 端口冲突登记 | 已记录 | 8080 被其他项目占用（「声景邮局」），本项目看板固定 8088（4.2 节、8.9 条） |

**结论：T-0007 的环境、启动与控制面接线具备可复现性，G7 通过**，交主控进入 G8。残留：本轮用 headless 核对，GUI 全链路未复跑（2026-12-07 已过，控制面判定不依赖 GUI）；8080 冲突属本机现状，不影响本项目。

### 9.3 T-0005 G7 环境核对（2026-12-17）

复现命令（一条，`<ws>` 下）：`bash scripts/run_t0005_record.sh 60 patrol`

| 核对项 | 结论 | 实测值 |
| --- | --- | --- |
| 零构建产物重建 | 通过 | 删 `build/ install/ log/` 后 `colcon build --symlink-install` → **8 包 finished [58.0 s]，0 error** |
| 一条命令复现 | 通过 | 脚本自行完成 headless 启动 + bag + 结构化日志 + 3 点采样 + 自检，末行「T-0005 自检总判定：PASS」 |
| AC-1 bag 话题 = 冻结清单 | 通过（OPS 独立核对） | `t0005_baginfo` 9 个话题逐项一致（`/scan` `/camera/*`×5 `/odom` `/perception/*`×2 `/cmd_vel`），无缺无多；时长 **65.635 s**、消息 **14 445** 条 |
| AC-2 结构化日志 | 通过（OPS 独立核对） | CSV 表头 **16 列**；`state` 行 **703** 条；时间戳 0.100→70.300 s（**10.01 Hz**）；必填列（`frame_id`）空值 **0**（识别类列按 D-053 留空，非缺失） |
| AC-3 轨迹比对 | 通过（OPS 独立复算） | 用 traj JSON 的 3 个样本与 CSV 最近行重算：误差 **0.0010 / 0.0004 / 0.0062 m**（≤0.05），Δt 0.014~0.024 s |
| AC-4 落盘与密钥 | 通过 | bag `bags/run_20261217_215112`（2.5 GiB）、CSV `logs/run_20261217_215113.csv`，均在 `<ws>/` 下、不在 `src/`；产物密钥正则命中 **0** |
| 启动日志 | 通过 | `[ERROR]` **0**（`logs/t0005_launch_20261217_215112.log`） |

**容量提示**：60 s 录制产 **2.5 GiB**（QA 64 s 为 3.1 GiB），170 s 整轮约 8 GiB；当前 `/home` 余量 **922 GiB**，`bags/` 已累积 **6.2 GiB**。T-0006 长跑前建议加清理策略（保留最近 N 轮），OPS 未擅自删除历史数据。

**结论：T-0005 的记录链路可在本机一条命令复现，产物落盘、字段、频率与轨迹一致性均通过，G7 通过**，交主控进入 G8。
