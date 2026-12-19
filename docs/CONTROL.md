# 巡检控制面设计（已冻结 2026-12-13）

> 状态：**已冻结**（用户 2026-12-13 确认，见 `DECISIONS.md` D-023）。DEV 按此实现，QA 按 AC-C1–AC-C8 判定；任何字段/名称/默认值改动走 `INTERFACES.md` 变更流程。
> 目标：让用户在网页上**真正操作**仿真机器人（启停、手动行走、急停、调速），并把"巡检是否在跑"变成可判定状态，而不是只读看板。

---

## 1. 设计边界

**做**：控制面节点（服务 + 状态机 + 安全约束 + 状态广播）、手动通道、急停、网页接入。
**不做**：真实机器人鉴权/TLS、公网暴露、多机器人、语音控制、导航栈/SLAM。
**不归本设计**：自动巡检的路径跟随与避障（T-0004 的 `corridor_patrol`）；控制面只输出"是否允许运行"的开关量，由 patrol 消费。

设计原则：**控制面不自己开车**。它只维护状态与安全约束，运动由 patrol（自动）或 `/cmd_vel`（手动）执行。这样 T-0004 未完成时控制面仍可交付并可用（手动模式可用；自动模式明确返回不可用）。

---

## 2. 接口（提议冻结）

### 2.1 服务（`corridor_interfaces/srv`）

**`InspectionCommand.srv`** — `/inspection/command`

| 字段 | 类型 | 说明 |
| --- | --- | --- |
| `command` | `uint8` | 0=START 1=PAUSE 2=RESUME 3=STOP 4=RESET 5=SET_SPEED 6=ENTER_MANUAL 7=EXIT_MANUAL |
| `speed_limit_mps` | `float32` | 仅 5/6 生效，允许 0.10–0.50，越界按边界裁剪 |
| `client_id` | `string` | 客户端标识（网页生成 UUID），用于互斥与租约 |
| `---` | | |
| `accepted` | `bool` | 是否执行 |
| `state` | `uint8` | 执行后状态（同 2.2） |
| `message` | `string` | 拒绝原因，须为可检索短码：`busy` / `estop` / `patrol_unavailable` / `invalid_speed` / `already_running` |

**`EmergencyStop.srv`** — `/inspection/estop`

| 字段 | 类型 | 说明 |
| --- | --- | --- |
| `engage` | `bool` | true=急停，false=解除 |
| `client_id` | `string` | 操作者 |
| `---` | | |
| `accepted` | `bool` | |
| `estop` | `bool` | 当前急停状态 |
| `message` | `string` | |

### 2.2 状态（`corridor_interfaces/msg/InspectionState.msg`）

话题 `/inspection/state`，≥ 5 Hz，`transient_local`（新连接能立刻拿到当前状态）。

| 字段 | 类型 | 说明 |
| --- | --- | --- |
| `header` | `std_msgs/Header` | `frame_id` 留空 |
| `state` | `uint8` | 0=IDLE 1=RUNNING 2=PAUSED 3=DONE 4=FAULT 5=MANUAL |
| `mode` | `string` | `idle` / `auto` / `manual` |
| `speed_limit_mps` | `float32` | 当前限速 |
| `progress` | `float32` | 0.0–1.0，仅 auto 有效，其余为 0 |
| `recognized` | `uint8` | 已识别公告数 |
| `total` | `uint8` | 公告总数（默认 4） |
| `estop` | `bool` | 急停是否生效 |
| `detail` | `string` | 故障/拒绝说明，正常为空 |

### 2.3 话题

| 话题 | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| `/control/cmd_vel` | `geometry_msgs/Twist` | 网页 → 控制面 | 手动速度请求，控制面限幅后转发 `/cmd_vel` |
| `/cmd_vel` | `geometry_msgs/Twist` | 控制面 → 底盘 | 已有，diff_drive 订阅；控制面是唯一发布者 |
| `/control/heartbeat` | `std_msgs/Empty` | 网页 → 控制面 | 1 Hz；控制端存活证明 |
| `/inspection/enabled` | `std_msgs/Bool` | 控制面 → patrol | `transient_local`；true=允许 patrol 按路线运行 |
| `/inspection/state` | `corridor_interfaces/msg/InspectionState` | 控制面 → 全网 | 状态广播 |

> `/cmd_vel` 现有发布者检查：`corridor.launch.py` 里没有其他节点发 `/cmd_vel`（QA 可复核 `ros2 topic info /cmd_vel`），故控制面独占发布权成立。

### 2.4 参数（`corridor_params.yaml`，`control.*`）

| 键 | 默认 | 范围 | 说明 |
| --- | --- | --- | --- |
| `control.max_linear_mps` | 0.50 | 0.10–0.60 | 硬上限，不得越过 `avoidance.max_linear_mps` |
| `control.default_speed_mps` | 0.30 | 0.10–0.50 | 进入手动/自动的默认限速 |
| `control.max_angular_rps` | 0.80 | 0.20–1.20 | 角速度硬上限 |
| `control.watchdog_s` | 1.50 | 0.50–3.00 | 手动模式心跳超时 |
| `control.estop_hold_s` | 0.50 | 0.10–2.00 | 急停后强制零速持续时间 |
| `control.sim_only` | true | — | 非仿真环境必须显式置 false 才启动，否则节点拒绝运行并报 FAULT |

---

## 3. 状态机

```
            START(且 patrol 可用)              PAUSE
  IDLE ───────────────────────────► RUNNING ─────────► PAUSED
   ▲  ▲                               │   ▲  RESUME      │
   │  │ STOP/完成→DONE→RESET           │   └──────────────┘
   │  └───────────────────────────────┘
   │        ENTER_MANUAL                STOP
   └──── MANUAL ◄────── IDLE ◄──────────┘
            EXIT_MANUAL

  任意状态 --estop engage--> FAULT --estop 解除 + STOP--> IDLE
```

规则：

- `START` 在 `patrol_unavailable` 时返回 `accepted=false`，**不改状态**（避免"显示运行但不动"）。
- `PAUSE` 时 `/inspection/enabled=false` 且 `/cmd_vel` 清零；`RESUME` 恢复。
- `MANUAL` 下忽略 START/PAUSE，只接受手动速度与 EXIT_MANUAL。
- `FAULT` 下除"解除急停"外拒绝一切命令；解除后必须显式 STOP 才回 IDLE。
- 互斥：同一时刻只有一个 `client_id` 持有控制权；其他 client 的命令返回 `busy`；持有者 10 s 无操作（无命令且无心跳）自动释放并停车。

---

## 4. 安全约束（实现时不可裁剪）

1. **限幅**：线速度 `|v| ≤ min(speed_limit, control.max_linear_mps)`；角速度 `|w| ≤ control.max_angular_rps`。超限直接裁剪，不报错。
2. **看门狗**：仅 manual 模式；`control.watchdog_s` 无 `/control/heartbeat` → 立即零速、退出手动、状态回 IDLE，`detail="watchdog"`。
3. **急停**：`estop=true` 时 `/cmd_vel` 持续发布全零（`estop_hold_s` 起算，之后保持直到解除）；期间收到的速度指令一律丢弃。
4. **命令去抖**：同一 client 1 s 内重复 `START` 返回 `already_running`，不重复触发。
5. **停机兜底**：控制面节点退出/异常时，`/cmd_vel` 发布最后一帧零速并让 `/inspection/enabled=false`。

---

## 5. 网页交互映射

| UI 元素 | 调用 | 反馈 |
| --- | --- | --- |
| 开始巡检 | `command=START` | 失败时在日志显示 `message` 原文（如 patrol_unavailable） |
| 暂停 / 继续 | `PAUSE` / `RESUME` | 按钮态由 `/inspection/state` 驱动，不由点击结果驱动 |
| 停止 / 重置 | `STOP` / `RESET` | RESET 后里程、识别结果清零 |
| 急停（红色） | `EmergencyStop engage=true` | 全页面红色横幅 + 禁用前进按钮，直到解除 |
| 手动模式开关 | `ENTER_MANUAL` / `EXIT_MANUAL` | 进入后方向键可用，1 Hz 心跳启动 |
| 方向键 | 发布 `/control/cmd_vel` | 松开即发零速 |
| 速度滑杆 | `SET_SPEED` | 显示当前限速值 |
| 状态灯 | 订阅 `/inspection/state` | 文案：空闲/巡检中/已暂停/完成/故障/手动 |

手动模式要求：进入后每 1 s 发一次 `/control/heartbeat`；页面失焦或关闭时停发，由看门狗兜底停车。

---

## 6. 验收标准（AC-C1–AC-C8，全部可一条命令或一次操作判定）

| 编号 | 条款 | 验证方式 |
| --- | --- | --- |
| AC-C1 | 接口合规：`ros2 interface show` 与服务/话题名与 §2 逐字一致；`/inspection/state` 连续 60 s ≥ 5 Hz | 一次 `interface show` + `topic hz` |
| AC-C2 | 手动可动：ENTER_MANUAL + 1 Hz 心跳 + 前进 0.20 m/s → 10 s 内 odom 位移 ≥ 1.5 m；发零速后 0.5 s 内速度 ≤ 0.02 m/s | 一次脚本化操作 |
| AC-C3 | 看门狗：手动前进中停止心跳 → 1.5 s（±0.3）内速度归零，状态回 IDLE，`detail=watchdog` | 一次脚本化操作 |
| AC-C4 | 急停：行驶中 engage → 0.5 s 内速度 ≤ 0.02 m/s；期间 START 与手动均 `accepted=false`；解除后未 STOP 前仍不可动 | 一次脚本化操作 |
| AC-C5 | 状态一致：连续 10 次操作（START/PAUSE/RESUME/STOP/ENTER_MANUAL/EXIT_MANUAL/estop），每次 2 s 内 `/inspection/state` 的 `state`/`mode`/`estop` 与实际一致 | 操作序列 + 记录比对 |
| AC-C6 | 限幅：请求 1.0 m/s，最终 `/cmd_vel` 与 odom 速度均 ≤ 0.51 m/s；请求 3.0 rad/s，`/cmd_vel` ≤ 0.81 | 命令输出 |
| AC-C7 | 互斥：两个 client 同时 START，仅一个 `accepted=true`，另一个 `message=busy`；持有者 10 s 无操作后自动释放并停车 | 双客户端脚本 |
| AC-C8 | 自动未就绪时的诚实反馈：patrol 未实现时 START 返回 `accepted=false, message=patrol_unavailable`，且状态不变、机器人不动 | 一次调用 |

---

## 7. 交付物与改动路径

- 新包 `src/corridor_control/`（节点、状态机、服务、看门狗、限幅、急停）
- `src/corridor_interfaces/{msg,srv}/` 新增 1 个 msg + 2 个 srv（**先改 `docs/INTERFACES.md` 再动代码**）
- `src/corridor_bringup/launch/corridor.launch.py` 增 control 节点（仅新增行）；`config/corridor_params.yaml` 增 `control.*`
- 前端 `web/js/rosbridge.js` 增 `callService` 与状态订阅、`web/js/app.js` 增按钮绑定、`web/index.html` 增按钮（版本号同步 `?v=`）
- 证据：`docs/DEV_SELFTEST.md` 逐条对应 AC-C1–AC-C8

**依赖**：不依赖 T-0003/T-0004 即可交付手动控制与状态面；START 的真正执行等 T-0004 的 patrol 订阅 `/inspection/enabled` 后才生效。

---

## 8. 已知取舍

1. 用服务而非话题做命令：服务有明确返回码，网页能直接显示"为什么没执行"，避免"点了没反应"。
2. 手动速度走 `/control/cmd_vel` 而不是直接发 `/cmd_vel`：换取限幅、看门狗、互斥。
3. 自动巡检不并入控制面：控制面只发开关量，T-0004 负责轨迹与避障，避免两处都改速度指令。
4. 本轮不做鉴权：仅 `sim_only:=true` 的仿真环境可用，真机部署前必须补。
