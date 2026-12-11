# Agent 小车平台 v2.1 架构

本文说明当前项目从单页控制台到 ESP32-S3 底盘的完整链路、模块职责和安全边界。平台负责理解意图、管理任务和汇总状态；树莓派负责真实执行与现场安全；ESP32-S3 负责底盘实时控制和最后一级失效保护。

## 1. 总体架构

```mermaid
flowchart TB
    User[操作员] --> Web[单页 Web 控制台]
    Web <-->|REST + /ws/platform| API[FastAPI 平台]

    subgraph Platform[Agent 平台]
        API --> Agent[AgentEngine<br/>LLM 或本地中文路由]
        Agent --> RM[RobotManager<br/>任务与数字孪生]
        RM --> PGate[平台 SafetyGate]
        API --> Lease[Control Lease]
        RM --> Store[(SQLite 状态与事件)]
        RM --> Ledger[(SHA-256 证据链)]
    end

    RM <-->|Gateway v2.1<br/>/ws/robot/robot_id| Client[GatewayClient]

    subgraph Pi[树莓派 5 边缘端]
        Client --> Runtime[EdgeRuntime]
        Runtime --> EGate[EdgeSafetyGate]
        EGate --> Adapter[ROS2 Robot Adapter]
        Adapter --> Nav2[ROS 2 / Nav2 / 感知]
        Nav2 -->|/cmd_vel_raw| SNode[safety_gate_node]
        SNode -->|/cmd_vel_safe| Bridge[serial_bridge_node]
    end

    Bridge <-->|USB/UART JSON + 可选 CRC32| MCU[ESP32-S3]
    MCU --> Motors[电机 PID / 编码器 / IMU / 电池 / 物理急停]
    Motors --> MCU
```

### 部署边界

| 层级 | 主要模块 | 主要职责 | 禁止承担的职责 |
| --- | --- | --- | --- |
| 浏览器 | 单页控制台 | 地图与状态展示、文字或语音录入、任务确认、控制权、急停、结果和证据查看 | 不直接生成轮速，不绕过安全门 |
| 平台 | FastAPI、AgentEngine、RobotManager、SQLite | 意图转工具、任务管理、平台级校验、数字孪生、审计与多车入口 | 不参与毫秒级运动闭环 |
| 树莓派 5 | GatewayClient、EdgeRuntime、ROS 2、Nav2、本地 Safety Gate | 任务执行、定位导航、感知、幂等、现场状态复核、断联停车 | 不依赖云端连续响应来维持安全 |
| ESP32-S3 | 电机固件、编码器、IMU、看门狗、物理急停 | 高频电机控制、底盘遥测、通信超时归零、最终失效保护 | 不解释自然语言，不调用 LLM |

## 2. 单页 Web 控制台

前端位于 `frontend/`，使用无构建的原生 ES Modules。所有操作集中在一个页面：

- `api.js`：REST 请求和 `/ws/platform` 自动重连。
- `state.js`：机器人、地图、任务、Agent、证据和连接状态。
- `modules/cockpit.js`：地图、轨迹、机器人位置、目标点和动态地标。
- `modules/agents.js`：Agent 选择、状态诊断和工具权限。
- `modules/missions.js`：计划、Gate、执行进度、巡检报告和确认物体。
- `modules/system.js`：三层状态、事件、Gateway、模型和安全配置。

写操作通过 REST API 提交；平台状态通过 `/ws/platform` 以 `snapshot` 消息推送。语音按钮只把识别文本填入同一个指令输入框，用户确认后仍走普通 Agent 命令链路，不会直接驱动车轮。

## 3. FastAPI 与 Agent 层

### 3.1 API 与实时通道

`backend/app.py` 提供三类入口：

- `/api/*`：机器人、任务、Agent、控制权、急停、LLM 配置和证据查询。
- `/ws/platform`：向单页控制台推送平台聚合快照。
- `/ws/robot/{robot_id}`：真实小车主动接入的 Gateway v2.1 通道。

平台只下发任务级工具及其参数。浏览器和 LLM 都不能直接向 ROS 话题、串口或电机写入速度。

### 3.2 AgentEngine

`backend/agent_engine.py` 支持两种规划来源：

1. 配置 OpenAI compatible 模型后，由 LLM 选择白名单工具并生成结构化参数。
2. 模型不可用时，由本地中文规则路由完成状态查询、导航、返航、停止和巡检等常用意图。

当前核心工具包括：

- `get_robot_state`
- `navigate_to_landmark`
- `run_inspection_mission`
- `return_home`
- `start_exploration`
- `stop_robot`

Agent 输出只是候选任务。`RobotManager` 会解析地标并补全 `map_id`、`landmark_id` 和 `resolved_goal`，随后交给确定性安全逻辑处理。

### 3.3 RobotManager 与数字孪生

`backend/robot_manager.py` 统一管理模拟车和真实 Gateway：

- 维护连接状态、位姿、速度、电量、最近障碍、健康状态、三层状态和动态地标。
- 为每次下发生成 `command_id`、`mission_id`、`issued_at` 和 `ttl_ms`。
- 维护待处理命令，将边缘端的 `command_result` 映射到平台任务状态。
- 接收 `telemetry`、`heartbeat`、`diagnostic`、`landmark` 和 `evidence_event`。
- 在没有真实小车时使用内置数字孪生验证页面和任务流程。

真实车必须使用 `map_id` 与平台确认同一份地图。平台解析出来的目标坐标仍要由树莓派重新校验，不能把平台坐标当作无条件可信输入。

## 4. Gateway v2.1

树莓派上的 `GatewayClient` 主动连接：

```text
ws://<platform-host>:8000/ws/robot/{robot_id}?token=<device-token>
```

建立会话后先发送 `hello`，声明协议版本、启动 ID、硬件、地图和能力；随后并行运行命令接收、遥测、心跳和诊断循环。共享网络部署时应由反向代理提供 WSS，并让平台与边缘端使用相同的设备令牌。

平台命令的关键字段为：

```text
command_id + mission_id + tool + arguments + issued_at + ttl_ms
```

运动任务的 `arguments` 还应包含 `map_id` 和 `resolved_goal`。边缘端接受 v2.0 和 v2.1 命令以兼容旧平台，真实小车应使用 v2.1。

命令生命周期为：

```text
ACCEPTED → STARTED → SUCCEEDED
                   ├→ FAILED
                   ├→ CANCELLED
                   ├→ INTERRUPTED
                   └→ REJECTED
```

`EdgeRuntime` 最多保留 256 个命令结果。重复的 `command_id` 只重放已有结果，不重复执行物理动作。过期、协议不匹配、能力不匹配、已有任务运行或本地 Gate 未通过的命令会被拒绝。

## 5. 树莓派 EdgeRuntime

`edge_gateway/` 是每辆真实小车的边缘执行入口：

- `client.py`：WebSocket 会话、重连、发送互斥、遥测、心跳和诊断。
- `runtime.py`：命令生命周期、幂等缓存、单任务互斥、取消和事件上报。
- `safety.py`：任务开始前的 fail-closed 本地安全校验。
- `adapters.py`：可在电脑上联调完整链路的 Mock 适配器。
- `ros2_adapter.py`：Nav2、定位、雷达、电池、安全状态和可选目标检测的真实适配器。
- `ros_nodes/safety_gate_node.py`：速度级安全过滤器。
- `ros_nodes/serial_bridge_node.py`：ROS 2 与 ESP32-S3 之间的串口桥。

若平台连接在运动期间丢失，`EdgeRuntime.connection_lost()` 会取消当前任务并调用本地急停。重连只恢复控制面连接，不会自动恢复已经中断的运动。

## 6. ROS 2、Nav2 与 ESP32-S3

真实执行链路固定为：

```text
任务工具
  → Ros2RobotAdapter
  → Nav2 NavigateToPose / 边缘感知
  → /cmd_vel_raw
  → safety_gate_node
  → /cmd_vel_safe
  → serial_bridge_node
  → USB/UART
  → ESP32-S3 电机控制
```

状态回传链路为：

```text
ESP32-S3
  → 编码器 / IMU / 电池串口帧
  → /odom /imu/data_raw /battery_state /stem/state
  → 定位、Nav2、Ros2RobotAdapter
  → EdgeRuntime telemetry
  → RobotManager 数字孪生
  → /ws/platform
  → 单页地图与状态面板
```

`serial_bridge_node` 对速度命令增加序号，可选 CRC32，并在上游速度更新停止后发送零速度。ESP32 固件还必须独立实现电机 PID、物理急停和通信看门狗，确保树莓派或串口故障时底盘自行归零。

## 7. 双重安全门与失效保护

### 7.1 平台 SafetyGate

`backend/safety_gate.py` 在创建任务前检查：

- Gateway 连接与遥测新鲜度。
- 软件急停状态。
- Agent 工具权限与机器人能力白名单。
- 定位、本地 Gate、电量和本地心跳状态。
- 最近障碍距离。
- 地图版本与目标电子围栏。

平台 Gate 用于尽早拒绝明显无效的任务，但不能替代现场安全。

### 7.2 EdgeSafetyGate

`edge_gateway/safety.py` 在树莓派执行任务前重新读取现场快照并检查：

- 软件急停和硬件急停未锁存。
- 本地速度安全门处于可用状态。
- ESP32 在线且状态新鲜。
- 定位有效、位姿未过期、Nav2 可用。
- 电量和最近障碍距离满足策略。
- 命令地图与本地地图完全一致。
- 目标位于本地多边形围栏内并保留安全边距。

检查采用 fail-closed：缺少数据、数据过期或状态未知都按不安全处理。

### 7.3 速度级 Safety Gate

`safety_gate_node` 是 `/cmd_vel_raw` 到 `/cmd_vel_safe` 的唯一通道。它以 20 Hz 复核：

- 软件或硬件急停锁存。
- `/agent/heartbeat` 是否在 500 ms 内更新。
- 运动时 AMCL 位姿、协方差和激光雷达是否有效。
- 前向最近障碍距离。
- 0.6 秒预测位置是否仍在围栏安全边距内。
- 最大线速度和角速度限制。

任一条件不满足就发布零速度。硬件急停必须由 ESP32 或电机驱动链路直接切断输出，不能只依赖 ROS 节点。

## 8. 原子巡检任务

`run_inspection_mission` 把一个巡检意图封装在单个 `command_id` 和 `mission_id` 下。典型输入为：

```json
{
  "zone": "A标志物",
  "object": "cup",
  "approach_distance": 0.5,
  "capture": true,
  "return_home": true,
  "map_id": "term2-demo-v1",
  "resolved_goal": {"x": 3.2, "y": 2.1, "yaw": 1.57}
}
```

树莓派在本地连续执行：

```text
导航到区域 → 旋转扫描 → 感知复核 → 可选靠近/拍照 → 生成报告 → 可选返航
```

平台不会把每一步拆成依赖网络往返的独立运动命令。这样可以减少云端延迟对任务连续性的影响，并让取消、急停、失败和证据都归属于同一任务。

成功结果可以包含结构化 `report`，边缘端还会独立上报：

- `landmark`：已确认物体及其位置和置信度。
- `evidence_event`：感知确认、安全拒绝或执行节点等证据。
- `diagnostic`：定位、导航、传感器和 Gate 检查结果。

## 9. 证据链与持久化

`backend/audit_ledger.py` 把任务、Gate、边缘事件和感知结果追加到 SQLite。每条记录包含上一条哈希，并用规范化 JSON 计算 SHA-256：

```text
record[n].prev_hash = record[n-1].hash
record[n].hash = SHA-256(record[n])
```

`/api/evidence/verify` 可检测记录被修改或中间记录被删除后的链路断裂。当前实现是本机防篡改检测；若还要检测尾部截断或整个数据库被重写，应定期把链头签名或同步到独立存储。

## 10. 控制权与急停

`backend/control_lease.py` 为每辆车维护短时控制租约。页面持有租约后才能下发普通运动任务、复位急停或修改安全策略；其他页面保持只读。

急停不要求控制租约，任何观察页面都可以请求停车。复位需要控制租约，并且边缘端仍会检查硬件急停已释放、车辆静止且 ESP32 在线。

## 11. 当前实现范围

| 能力 | 当前状态 |
| --- | --- |
| 单页 Web、地图、任务、Agent、控制权、急停、证据查看 | 已实现 |
| FastAPI、SQLite、数字孪生、平台 WebSocket | 已实现 |
| Gateway v2.1、EdgeRuntime、Mock 全链路 | 已实现 |
| 平台 Gate、边缘任务 Gate、速度级 Gate | 已实现 |
| Nav2 适配、ROS 2 安全节点、ESP32 串口桥 | 已提供集成代码 |
| 原子巡检、结构化报告、地标和证据事件 | 已实现协议与 Mock/ROS2 执行路径 |
| 具体底盘 ROS bringup、现场地图、相机模型和目标检测器 | 需要按真实硬件补齐 |
| ESP32-S3 电机 PID、物理急停和看门狗固件 | 需要在底盘固件中实现并做实车验证 |

本机开发可使用 `MockRobotAdapter` 验证完整平台链路；接入实车前必须在树莓派上配置 ROS 2/Nav2、地图、电子围栏、串口设备和底盘参数，并完成断网、断串口、定位丢失、雷达失效、围栏边界和物理急停测试。
