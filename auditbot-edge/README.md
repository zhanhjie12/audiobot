# AuditBot Edge Agent Control

> C05/C06/C08 当前实现、实车差距与验收步骤：见 [课程目标差距表](docs/C05_C06_C08_GAP.md)。默认 Agent 自主导航仍仅限模拟车。

> 新增 [Agent 任务闭环](docs/AGENT_LOOP.md)：模型调用工具、准备任务、网页确认、模拟车执行及结果验收。当前自主导航仅支持模拟联调。

> 当前默认入口已重构为 **语义 LLM 工作台**（依据 C05 / C06 课程流程）。
> 现支持树莓派托管网页、WebSocket 手动控制和 USB 串口网关，见 [直连部署与固件协议](docs/DIRECT_CONTROL.md)。
> 启动方式、模型环境变量及 JSON 契约见 [LLM 工作台说明](docs/LLM_STUDIO.md)。
> 以下为保留的旧版小车控制平台说明，其控制路由不在当前默认服务中启用。

面向 **ESP32-S3 + 树莓派 5 8GB** 智能小车的本地 Agent 控制与审计平台。

系统采用边缘闭环架构：云端 LLM/VLM 只负责理解与规划；树莓派执行安全 Gate、ROS2/Nav2、任务状态管理和审计；ESP32-S3 负责电机闭环、编码器、IMU、硬件急停和 500 ms 看门狗。


## 本地演示与回归测试

在本目录安装依赖和运行程序。浏览器打开 http://127.0.0.1:8000 后选择「模拟联调」。

~~~powershell
python -m pip install -r requirements.txt
python run.py
~~~

在独立终端运行 python tools/verify_demo.py，验证模拟串口回执、断连和急停，检测后处理与坐标映射，以及模拟 Agent 的任务确认、异常拒绝和终止。全量测试使用 python -m unittest discover -s tests -q。

| 功能 | 代码和验证范围 |
| --- | --- |
| 串口与遥测 | [USB 串口网关](backend/direct_control.py)使用独立线程、回执校验和超时停车，自动化测试使用替身串口 |
| ROS 2 导航 | [导航适配层](edge_gateway/ros2_adapter.py)包含 AMCL 状态判断和 Nav2 接口。课程仓库根目录另有 SLAM/Nav2 仿真工作区 |
| 目标感知 | [ONNX 检测](edge_gateway/ros_nodes/detector_node.py)与[语义地图](edge_gateway/ros_nodes/semantic_mapper_node.py)分离，离线验证 NMS 和基于时标的投影 |
| Agent 执行 | [任务闭环](docs/AGENT_LOOP.md)包含规则审计、人工确认、模拟执行和结果证据 |

公开源码覆盖树莓派网关、ROS 2 适配和模拟执行。ESP32-S3 固件源码与实车自主导航验收仍待补充。[直连协议及硬件条件](docs/DIRECT_CONTROL.md)

## 功能模块

| 模块 | 主要职责 |
| --- | --- |
| 实时地图 | 在同一工作区显示小车位姿、朝向、轨迹、目标、地标和电子围栏 |
| 障碍物实体 | 显示矩形与圆形占地、物体标签、最近实体与测距线；明确区分演示障碍和设备上报 |
| Agent 检测 | 无需控制权即可检查连接、定位、导航、传感器、安全门、ESP32、电池和障碍 |
| 指令控制 | 输入自然语言或快捷指令，由 Agent 解析后通过本地 Gate 下发任务 |
| 原子巡检 | “巡查 A 区、扫描、拍照并返航”作为一个带任务 ID 的组合任务执行 |
| 结果返回 | 关联具体任务 ID，持续显示计划、Gate、进度、执行器回执和最终结果 |
| 三层状态 | 同时展示 ESP32-S3、树莓派边缘端和云端/本地模型状态 |
| 高级配置 | 同页折叠管理安全策略、Gateway 地址、数字孪生、Agent、审计与 LLM |

同一机器人使用 30 秒控制权租约，多个浏览器可以同时观察，但只有当前持有者可以提交任务或解除急停；急停对所有观察者保持开放。

## 代码结构

```text
robot-agent-platform/
├─ backend/
│  ├─ app.py                 HTTP、WebSocket 和页面入口
│  ├─ agent_engine.py        云端规划与本地规则降级
│  ├─ robot_manager.py       机器人注册、仿真和任务执行适配
│  ├─ safety_gate.py         确定性任务安全检查
│  ├─ control_lease.py       多浏览器控制权租约
│  ├─ audit_ledger.py        追加式 SHA-256 证据链
│  └─ store.py               SQLite 数据层与任务记录
├─ edge_gateway/
│  ├─ client.py              树莓派主动连接平台、重连与遥测循环
│  ├─ runtime.py             命令 TTL、幂等、生命周期和急停抢占
│  ├─ safety.py              失效即停止的边缘确定性 Gate
│  ├─ adapters.py            可联调的边缘数字孪生适配器
│  ├─ ros2_adapter.py        ROS 2/Nav2、感知和巡检任务适配
│  └─ ros_nodes/
│     ├─ safety_gate_node.py `/cmd_vel_raw` 到 `/cmd_vel_safe`
│     └─ serial_bridge_node.py ESP32-S3 JSON 串口桥
├─ frontend/
│  ├─ index.html             单页 Agent 任务驾驶舱
│  ├─ styles.css             单页响应式控制台样式
│  └─ js/
│     ├─ api.js              HTTP 与平台 WebSocket
│     ├─ state.js            规范化前端状态
│     ├─ ui.js               公共显示与格式化函数
│     ├─ app.js              单页操作、控制权、诊断和急停编排
│     └─ modules/            地图遥测、Agent 检测、任务结果、系统状态
├─ docs/
│  ├─ ARCHITECTURE.md        部署边界和模块职责
│  ├─ GATEWAY_PROTOCOL.md    树莓派 Gateway v2.1 协议
│  └─ RASPBERRY_PI_DEPLOYMENT.md 实车部署与联调步骤
├─ deploy/                   systemd 与树莓派启动文件
├─ robot_obstacles.py        仿真实体与共享障碍几何计算
└─ tests/                    安全、任务、审计和前端契约测试
```

## 本机启动

```powershell
cd D:\go\robot-agent-platform
python -m pip install -r requirements.txt
python run.py
```

访问：<http://127.0.0.1:8000>

## 连接地址与端口

平台只需要开放一个 TCP 端口，默认是 `8000`。HTTP 与 WebSocket 会根据路径复用这个端口：

| 链路 | 默认地址 | 用途 |
| --- | --- | --- |
| 浏览器页面与 REST API | `http://<平台IP>:8000` | 加载控制台、查询状态、提交 Agent 指令 |
| 浏览器实时状态 | `ws://<平台IP>:8000/ws/platform` | 推送小车遥测、任务结果和系统事件 |
| 树莓派 Gateway | `ws://<平台IP>:8000/ws/robot/<robot_id>` | 上传小车遥测并接收已通过平台安全检查的任务 |
| 树莓派到 ESP32-S3 | `/dev/ttyUSB0` 或 `/dev/ttyACM0`，默认 `115200 baud` | USB 串口传输底盘状态与安全速度指令；这不是 TCP 端口 |

“通信延迟”指标表示树莓派 Gateway 到平台 WebSocket 的应用层往返时间（RTT），不包含浏览器渲染耗时。实车应让树莓派主动连接平台，不需要从平台反向开放树莓派端口。

## 完整边缘链路演示

平台运行后，另开一个终端启动树莓派 Gateway 数字孪生：

```powershell
cd D:\go\robot-agent-platform
python -m edge_gateway --mode mock --server ws://127.0.0.1:8000 --robot-id auditbot-edge-mock
```

页面选择 `auditbot-edge-mock`，申请控制权后可输入：

```text
巡查 A 区，发现杯子则靠近到 0.5 米拍照存证，然后返回起点
```

平台会显示平台 Gate、树莓派 Gate、任务进度、地标、审计证据和结构化巡检报告。

## 树莓派局域网启动

默认只监听本机。需要让同一 WiFi 下的电脑或手机访问时，显式设置监听地址：

```bash
export ROBOT_AGENT_HOST=0.0.0.0
export ROBOT_AGENT_PORT=8000
export ROBOT_GATEWAY_TOKEN='replace-with-a-device-token'
python run.py
```

然后访问 `http://<树莓派局域网IP>:8000`。

当前版本面向本机或受信任局域网。接入公网前需要在反向代理层启用 HTTPS/WSS、用户身份认证和访问控制。

## 控制链路

```text
浏览器 / 语音
      ↓
Agent Planner（云端 LLM 或本地规则）
      ↓
Safety Gate（连接、急停、能力、定位、电量、心跳、围栏）
      ↓
Mission Executor / Nav2
      ↓ /cmd_vel_raw
树莓派 Safety Gate
      ↓ /cmd_vel_safe
ESP32-S3 底盘控制与硬件看门狗
```

急停是独立锁存状态。触发后，任何探索或导航任务都会被 Gate 拒绝，必须在底盘速度为零时单独执行人工复位。

## 测试

```powershell
python -m unittest discover -s tests -v
python -m compileall backend edge_gateway tests run.py
```

测试覆盖：

- 标志物导航与本地中文指令路由
- 急停优先级、锁存和人工复位
- 越界任务拒绝与证据记录
- 任务计划和 Gate 数据持久化
- 哈希链完整性
- 前端元素契约和 ES Module 引用
- Gateway 命令 TTL、幂等和急停抢占
- 原子巡检的报告、地标和边缘证据回传
- 终态前最终遥测、雷达/ESP32 新鲜度和 WebSocket 正常断线
- 平台 pending 命令清理与前端单页 API 契约

## 真实小车接入

见 [Gateway v2.1 协议](docs/GATEWAY_PROTOCOL.md) 和 [树莓派部署步骤](docs/RASPBERRY_PI_DEPLOYMENT.md)。树莓派上的 Gateway 主动连接平台，并把任务映射到 ROS2 Topic、Service 或 Nav2 Action。云端模型和浏览器都不直接控制 `/cmd_vel`。
