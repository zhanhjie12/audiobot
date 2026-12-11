# Agent 任务闭环

当前默认服务 `backend/llm_app.py` 已接入工具调用与任务执行。模型读取工具结果后决定下一步；实际运动、任务状态和验收结果由后端执行器产生。

## 使用

1. 启动 `python run.py`，打开服务地址（默认端口 8000；本次运行端口 8001）。
2. 在小车控制区选择“模拟联调”，点击“启动模拟”。每个连接有独立的模拟车和任务会话。
3. 模型设置沿用网页保存或 `.env` 中的配置，模型接口须支持 Chat Completions 的 `tools` / `tool_calls`。
4. 在“Agent 任务”模式输入“前往 cup-001”。任务卡显示目标和等待确认状态。
5. 点击“确认执行”。地图显示同一辆模拟车的运动，任务卡持续显示进度。
6. 到达停靠点并停止后，展示执行器证据和模型总结。停车、急停、取消或断线会终止当前任务，重新连接不会恢复旧任务。

不调用模型时，可点击“本地演示”验证准备、确认、运动、验收流程；页面会明确标明未调用 LLM。“普通对话”保留原有流式回答。

## 模块职责

| 模块 | 职责 |
| --- | --- |
| `backend/agent_runtime.py` | 工具白名单、推理循环、会话、任务状态机、模拟导航、验收、结果总结 |
| `backend/direct_control.py` | WebSocket、小车遥测、控制权、停车与急停；提供同一模拟车供执行器使用 |
| `llm_frontend/agent.js` | 指令、确认、取消、场景选择、进度与证据展示 |
| `backend/llm_config.py` | 复用既有持久化模型配置，密钥仅由后端读取 |

```text
用户指令 → LLM → 状态/地图工具 → 准备任务
                                  ↓
                              用户确认
                                  ↓
                           执行器 → 模拟车
                                  ↑       ↓
                                  └─ 遥测 ┘
                                  ↓
                       到达且停止 → 执行证据 → 模型总结
```

任务状态：`awaiting_confirmation → running → succeeded / failed / cancelled`。重复确认不重启任务；同一请求 ID 不重复规划。模型没有确认运动的工具，只能准备和取消任务。

## 工具与接口

工具：`get_robot_status`、`get_semantic_map`、`inspect_scene`、`navigate_to_target`、`get_task_status`、`cancel_task`。

| 接口 | 用途 |
| --- | --- |
| `POST /api/agent/run` | `{session_id, request_id, message}`，执行工具调用循环 |
| `GET /api/agent/state?session_id=...` | 当前任务、工具记录与目标清单 |
| `POST /api/agent/confirm` | `{session_id, task_id}`，确认当前准备的任务 |
| `POST /api/agent/cancel` | `{session_id, task_id}`，取消任务并停车 |
| `POST /api/agent/demo` | `{session_id}`，不调用 LLM 的本地演示 |
| `POST /api/agent/scene` | `{session_id, scenario}`，切换模拟测试场景 |

`session_id` 由 `/ws/demo` 的状态消息 `agent_session` 字段返回，WebSocket 必须保持连接和心跳。网页自动处理这些步骤。省略会话时只提供当前真实控制器的只读能力；不能启动实车导航。任务规划请求返回完整工具循环结果，任务进度通过轮询和现有 WebSocket 更新。

## 验收与异常

- 模拟目标有唯一编号和 30 秒观测有效期。模型可重新观察一次；确认和执行时再次检查有效性及坐标。
- 同类目标有多个时，需用户明确目标编号。当前执行器不解析“左边那个”等空间指代。
- 导航使用空场景直线控制：在目标前约 0.25 m 停靠，距离停靠点不超过 0.05 m，连续两次遥测速度接近零才成功。
- 验收证据包含来源、停靠误差、停止状态、模拟目标复核和位姿。模型总结不能改变任务终态。
- 场景支持 `normal`、`stale`、`missing`、`ambiguous`、`blocked`、`localization_lost`。路径阻挡、定位失效或超时返回失败，不自动绕行。
- 工具轮数、调用次数和请求时间均有上限；模型失败不会自动确认运动。

## 当前范围与实车接入

目前完成的是同一模拟车上的 Agent 闭环。模拟重观察没有使用摄像头；路径阻挡是测试场景注入，并非传感器避障。已有手动 WebSocket / USB 串口控制保持独立可用。

要启用 ESP32-S3 + 树莓派的自主导航，还需将执行器接入真实定位和 Nav2 等导航接口，上报进度/失败/到达状态，接入相机语义目标及实测到达复核。真实目标应由感知系统提供稳定 `target_id`；当前导入地图未提供编号时生成的编号只标识该次地图快照。

任务和工具记录目前保存在服务内存中：每会话最多保留 20 个任务、30 条工具记录和 30 个请求缓存；服务重启后不恢复任务。本版未实现持久化任务队列、跨设备会话恢复或实车自动避障。

## 检查

```powershell
python -m unittest discover -s tests -q
node tests/frontend_interactions.cjs
```

测试覆盖无确认不运动、重复确认、完成验收、取消/断线/急停、目标失效/歧义、路径阻挡、定位失效、超时、工具调用循环，以及前端任务操作。
