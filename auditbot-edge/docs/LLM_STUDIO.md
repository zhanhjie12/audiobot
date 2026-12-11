# 本地语义 LLM 工作台

## 流式对话

网页对话使用 `POST /api/llm/chat/stream`：后端向服务商发送 `stream: true`，
将 SSE 中的 `choices[0].delta.content` 逐段转发。网页用 Fetch ReadableStream
持续解码，生成时显示原始文字，完成后整理 JSON 回复并展示首段与总耗时。
“停止生成”中断浏览器连接，后端关闭上游流；已收到的内容保留并标记未完成。
首段时间从后端发起供应商请求计时，不包括浏览器到后端的网络耗时。

流式事件包含 context、delta、done、error；网络中断、输出截断或空响应不会标为成功。
供应商不支持 SSE 时明确报错，不自动重发以免产生重复费用。
连续等待上游数据最多 45 秒、连接最多 10 秒、总请求最多 180 秒。
原 `/api/llm/chat` 和“测试完整链路”保留完整回复模式。
流式显示减少等待完整回复的时间，不保证模型首段生成时间会缩短。

网络默认沿用系统代理。如果代理端口未运行会导致连接被拒绝。
确认网络允许直连时，可在启动终端设置 `LLM_PROXY_MODE=direct` 后重启；TLS 证书验证保持开启。

现已增加树莓派直连控制面板，部署及 ESP32 串口适配见 [直连控制说明](DIRECT_CONTROL.md)。
LLM 输出仍仅作为建议，手动控制使用独立的 `/ws/direct` 通道。

当前 `python run.py` 启动独立的 LLM 工作台，默认 http://127.0.0.1:8000。
两份课程 PPT 没有 Web 原型；页面按 C05 检测 → C06 语义地图 → LLM 理解流程设计。

## 启动

在项目目录的 PowerShell 中设置服务商提供的值，再启动：

```powershell
$env:LLM_API_KEY = "你的密钥"
$env:LLM_BASE_URL = "https://你的服务地址/v1"
$env:LLM_MODEL = "你的模型ID"
python run.py
```

接口须兼容 Chat Completions。后端会在根地址后拼接 `/chat/completions`。
配置文件为项目根目录 `.env`，可参考 `.env.example`。网页“保存配置”写入地址、模型及
非空密钥；“保存密钥到本机”可单独更新密钥。留空保留原密钥，保存后清空输入框。
服务重启自动读取文件，不回显密钥，也不写入浏览器存储。
优先级：`.env` 非空值 → 系统环境变量 → 旧 `data/llm_config.json`（仅地址和模型）。
手动编辑 `.env` 后重启服务；网页保存立即生效。文件是本机明文，已加入 Git 忽略，
分享项目或备份到公共位置时不要包含 `.env`。
点击“测试完整链路”会使用当前语义清单调用实际对话流程，产生一次真实请求，
返回检查步骤、模型原始回复和耗时；“配置就绪”仅表示必需配置存在。
尚未实现供应商专用协议、流式输出或自动工具执行。

## 课程语义清单

导入 JSON 数组或 `{"objects": [...], "metadata": {...}}`，每条记录必须包含：

```json
{
  "objects": [
    {"label": "cup", "x": 1.0, "y": 0.4, "conf": 0.88,
     "last_seen": "2026-10-16T10:00:00+08:00", "n_obs": 3}
  ],
  "metadata": {"position_method": "teaching approximation r=1.0m"}
}
```

此片段只展示格式，不是实时观测。坐标单位为米，时间需要时区。
最大 300 条记录，文件最大 512000 字节。导入会替换 `data/semantic_map.json`。
也可让树莓派程序同步更新该文件，建议写临时文件再原子替换，避免半个 JSON。

有效期按 person、handheld（cup/bottle/backpack）、furniture（chair/table）设置实测秒数及依据，
保存在 `data/semantic_rules.json`。不预设阈值。其他类别或无规则标记 unknown。
每次请求重新计算 age_s；超过有效期为 stale，明显晚于服务器时钟为 future。
fresh 仅表示未过期，不代表坐标精度或导航可达性。

## 接口与代码

- `backend/llm_app.py`：配置、文件契约校验、时效判断、模型请求。
- `llm_frontend/`：单页界面；对话仅存在当前浏览器页面，每次请求独立。
- `GET /api/llm/status`：不含密钥的配置状态。
- `POST /api/llm/config`：`base_url`、`model`、可选 `api_key`，原子保存到 `.env`。
- `PUT /api/llm/key`：仅更新 `.env` 中的 `LLM_API_KEY`。
- `POST /api/llm/test`：测试供应商连接。
- `POST /api/llm/chat`：`message`，返回模型文本、耗时和本次语义快照。
- `GET/PUT /api/semantic-map`：读取/导入；导入体为 `{"json_text":"JSON内容"}`。
- `PUT /api/semantic-rules`：分组规则，每组含 `tau_s` 和 `basis`。

模型输出是建议，未作为可信的车辆动作校验或下发。手动运动走新增的直连控制通道。
旧控制平台代码保留在 `backend/app.py` 和 `frontend/`，默认入口不加载。
旧平台的监控、WebSocket 和控制路由不属于当前 LLM 服务。
