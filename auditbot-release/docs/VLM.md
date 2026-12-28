# AuditBot 视觉看板 · 第一阶段

需要按指定路线寻物和复核时，请看[第二阶段操作手册](VLM_AGENT.md)。

用一张照片提问，核对模型回答、物体清单和不确定项，再下载 JSON。看板只监听本机回环地址，独立于 ROS 和原有控制台。它不会发布速度、修改任务或推算地图坐标。

## 1. 安装

建议使用 Python 3.12 和独立虚拟环境。仅抽取录像帧时需要 PATH 中的 ffmpeg 和 ffprobe。无需摄像头或实车。在新目录中执行以下命令，已有仓库可以直接切换到 `feat/vlm-agent` 后进入 `auditbot-release`。

```bash
git clone --single-branch --branch feat/vlm-agent https://github.com/zhanhjie12/audiobot.git audiobot-vlm
cd audiobot-vlm/auditbot-release
python -m venv .venv
```

在 Windows PowerShell 中运行 `.\.venv\Scripts\Activate.ps1`，在 Linux 中运行 `source .venv/bin/activate`。然后安装依赖，后续命令均在 `app` 下执行。

```bash
python -m pip install -r requirements-vlm.txt
cd app
```

## 2. 启动本机推理

本次实测使用 Windows x64 CPU。将 [llama.cpp b13368](https://github.com/ggml-org/llama.cpp/releases/tag/b13368) 的 `llama-b13368-bin-win-cpu-x64.zip` 解压到仓库外的 `engine` 目录，保留同目录的 DLL。从 [Qwen3-VL-2B-Instruct-GGUF 固定版本](https://huggingface.co/ggml-org/Qwen3-VL-2B-Instruct-GGUF/tree/ea6a11058182570be6436b9a2e4ee7f7b49f908d) 下载下列两个文件。示例路径可替换为自己的绝对路径。

```text
D:/AuditBot-VLM/
├── engine/llama-server.exe
├── Qwen3-VL-2B-Instruct-Q8_0.gguf
└── mmproj-Qwen3-VL-2B-Instruct-Q8_0.gguf
```

```bash
python -m vlm.local --bundle "D:/AuditBot-VLM" --open
```

浏览器自动打开 [本机看板](http://127.0.0.1:5088/)。如果端口占用，追加 `--port 5089`。启动器在临时端口上运行带随机密钥的推理服务。按 Ctrl+C 退出并停止该服务。

1. 首次启动没有样本也可使用。上传 JPEG、PNG 或 WebP 静态图片，最大 8 MiB、1600 万像素，短边至少 32 像素。
2. 输入问题，例如“画面中杯子和瓶子分别是什么颜色？它们位于画面的哪一侧？”点击分析。一次只处理一张图。
3. 对照原图检查回答、物体和不确定项。小图可能误识别，尽量选停车时的清晰原图。手动分析不会写入样本目录，需保留时下载 JSON。
4. 若仅查看已有批量记录，运行 `python -m vlm` 并手动打开看板即可。新的问题需要可用的模型服务。

## 3. 复现实车录像评测

仓库不包含录像、抽帧、推理记录或权重。准备两段未经二次剪辑的原片。看板录屏为 1920×1080，实车侧全景为 1280×720，均为 30 fps。下列命令会替换同名样本和评测记录，需要留存时请先备份。

```bash
python -m vlm.extract --board "D:/videos/演示视频_看板侧.mp4" --vehicle "D:/videos/演示视频_实车侧.mp4"
python -m vlm.local --bundle "D:/AuditBot-VLM" --evaluate
python -m vlm.local --bundle "D:/AuditBot-VLM" --open
```

抽帧后先检查 `runtime/vlm/*.jpg`。四张车载画面只裁取看板中的相机区域，排除任务和识别文字。第五张来自外部实车录像，保留全景。两段时间均按各自原片起点计算。使用其他目录时，抽帧传 `--out`，评测和启动传相同的 `--data`。取景区域和时间写在 [extract.py](../app/vlm/extract.py)，更换录像需同时复核 [evaluate.py](../app/vlm/evaluate.py) 中的人工标签。

批量评测对每张图使用同一问题，逐帧写入同名 JSON。刷新看板后可切换查看记录。看板会校验记录格式和送入模型的 JPEG 摘要，图片变化后请重新评测。

| 来源与时间 | 画面 | 人工标注的杯瓶类别 | 实测类别 | 耗时 |
| --- | --- | --- | --- | ---: |
| 看板 00:34.5 | A 点停车 | 瓶 | 瓶 | 7.03 秒 |
| 看板 01:05.5 | B 点停车 | 瓶 | 瓶 | 5.77 秒 |
| 看板 01:52.5 | 转向途中 | 无 | 无 | 4.86 秒 |
| 看板 02:09.4 | 停车原图 | 杯、瓶 | 杯、瓶 | 13.30 秒 |
| 实车 00:36.0 | 场地全景 | 杯、瓶 | 杯、瓶 | 14.33 秒 |

**如何解读 5/5**　仅比较每张图有无杯、瓶两类，集合完全匹配才通过。退出码 0 表示全匹配，1 表示类别不匹配，2 表示配置、文件或推理错误。开发时用过这五张图调整提示词与缩放方式，结果仅用于回归，不能代表新场景准确率。数量、颜色、方位及其他物体未计分，全景中模型漏报了小车。

额外上传看板 00:42 的 232×130 小图时，模型把杯子标为 `bin`。01:58 的图片中，模型答对了白瓶在深灰杯左侧，但杯子相对瓶子靠右与杯子位于画面右区是不同判断。位置需要对照图片复核。

## 4. 结构化输出与其他模型

`GET /api/session` 返回模型标识、默认问题和可用样本。向 `POST /api/analyze` 发送 multipart 表单，提供 `question`（1–400 字符）及 `image` 文件或 `sample` 样本 ID，二选一。请求头需带 `X-AuditBot: image`。本机调用示例使用已提取的停车原图。

```bash
curl -H "X-AuditBot: image" -F "sample=detail" -F "question=杯子是什么颜色？" http://127.0.0.1:5088/api/analyze
```

| 字段 | 含义 |
| --- | --- |
| version, model, question | 结构版本 1、模型名、本次问题 |
| image_sha256, created_at, latency_ms | 去掉元数据并缩放后的输入摘要、UTC 时间、请求耗时（毫秒） |
| result.answer | 中文回答 |
| result.objects[] | 每个物体一项，含 name、color、position。方位按图像横向三等分，取 left、center、right 或 unknown |
| result.uncertain[] | 模型主动报告的疑点。空数组也可能有误判 |

模型输出截断、非 JSON、字段缺失或多余、方位异常时会报错，不生成替代答案。接口及提示词见 [core.py](../app/vlm/core.py)。

已有服务可直接用 `python -m vlm` 或 `python -m vlm.evaluate`，要求支持图文消息及兼容的 `/chat/completions`。设置进程环境变量 `VLM_BASE_URL`（默认 `http://127.0.0.1:8091/v1`）、`VLM_MODEL`（本机默认 `auditbot-vlm`）。默认 `VLM_FORMAT=json_schema`，仅支持 JSON 对象时可设为 `json_object`，本地仍会校验字段。

外部服务需要 HTTPS、显式模型名和 `VLM_API_KEY`，请勿把密钥提交到仓库。看板每次向外部服务发送图片前需要确认，接口要求 `consent=yes`，批量评测要求 `--allow-remote`。确认画面和问题可外发后再使用。

离线单元测试无需启动模型。在 `app` 中运行以下命令。

```bash
python -m pip install -r ../requirements-dev.txt
python -m pytest -q tests/test_vlm.py
```
