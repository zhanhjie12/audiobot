# VLM 第三阶段 · 推理加速与实车联调

推荐让有独立显卡的工作站持续运行视觉模型。树莓派负责 ROS 相机、同帧检测、任务规划、停车与复核。VLM 在停车取样时推理，不控制避障或底盘速度。实车流程默认关闭，需显式传入 `--vlm-agent`。

## 1. 工作站准备

在两端拉取 `feat/vlm-agent`。已有工程先保留现场地图、标定与配置。新目录可用以下命令。

```bash
git clone --single-branch --branch feat/vlm-agent https://github.com/zhanhjie12/audiobot.git audiobot-vlm
cd audiobot-vlm/auditbot-release
```

按[第一阶段环境和模型准备](VLM.md)安装 Python 依赖，准备两个 Q8_0 GGUF 文件和 CPU 引擎。下载 [llama.cpp b13368 Windows Vulkan x64](https://github.com/ggml-org/llama.cpp/releases/download/b13368/llama-b13368-bin-win-vulkan-x64.zip)，核对 SHA-256 为 `77549767d85ad0fa04d8c5823394baad7b24ee032e2f444b065c65d51e125a07`，将全部文件解压到独立的 `engine-vulkan`。保留其 DLL，勿覆盖 CPU 版。

```text
D:/AuditBot-VLM/
├── engine/llama-server.exe
├── engine-vulkan/llama-server.exe
├── Qwen3-VL-2B-Instruct-Q8_0.gguf
└── mmproj-Qwen3-VL-2B-Instruct-Q8_0.gguf
```

在 `auditbot-release/app` 下执行以下命令。Linux 使用相应平台的 llama-server，省略 .exe。已实测的组合是 Windows x64、RTX 4060 Laptop 和 b13368。

```bash
python -m vlm.local --serve --backend vulkan --bundle "D:/AuditBot-VLM"
```

- 看到显卡名称、预热完成和 `http://127.0.0.1:8091/v1` 后保持窗口打开。Ctrl+C 停止。端口 5088 仍用于第一阶段单图看板。
- `auto` 通过引擎设备列表选择可用显存至少 3500 MiB 的 NVIDIA、Radeon RX 或 Intel Arc 设备。找不到时使用 CPU。`vulkan` 要求匹配硬件，`cpu` 强制 CPU。显存阈值是本项目的筛选值，启动后仍以实际引擎状态为准。
- 服务只绑定工作站回环地址，默认无密钥。可在两端进程配置相同的 `VLM_API_KEY`。远端画面只应传到获准处理该画面的工作站。不要将 API 密钥或现场图像提交到仓库。

## 2. 不上车先测录像

使用[第二阶段的两段原片](VLM_AGENT.md)，安装 FFmpeg 和 ffprobe。先停止上面的常驻服务以释放显存，回放命令会自行加载临时模型并在结束后清理。以下命令均在 `app` 下执行。

```bash
python -m vlm.replay --bundle "D:/AuditBot-VLM" --backend vulkan --deadline-ms 5000 --board "D:/videos/演示视频_看板侧.mp4" --vehicle "D:/videos/演示视频_实车侧.mp4"
python -m vlm.replay --bundle "D:/AuditBot-VLM" --backend cpu --board "D:/videos/演示视频_看板侧.mp4" --vehicle "D:/videos/演示视频_实车侧.mp4"
```

每轮输出到独立的 `runtime/vlm-replay/<时间>`。打开 `index.html` 查看视觉审计和延迟，`performance.json` 含设备、启动时间、预热时间、每次请求的图片摘要、动作及统计。失败时保留明细，不计算成功场景的平均值。退出码 0 表示三个场景的预期行为均匹配。CPU 离线回放默认 30 秒，GPU 默认 5 秒，实车默认始终为 5 秒。

### 本次实测

两端使用同一版 Qwen3-VL-2B-Instruct-Q8_0、相同图像处理和提示词。8 次请求中含一次跨场景重复画面。按顺序核对输入摘要、动作和同帧审计支持的类别，三轮一致。预热使用 640 和 1024 宽的纯色图片，单独计时。

| 运行方式 | 平均推理 | 中位数 | P95 | 场景 |
| --- | ---: | ---: | ---: | ---: |
| 第二阶段 CPU 原版 | 8006.5 ms | 6784.5 ms | 15602 ms | 3/3 |
| 第三阶段 CPU 预热 | 7938.1 ms | 6419.5 ms | 15311 ms | 3/3 |
| 第三阶段 RTX 4060 预热 | 1019.5 ms | 881.5 ms | 1789 ms | 3/3 |

GPU 这轮加载 7.50 秒、预热 10.72 秒，任务阶段从抽帧返回到决策的 P95 为 1829 ms。推理耗时包含模型 HTTP 请求与解析，不包括导航、停车、抽帧、加载与预热。8 个样本的最近秩 P95 等于最大值。推理来自真实模型，导航为数字孪生，同帧检测来自人工标注，未实测车载网络和硬件。报告不能用于推断连续视频帧率。

三项分别验证跨站寻杯、首站寻瓶后跳过下一站、复核漏检时拒绝确认。还可以将回放参数改为 `--deadline-ms 100` 注入超时。在这台工作站上三项均显示 FAIL，退出码 1，三份 `result.json` 都应显示锁停、无决策、无成功报告。这是有意触发的负向测试，不要修改实车配置来复现。

## 3. 连接实车并在急停状态做只读检查

1. 先按[实车联调手册](../field-test/README.md)完成车端 ROS 2 Jazzy、地图、话题、相机、独立检测器、底盘与电池检查。使用车端原有环境安装 `requirements-vlm.txt`。核实 `brain/config_exhibit.yaml` 及检测器权重，确认没有第二套控制进程。
2. 工作站重新启动常驻推理服务。另开终端，将下方的 `robot@ROBOT_IP` 换成车端实际账户和地址。隧道将树莓派的 8091 转到工作站模型，将工作站的 5000 转到车端任务看板。保持隧道窗口打开。

```bash
ssh -N -o ExitOnForwardFailure=yes -R 127.0.0.1:8091:127.0.0.1:8091 -L 127.0.0.1:5000:127.0.0.1:5000 robot@ROBOT_IP
```

3. 在树莓派工程的 `auditbot-release/app` 下保持急停，执行预检。车端默认模型别名是 `auditbot-vlm`，接口为 `http://127.0.0.1:8091/v1`。如有旧环境变量请检查 `VLM_BASE_URL` 和 `VLM_MODEL`。预检使用纯色图验证图文接口和结构化输出。

```bash
bash launch/run_car.sh --config brain/config_exhibit.yaml --vlm-agent --check
```

4. 现场条件就绪后，依照现有联调手册启动 micro-ROS Agent，并使用以下入口启动实车栈，保持急停。避免同时启动旧展位服务。启动时会再次检查模型。

```bash
bash launch/run_car.sh --config brain/config_exhibit.yaml --vlm-agent
```

5. 在相同 ROS 域的另一个车端终端进入 `auditbot-release/app`，加载 ROS 环境后执行只读联调检查。该命令订阅相机、检测和电量，向配置的模型发送一张真实相机图，不发运动指令、不解除急停、不保存照片。

```bash
source ../deploy/scripts/environment.sh
auditbot_ros_environment
python3 -m vlm.field_check --config brain/config_exhibit.yaml
```

6. 检查输出的 `status`、相机频率、同帧时间戳、电量、推理耗时和帧龄。相机无新帧、时间戳不匹配、反馈过期、电量不足或超时均应先排查。读数正常仅表示这些接口可用。完成原有定位、围栏、停车和控制权检查后，再按现场流程解锁。
7. 在工作站打开 [任务看板](http://127.0.0.1:5000/)，先运行 `视觉寻物：原地找杯子，拍照复核`。核对两张不同照片、审计编号、帧龄和结果。再试已登记的 A 点。展位默认只有 A 点，不要把仿真 B、C 坐标直接用于实车。

## 4. 超时与故障处理

- 实车根据相机源时间计算初始帧龄，此后用单调时钟累计，直到停车和反馈复核完成。配置项为 `brain.visual_frame_timeout_s`。模拟回放从 FFmpeg 取帧返回开始计时，抽帧开销另记。
- 等待推理时，任务线程约每 50 ms 检查一次急停、控制权、电量和相机反馈。该间隔不是物理制动时间保证。单任务仅允许一个未完成请求。超时先锁停并拒绝迟到结果，后台 HTTP 请求可能仍在结束，期间拒绝新视觉任务。
- 看板显示帧龄和推理时间。反复超时时，先检查实际使用的设备、模型预热、网络转发和相机检测延迟，保留证据链排查。急停不会自动解除。
- 离线测试可在 `app` 下执行 `python -m pytest -q tests/test_visual_task.py tests/test_vlm_realtime.py tests/test_vlm.py`，开发依赖见 `requirements-dev.txt`。
