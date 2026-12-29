# AuditBot · 室内巡检与寻物机器人

**VLM 第八阶段**　[DINOv2 与 CLIP 跨视角重识别](auditbot-release/docs/VLM_REID.md) · 双帧比对同类目标，回放彩色与灰度样本，检查误匹配和漏认。

**VLM 第七阶段**　[稠密语义点云与跨视角识别评测](auditbot-release/docs/VLM_DENSE.md) · 融合对齐深度和多帧实例证据，导出可交互点云，比较不同视角和亮度下的外观匹配。

**VLM 第六阶段**　[跨视角重识别、三维语义地图和主动探索](auditbot-release/docs/VLM_EXPLORE.md) · 结合外观与测距关联不同点位的同一物体，在授权范围内选择下一个观察点。

**VLM 第五阶段**　[开放词汇目标定位与实例级空间记忆](auditbot-release/docs/VLM_GROUNDING.md) · 按描述框选多个目标，区分同类物品，重新加载证据后按编号复查。

**VLM 第四阶段**　[空间记忆、自主选路和录像复现](auditbot-release/docs/VLM_MEMORY.md) · 按历史证据优先复查，在授权点位内重新规划。指定顺序的任务仍按原顺序执行。

**VLM 第三阶段**　[GPU 推理、录像性能测试与实车联调](auditbot-release/docs/VLM_REALTIME.md) · 工作站常驻模型，车端检查相机与检测同步、帧龄和超时锁停。

**VLM 第二阶段**　[运行录像闭环测试、接入 ROS 相机和任务看板](auditbot-release/docs/VLM_AGENT.md) · 指定路线寻物，双帧复核后提前结束搜索。

**VLM 第一阶段**　[启动视觉看板、用实车录像抽帧评测](auditbot-release/docs/VLM.md) · 支持图片提问、结构化结果和 JSON 下载，无需接车。

## 实车联调先看这里

**环境**　树莓派 Ubuntu、Python 3.12、ROS 2 Jazzy、Nav2、AMCL、vision_msgs、已构建的 `ros2_ws` 和 micro-ROS Agent。车上需要 ESP32-S3 配套固件、编码器、IMU、STL-19P 雷达、USB 相机和可用急停。另备实测地图、检测权重、支持图片的 VLM 与真实电量话题。下方启动方式还需 Vosk 中文模型。详见[环境清单与从零安装](auditbot-release/field-test/README.md#1-环境清单)。

**第一次接车，先补齐软件再做静态预检。** 在树莓派 Ubuntu 24.04 64 位的新终端执行，准备好 Git、系统 Python 3.12、sudo、网络和 [ROS 2 Jazzy 软件源](auditbot-release/docs/INSTALL.md)。已有车端工程先备份现场配置、地图和服务路径。Git 已包含展开的联调包，也可[单独下载联调包 ZIP](tools/auditbot-field-test.zip)，在已有的新版 `auditbot-release/` 下解压得到 `field-test/`。ZIP 包含安装和预检脚本、手册及空白记录表，需要配合完整工程使用。

```bash
git clone --single-branch -b feat/bounded-replanning https://github.com/zhanhjie12/audiobot.git audiobot-final
cd audiobot-final/auditbot-release
/usr/bin/python3 field-test/setup_robot.py --install && .venv/bin/python field-test/preflight.py --voice
```

仅检查软件可运行 `/usr/bin/python3 field-test/setup_robot.py`。加 `--install` 只补缺项，不会发车。已部署机器从[更新已有副本与安装说明](auditbot-release/field-test/README.md#2-拉取与预检)开始。示例场地约 2 m，只有 A 区。缺 B 点时巡检会整条拒绝。**先核对实际场地、设备和模型，再启动实车。**

1. 在 `auditbot-release/` 按[场地配置与启动](auditbot-release/field-test/README.md#3-场地配置与启动)准备，执行 `bash app/launch/run_car.sh --check`。通过后确认没有旧服务运行，再在现场看护下执行 `bash app/launch/run_car.sh --voice`。
2. [通过 SSH 打开看板并初始化定位](auditbot-release/field-test/README.md#4-连接看板和初始化定位)。实车必须与配置的 S 点、朝向相符才能使用 `--at-s`。保持急停，先核对定位和底盘。
3. [先测停止与断联，再测三条原句](auditbot-release/field-test/README.md#5-分项测试与连续演示)。将结果写入[实车测试记录 CSV](auditbot-release/field-test/实车测试记录.csv)，按[日志与排错说明](auditbot-release/field-test/README.md#6-留证和排错)反馈第一处失败。

实车联调使用 `auditbot-release/` 下的 Jazzy 工程。下文的数字孪生、Edge 和早期课程仿真有独立入口。

> **“去 A 区找杯子，找到后停车拍照。”**

AuditBot 把这句话拆成导航和搜索两步。树莓派检查目标区域、规划路线并处理相机画面，ESP32-S3 负责四轮速度闭环和停车保护。**如果小车停稳后看不到杯子，任务会报告未确认，不会把旋转时的旧画面当作成功照片。**

[运行数字孪生](#运行数字孪生) · [查看联调平台](#联调平台有两个入口) · [复现异常场景](#复现异常场景) · [实车部署说明](auditbot-release/docs/DEPLOYMENT.md)

## 从一句指令到一张可信的照片

```mermaid
flowchart TD
    A["网页下发任务"] --> B["规划动作序列"]
    B --> C{"动作、参数和目标区域是否合法？"}
    C -->|否| X["拒绝执行，返回原因"]
    C -->|是| D["Nav2 导航至 A 区"]
    D --> E{"旋转搜索一圈内发现杯子？"}
    E -->|否| F["停车，记录未找到"]
    E -->|是| G["停车并检查里程计"]
    G --> H{"停稳后的新画面仍有目标？"}
    H -->|是| I["保存照片及检测时间戳"]
    H -->|否| J["放弃旧帧，记录未确认"]
```

| 工程问题 | 处理方式 | 实现与测试 |
| --- | --- | --- |
| 模型给出的坐标越界怎么办？ | 先检查动作白名单、参数类型和目标点到围栏的距离。通过检查后才执行导航。 | [计划校验](auditbot-release/app/brain/gate.py) · [任务执行](auditbot-release/app/brain/mission.py) |
| 旋转中的画面能证明停车后还看得到目标吗？ | 将检测与图像时间戳关联，停稳后重新取帧并核对目标类别、置信度和车身运动状态。 | [视觉复核](auditbot-release/app/brain/ros_robot.py) · [搜寻测试](auditbot-release/app/tests/test_scan_capture.py) |
| 车轮换向或通信中断时如何处理？ | 换向时清除积分项。实车发布版连续 300 ms 未收到速度指令就清零输出，解除急停后等待新指令。 | [底盘控制器](auditbot-release/firmware/esp32s3/main/drive_controller.c) · [主机测试](auditbot-release/firmware/esp32s3/tests/test_drive_controller.c) |

## 检测模型如何接入任务执行

[展位配置](auditbot-release/app/brain/config_exhibit.yaml)使用 **RT-DETRv2-S**。相机输入为 BGR 格式，推理前转为 RGB，模型输出按原图尺寸还原并裁剪。RT-DETRv2 与 YOLO 使用不同的类别编号，系统把 RT-DETRv2 的类别转换成名称，让两条路径都能识别同一个 `cup` 目标。检测结果沿用相机帧的时间戳，供停车后复核。

[后端实现](auditbot-release/app/sensors/detection_models.py) · [ROS 消息转换](auditbot-release/app/sensors/detector_node.py) · [边界框和类别测试](auditbot-release/app/tests/test_detection_models.py) · [下载并校验权重](auditbot-release/models/README.md)

## 运行数字孪生

在 Ubuntu 和 Python 3.12 环境下，从仓库根目录执行以下命令。演示使用模拟运动、检测和画面，无需控制板、ROS、模型权重或 API 密钥。

```bash
cd auditbot-release
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
bash app/launch/run_twin.sh
```

打开 [本地看板](http://127.0.0.1:5000/?exhibit=1)。分别尝试“去 A 区”和“去 A 区找杯子，停车拍照”。第一条只要求导航，第二条还会触发搜索和拍照。是否找到目标取决于模拟场景，成功和未找到两种结果都可以在[测试用例](auditbot-release/app/tests/test_scan_capture.py)中查看。

## 联调平台有两个入口

[auditbot-edge](auditbot-edge/README.md) 是独立的联调项目。它和上面的数字孪生使用不同的后端入口。请在单独的 Python 虚拟环境中运行。

| 入口 | 适合验证什么 | 代码 |
| --- | --- | --- |
| 语义工作台 `python run.py` | 在“模拟联调”中启动模拟车，选择“本地演示”，观察任务准备、人工确认、执行和结果验收。 | [任务流程](auditbot-edge/docs/AGENT_LOOP.md) · [Agent 执行器](auditbot-edge/backend/agent_runtime.py) |
| 设备联调平台 `python run.py --mode platform` | 查看设备状态和控制权，验证 WebSocket 命令、遥测及回执。默认工作台不会挂载这组接口。 | [平台后端](auditbot-edge/backend/app.py) · [控制台](auditbot-edge/frontend) · [网关协议](auditbot-edge/docs/GATEWAY_PROTOCOL.md) |

两种模式默认使用 8000 端口。同时运行时可为平台指定 `--port 8001`。查看[本地模拟网关与云端部署步骤](auditbot-edge/docs/PLATFORM_DEPLOYMENT.md)和 [systemd 服务模板](auditbot-edge/deploy/auditbot-platform.service)。

**断线重试场景**　 浏览器通过 `/ws/platform` 接收状态，树莓派网关通过 `/ws/robot/{robot_id}` 连接平台。平台用[控制权租约](auditbot-edge/backend/control_lease.py)限制多端抢占。网关按 `command_id` 缓存结果，重复收到同一命令时回放已有回执。缓存只在当前进程内有效。详见[网关执行器](auditbot-edge/edge_gateway/runtime.py)。

## 复现异常场景

以下命令从仓库根目录运行。这些测试都使用模拟输入，既不驱动实车，也不需要调用在线模型。

```bash
cd auditbot-edge
python -m pip install -r requirements.txt
python tools/verify_demo.py
python -m unittest discover -s tests -q
```

| 场景 | 可观察的结果 | 用例 |
| --- | --- | --- |
| 同一导航命令到达两次 | 首次返回接受、启动和成功状态，再次发送只收到缓存的成功回执。 | [命令幂等](auditbot-edge/tests/test_edge_gateway.py) |
| 定位或激光数据过期 | 网关拒绝继续执行依赖该数据的命令。 | [反馈时效校验](auditbot-edge/tests/test_edge_gateway.py) |
| 模拟任务中途断开连接 | 原任务终止，重连后不会自动恢复运动。 | [会话与取消](auditbot-edge/tests/test_agent_runtime.py) |

联调套件包含[控制台快照、网关鉴权与心跳回执测试](auditbot-edge/tests/test_platform_entry.py)。实车发布版的应用层回归、固件主机测试和 ROS 验证范围另见[发布验证记录](auditbot-release/docs/VALIDATION.md)。

## 部署与验证范围

- **实车端**　[安装说明](auditbot-release/docs/INSTALL.md)与[部署说明](auditbot-release/docs/DEPLOYMENT.md)覆盖 ROS 2 Jazzy、Nav2、micro-ROS 和树莓派服务。换场地后需要重新测量地图及运行边界。基础配置保留 YOLO，展位配置选用 RT-DETRv2-S。仓库不含权重。树莓派推理帧率和精确测距仍需现场验证。
- **设备接入**　[设备平台部署](auditbot-edge/docs/PLATFORM_DEPLOYMENT.md)采用单进程和 SSH 隧道，包含模拟网关验收步骤。另见[树莓派直连协议](auditbot-edge/docs/DIRECT_CONTROL.md)。真实云主机与实车的联合验收尚未完成。
- **课程仿真**　按[仿真说明](docs/SIMULATION.md)初始化 Git 子模块后，执行 `bash run_web_system.sh --check-sim` 检查启动文件。完整建图和导航需要 ROS 2 Humble。[原课程记录](docs/COURSE_HISTORY.md)保留了早期实验步骤。
