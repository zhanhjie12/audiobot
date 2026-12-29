# AuditBot：可审计的三层脑智能小车

**深度视觉特征**　[第八阶段使用手册](docs/VLM_REID.md) · 按需启用 DINOv2 和 CLIP，复现实车视频对照与跨点寻物任务。

**稠密三维语义重建**　[第七阶段使用手册](docs/VLM_DENSE.md) · 原片模拟、实车深度采集、离线体素融合与跨视角重识别对照。

**跨视角重识别与主动探索**　[第六阶段使用手册](docs/VLM_EXPLORE.md) · 在三维语义地图查看多个机位的证据，用原片复现白瓶重识别和黄瓶排除。

**开放词汇定位与实例记忆**　[第五阶段使用手册](docs/VLM_GROUNDING.md) · 录像评测、看板标框、按编号复查与候选证据说明。

**空间记忆与自主重规划**　[第四阶段使用手册](docs/VLM_MEMORY.md) · 查看历史观察点、复查目标和模拟导航不可达。

**VLM 实车联调**　[第三阶段操作手册](docs/VLM_REALTIME.md) · GPU 加速、模型预热、只读联调检查与性能报告。

**VLM 视觉寻物**　[第二阶段操作手册](docs/VLM_AGENT.md) · 支持录像模拟与实车任务看板，实车需显式开启。

**VLM 视觉理解**　[本地模型、看板和实车视频评测](docs/VLM.md) · 第一阶段独立运行，仅读取图片，不下发运动指令。

**接车入口**　[先看环境和联调步骤](field-test/README.md) · [离线预检](field-test/preflight.py) · [实车测试记录](field-test/实车测试记录.csv)

本页及本目录下安装文档中的项目根目录均指 `auditbot-release/`。车端 Ubuntu 24.04 配好 Jazzy 软件源后，在新终端运行 `/usr/bin/python3 field-test/setup_robot.py --install` [一键检查并补装软件](field-test/README.md#2-拉取与预检)。去掉 `--install` 只检查。软件通过后运行 `.venv/bin/python field-test/preflight.py --voice`。两步均不发运动指令。原场地只有 A 区，必须实测并配置 B 点才能跑双点巡检。

ESP32-S3 执行底盘控制，树莓派运行 ROS 2 Jazzy、Nav2 和安全门，应用层完成自然语言任务规划、网页控制和证据链记录。支持场地内坐标导航、原地找杯子、基础前进与转角、离线语音，以及不连接硬件的数字孪生演示。

本仓库由当前实车项目整理，保留现有运动控制和安全参数。实测场地配置对应 `survey_20261015_110009`，地图原点为 S 点；换场地或换硬件需要重新测量和配置。

## 目录

| 目录 | 内容 |
| --- | --- |
| `app/` | 大脑、桥接、看板、安全门、相机、检测、语音、启动及测试 |
| `firmware/esp32s3/` | 电机、编码器、IMU、电池、蜂鸣器固件与主机测试 |
| `ros2_ws/src/` | `robot_bringup` 与 STL-19P 雷达驱动 |
| `maps/` | 当前导航地图和配套测量记录 |
| `deploy/` | 可迁移的启动环境、Agent 脚本、systemd 服务模板 |
| `dependencies/` | Agent 固定提交和开发版本记录 |
| `third_party/` | micro-ROS ESP-IDF 组件源码及原始许可证 |
| `models/` | 模型下载地址和校验信息，不含模型权重 |
| `tools/` | 实车只读记录与发布检查工具 |
| `docs/` | 安装、部署、硬件与发布整理说明 |

## 先运行数字孪生

在 Ubuntu / Python 3.12 环境，从仓库根目录执行：

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
bash app/launch/run_twin.sh
```

浏览器打开 <http://127.0.0.1:5000/?exhibit=1>。此模式的运动、检测与相机画面为模拟数据；无需 ROS、控制板、模型权重或 API 密钥。

## 实车安装与运行

按 [安装说明](docs/INSTALL.md) 构建 ROS 工作空间、安装检测和语音模型，再按 [部署说明](docs/DEPLOYMENT.md) 安装服务并启动。发布整理时没有烧录固件、启动实车服务或执行运动验收。

- “去 A 区”只导航；明确说“找杯子”才旋转搜索，最多一圈，发现后停车确认并拍照。
- 当前场地平移限速 0.05 m/s，角速度上限 0.30 rad/s；固件保留 300 ms 指令超时停车和锁存急停。
- 实车启动后需要操作者确认实际位姿、获取控制权并显式解除急停。
- 实车示例配置使用 RT-DETRv2-S 在相机帧中检测杯子。检测结果保留图像原始时间戳，停车后须用新帧确认才保存照片。安装权重见 [模型说明](models/README.md)。
- 相机内参仍未标定，`vision_calibrated=false`。RT-DETRv2-S 在目标树莓派上的延迟和整车寻杯流程待实测。
- 在线 LLM 可通过环境变量配置；未提供密钥时使用离线规划。VLM 图像报告需要支持图像输入的独立模型配置。

## 验证

```bash
python -m pip install -r requirements-dev.txt
cd app
python -m pytest -q -p no:cacheprovider tests
```

ROS 相关测试需要加载 Jazzy 环境；缺少依赖时部分测试会跳过。完整发布检查和固件测试见 [验证记录](docs/VALIDATION.md)。

## 发布范围

本目录不包含密钥、虚拟环境、模型权重、工具链、旧地图、历史调试和编译产物。原实车目录另行保留，整理细节见 [发布整理说明](docs/RELEASE_NOTES.md)。第三方源码和前端依赖的授权信息见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)；本次整理没有替项目原创部分新增许可证。
