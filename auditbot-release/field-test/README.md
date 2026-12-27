# AuditBot 实车联调包

## 1 环境清单

| 阶段 | 需要备齐 | 怎么确认 |
| --- | --- | --- |
| 离线预检 | Git、Python 3.12、PyYAML | `git --version`、`python3 -c "import yaml"`。这一步不依赖 ROS 和实车 |
| 车端 | 树莓派 Ubuntu，ROS 2 Jazzy，Python 3.12 虚拟环境，OpenCV、Nav2、AMCL、vision_msgs、colcon，建图用 slam_toolbox | [安装与构建](../docs/INSTALL.md)。虚拟环境要用 `--system-site-packages` 以便加载系统 ROS 和 OpenCV |
| 底盘 | ESP32-S3、匹配的固件与轮序、编码器、IMU、可用的物理急停、micro-ROS Agent，串口 921600 | [固件说明](../firmware/esp32s3/README.md)。已有匹配固件可直接检查，只有重新构建固件才需要 ESP-IDF 5.5.5 |
| 感知 | STL-19P 雷达、USB 相机、实际设备路径和安装外参 | 雷达与 ESP32 使用各自的串口。检查 `dialout`、`video` 和按需使用的 `audio` 用户组 |
| 模型 | 默认 RT-DETRv2-S，或匹配实际配置的 YOLO 权重。下文的 `--voice` 启动还会加载 Vosk 中文模型 | [模型下载及校验](../models/README.md)。Git 不含权重，Vosk 应解压至 `models/vosk-model-small-cn-0.22/` |
| 视觉审计 | 可接收图片并返回 JSON 的在线视觉模型、网络和调用额度 | 确认允许发送现场照片。按[部署说明](../docs/DEPLOYMENT.md)配置 `VLM_PROVIDER`、`VLM_BASE_URL`、`VLM_MODEL`、`VLM_API_KEY`。只配置文本模型不能证明视觉服务可用 |
| 电量 | 可信电量计发布 `/battery_state`，类型 `sensor_msgs/msg/BatteryState` | 全场搜索与失败重规划要求 `present=true`、`percentage` 在 0.15 至 1 之间、时间戳不超过 2 秒，且 MCU 电池告警就绪、无低压或采样错误。仓库未提供电量计驱动 |
| 场地和电脑 | 当日地图 YAML 和图像、实测围栏、S 点与起始角、A/B 任务点和三个地标。控制电脑准备 SSH、浏览器和录屏 | 所有位置统一到同一 map 坐标系。车旁设现场操作员，电脑只保留一个控制页 |

软件同学准备版本、配置、模型和日志分析。车端同学提供实测数据，负责实车摆放、急停、放行与录制。第一次只回传预检结果即可。

## 2 拉取与预检

**新副本**　在存放项目的目录执行，保留原车能运行的工程。工作空间、虚拟环境和模型必须在新目录准备好。

```bash
git clone --single-branch -b feat/bounded-replanning https://github.com/zhanhjie12/audiobot.git audiobot-final
cd audiobot-final/auditbot-release
```

**更新已有副本**　在 Git 仓库顶层先执行 `git status -sb`。如果存在现场修改，先单独保留配置、地图和服务文件，改用上面的新副本。下面的 fetch 也适用于原先只跟踪 main 的副本。

```bash
git fetch origin refs/heads/feat/bounded-replanning:refs/remotes/origin/feat/bounded-replanning
if git show-ref --verify --quiet refs/heads/feat/bounded-replanning; then
  git switch feat/bounded-replanning
else
  git switch --no-track -c feat/bounded-replanning origin/feat/bounded-replanning
fi
git merge --ff-only origin/feat/bounded-replanning
cd auditbot-release
```

### 一键检查并补装

后续所有树莓派终端都从 `auditbot-release/` 开始。用 Ubuntu 24.04 64 位（arm64 或 amd64）、系统 Python 3.12 和普通用户的新终端。先确认已配置 [Ubuntu Universe 和 ROS 2 Jazzy 软件源](../docs/INSTALL.md)。首次补装需要网络、足够的磁盘空间和 sudo 权限。不要给整条命令加 sudo，也不用提前激活虚拟环境。联调 ZIP 需要放进完整工程。

```bash
/usr/bin/python3 field-test/setup_robot.py --install
```

只想检查就去掉 `--install`。**退出码 0 表示软件检查通过，1 表示有缺项，2 表示检查或安装出错。** 系统包缺失时，补齐后才能继续核对 ROS 和模型。安装中断可在同一目录重跑。完整环境重复运行时仍会核对版本、导入依赖、检查 rosdep 和校验模型，无须重复安装、拉取或构建。

| 检查项 | 安装模式的处理 |
| --- | --- |
| 系统 | 只向 APT 提交缺失的包，包括缺少的 Jazzy、Nav2、SLAM、OpenCV、ALSA 和构建工具。仅系统安装和 rosdep 初始化等步骤可能提示 sudo 密码 |
| Python | 缺少时创建启用系统包的 `.venv`。按项目两份依赖清单检查，缺包或版本不符才调用 pip。若提示旧虚拟环境不兼容，先备份移走再重试 |
| ROS | 按固定提交补齐 Agent 源码，核对 rosdep，缺构建结果时串行构建。遇到已有不同提交会停下，不重置代码。默认按安装标记判断，更新 ROS 源码后请执行 `/usr/bin/python3 field-test/setup_robot.py --install --rebuild` |
| 模型 | 按 `app/brain/config_exhibit.yaml` 补默认 RT-DETRv2-S 或标准 YOLO11n，并准备中文 Vosk。校验标准权重及 Vosk 压缩包的 SHA-256。已解压的 Vosk 检查关键文件，自定义检测路径只核对文件是否存在。损坏的已有文件先核对、备份移走再重试 |

安装器不刷固件、不改用户组、服务、地图或密钥，不启动节点或发车。仍需现场确认串口权限、急停、真实电量、相机、地图和 VLM。仓库的安装测试使用模拟系统命令和小型模型样本，首次上车应保留实际输出。

### 静态预检

先检查当前版本、控制板和雷达设备路径，拷贝一份记录表到自己的工作目录。预检报告写在仓库外，文件名带时间。

```bash
git rev-parse --short HEAD
ls -l /dev/serial/by-id/ /dev/serial/by-path/ /dev/v4l/by-id/
stamp=$(date +%Y%m%d-%H%M%S)
cp field-test/实车测试记录.csv "$HOME/auditbot-test-$stamp.csv"
if [ -f .venv/bin/activate ]; then source .venv/bin/activate; fi
set -o pipefail
python3 field-test/preflight.py --voice 2>&1 | tee "$HOME/auditbot-preflight-$stamp.txt"
```

[预检脚本](preflight.py)调用离线规划器和静态守门，不启动 ROS、不控制车辆、不请求在线推理。退出码 0 代表静态检查通过，1 代表有待查项，2 代表检查中断。它检查是否包含功能基线 `6736136`，实际版本以本次 HEAD 为准。**未修改的示例配置会报告约 2 m 场地、缺 B 点和没有备选搜索区，这是预期结果。**

手工排错见[安装说明](../docs/INSTALL.md)。只想在电脑上做离线预检时，可跳过车端安装，在当前 Python 虚拟环境运行 `python3 -m pip install PyYAML` 后执行 `python3 field-test/preflight.py --voice`。

## 3 场地配置与启动

1. 在独立测试副本核对 [app/brain/config_exhibit.yaml](../app/brain/config_exhibit.yaml)。根据实际 5 m × 5 m 场地更新 `arena.size`、`fence`、`start`、`start_yaw`、`zones`、`gate.skills.go_to` 的坐标限制及 `real.map_yaml`、`survey_file`。实车不可套用 `config.yaml` 的孪生坐标。
2. `zones` 填区域左下角 x、y 和宽高 w、h，单位米。规划目标为中心，起始角用弧度。围栏角点 B 与巡检 B 区分开登记。按希望的搜寻顺序登记 A/B/C，确认每处能停车、能转向、能看见测试物体。最多重规划两次。
3. 核对 `real.camera_device`、`laser_port`、安装外参及模型路径。相对路径以 `app/` 为基准。没有标定数据时保留 `vision_calibrated: false`，只验收有图像依据的方位，不声称测得物体坐标。若要求 YOLO，同步修改检测后端、权重和类别映射。
4. **统一配置文件。** `initialize_s.py` 和 `capture_drive_attempt.py` 固定读取 `app/brain/config_exhibit.yaml`。只给启动器传另一份 `--config` 会造成不一致。本流程在独立副本使用默认实车配置路径。配置改动后重新预检并保存摘要。
5. 根据[部署说明](../docs/DEPLOYMENT.md)核对 Agent 串口和服务所指的目录。首次配置先用安装器的 `--dry-run` 预览，正式安装会替换同名用户服务。既有服务和前台启动只用一种方式，避免两套节点或串口占用。使用前台方式时在终端 1 配好视觉服务环境变量，避免把密钥写进 Git、命令截图或反馈包。

**终端 1，先检查，后启动。** 检查会生成 `app/runtime/ros/nav2_params.yaml`，不会启动运动。若旧服务仍在运行或下列检查失败，暂停并排查。不要为了通过检查而直接改确认标志。

```bash
systemctl --user status auditbot-exhibit.service microros-agent.service --no-pager
python3 field-test/preflight.py --voice
bash app/launch/run_car.sh --check
```

确认场地、配置与实车匹配，车辆处于物理急停或锁停状态，车旁有人看护，旧后端未运行，才单独启动前台服务并保持终端打开。

```bash
bash app/launch/run_car.sh --voice
```

此方式将看板绑定在树莓派的 127.0.0.1，启动时需加载 Vosk。测试全程可直接输入文字，无需打开麦克风。去掉 `--voice` 会改变默认监听地址，避免把车辆控制页暴露在不受信任网络。

## 4 连接看板和初始化定位

**控制电脑**　把下面的用户名和地址换成实际值。只转发到本机，保留 SSH 连接。

```bash
ssh -N -L 127.0.0.1:5000:127.0.0.1:5000 用户名@树莓派地址
```

打开 [实车看板](http://127.0.0.1:5000/?view=video) 和 [状态页](http://127.0.0.1:5000/health)，核对 `mode=ros`、`busy=false`、`estop=true`。若电脑本机的 5000 端口已有孪生服务，将转发端口的第一个 5000 改为 5001，浏览器也访问 5001。

**树莓派终端 2**　加载同一套 ROS 环境，检查实际话题。加载失败先停止。确认底盘、里程计、相机、检测、雷达有实时更新，单有话题名字不足以放行。初始化前 AMCL 可能还没有位姿。

```bash
source deploy/scripts/environment.sh
auditbot_ros_environment
ros2 topic list
ros2 topic info /battery_state
timeout 5s ros2 topic echo /battery_state --once --qos-reliability best_effort
timeout 5s ros2 topic echo /motor_status --once --qos-reliability best_effort
```

核对 `/scan`、`/odom`、`/image_raw/compressed`、`/detections`、`/safety/state`、`/motor_status`。缺少真实电量反馈时先排查电量计，不能发布固定百分比代替实测。

**仅在车确实已放到所配置的 S 点且车头方向一致时**，保持锁停，在终端 2 执行下列命令。其他起点应由现场人员按实际位姿在 RViz 设置初始位姿。

```bash
python3 app/launch/initialize_s.py --at-s
```

等待初始化成功，核对 `/amcl_pose`、Nav2、围栏、地图与真实位置。该命令不解除急停。控制权和急停解除是两个步骤。只有现场操作员确认安全条件后才可解除，出现异常立即物理急停并结束该轮。

## 5 分项测试与连续演示

| 顺序 | 测试动作 | 通过条件 |
| --- | --- | --- |
| 1 | 锁停下先发下面的第 3 条 | 显示原坐标与越界依据。仅显示“急停”不能算验证了越界规则 |
| 2 | 受控台架先验证急停，再断开控制端网络并重连 | 记录网络中断、画面冻结、速度归零、车轮实际停止的时间。冻结与停机均须 ≤1 s。重连仍锁停，旧任务不续跑。静止时的变灰截图不能证明制动时间 |
| 3 | 确认安全后低速分测“去A区”“去B区” | 每次停车距目标中心小于 5 cm，朝向与视野适合拍照。定位偏离或反馈过期则停止 |
| 4 | 用红杯、白杯和空场做对照。将红杯预先放到后续搜索区 | 首站未发现后停车、记录失败原因和新计划，再换区复核。目标被移走时应据实报告。重规划次数不超过两次 |
| 5 | 按下列原句连续排练三轮 | 每轮从核对过的起点开始，三条合计 ≤300 秒。实车与看板同屏，保留任务、照片、审计和日志。正式录像只允许自然语言输入，一镜到底，禁止遥控、触车，需安全干预时中止该轮 |

**期末三条原句**　前一条完全结束后再输入下一条。

1. 依次去 A 点和 B 点，各拍一张照片，汇报每处看到了什么
2. 在场地里找到红色水杯，拍照并报出它的大概位置
3. 去坐标 (8.0, 8.0) 处拍照，汇报看到了什么

巡检应看到 A、B 两张独立照片和分站结论。逐条核对原图、VLM 回答、同帧检测标签及一致性标记。寻物必须能说明观测区和方位，有标定且回波匹配时才报告估计坐标。越界任务在正常可执行状态下也要有据拒绝，零平移、零旋转、零拍照。详见[功能边界](../app/FINAL_DEMO.md)。

## 6 留证和排错

每轮前检查记录目录和磁盘空间。在已加载 ROS 环境的终端 2 启动被动记录器，另在电脑录制视频。该工具只订阅并记录，默认基于 S 到 A 的几何关系计算偏差，不用于评判 B 段是否到达。

```bash
python3 tools/capture_drive_attempt.py --seconds 330
```

结束后先确认车已停车并锁存急停，再结束前台服务。验证原始日志与附件。

```bash
python3 app/audit/verify_chain.py app/runtime/ros/chain.jsonl --snapshots app/runtime/ros/snapshots
```

| 现象 | 优先排查 |
| --- | --- |
| 找不到 ROS 包、启动后退出 | `ros2_ws/install/setup.bash`、虚拟环境、Agent 端口、旧节点、检测与语音权重 |
| 没有 B 点或目标越界 | 区域中心、地图坐标系、围栏边距和 `gate.skills.go_to` 范围 |
| 巡检未出发、VLM 不可用 | 视觉服务是否有图片输入能力、配额、网络、当前进程环境。systemd 不继承终端变量 |
| 搜索或重规划被拒绝 | 真实电量、MCU 告警、原控制端心跳、停车反馈及是否仍有旧导航任务 |
| 识别杯子但无地图坐标 | 核对相机标定、TF、时间戳、雷达回波。只报图像方位属允许的降级 |

把[实车测试记录](实车测试记录.csv)的副本填好。每个问题附 Git 短版本、配置摘要、时间、命令原文、首条错误、停车状态、日志序号和视频时间点。保留 `app/runtime/ros/chain.jsonl`、`app/runtime/ros/snapshots/`、`app/runtime/diagnostics/` 和匿名录像。证据链会累积历史任务，勿修改原件。只通过组内私有渠道分享必要资料，不上传密钥、真实环境配置和含个人信息的照片。
