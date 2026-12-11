# 实车部署、启动和语音

以下命令在仓库根目录执行。先完成 [安装说明](INSTALL.md)。当前地图来自已有场地，传感器外参和围栏来自原实车配置；更换机器、传感器位置或场地后需核对配置。

## 配置设备

编辑 `app/brain/config_exhibit.yaml` 中的 `real.camera_device` 和 `real.laser_port`，使用本机实际设备路径。离线语音默认麦克风为 `plughw:CARD=Camera,DEV=0`，可用 `arecord -L` 查看。ESP32 Agent 使用另一个串口，波特率 921600。

地图、测量记录和 YOLO 权重的相对路径由配置加载器按 `app/` 解析，不依赖终端的当前目录。默认使用实车配置；孪生仍使用 `app/brain/config.yaml`。

## 安装服务

先渲染检查，再安装。填写实际 ESP32 串口路径：

```bash
python3 deploy/install_services.py --agent-port /dev/serial/by-id/你的ESP32设备 --dry-run
python3 deploy/install_services.py --agent-port /dev/serial/by-id/你的ESP32设备
```

安装器只写用户服务并执行 daemon-reload，不启动服务或启用开机启动。已有旧版同名服务时，正式安装会覆盖其服务文件，应在计划切换部署时执行。Agent 与串口监视器不能同时占用同一个串口。

## 检查与启动

```bash
bash app/launch/run_car.sh --check
bash app/launch/run_car.sh --voice
```

第二条命令为前台启动。通过 systemd 启动时使用 `systemctl --user start auditbot-exhibit.service`，二者选一种，避免重复节点。`robot_bringup` 会请求启动受管 Agent；当前固件在 Agent 重启后可能需要按控制板 RESET 重新建立会话。

默认服务开启语音支持，看板监听 `127.0.0.1:5000`。监听麦克风仍需操作者在页面显式开启。远端访问可使用 SSH 转发：

```bash
ssh -L 5000:127.0.0.1:5000 用户@树莓派地址
```

然后在电脑打开 <http://127.0.0.1:5000/?exhibit=1>。整理后的发布包不携带旧机器的 Tailscale 地址或代理 socket。

## 初始化定位

后端启动后，只有实际把小车放到 S 点并恢复原车头方向，才能执行：

```bash
source deploy/scripts/environment.sh
auditbot_ros_environment
python3 app/launch/initialize_s.py --at-s
```

也可以在确认位置后使用 `bash app/launch/start_exhibit_from_s.sh --at-s` 完成服务启动及 S 点初始化。初始化不会解除急停或发送运动目标；随后由操作者在看板获取控制权、确认就绪并显式解除急停。

## 在线模型与语音

在前台启动终端设置 `DEEPSEEK_API_KEY`，或将单行密钥写入根目录 `secrets/deepseek.key` 并设置 `chmod 600`。systemd 服务不继承当前终端环境变量，使用私有密钥文件或用户自行配置的服务环境。`.env.example` 仅为模板，不自动加载。

未提供密钥时走离线规划。图像报告需要支持视觉输入的 VLM，使用 `VLM_PROVIDER`、`VLM_BASE_URL`、`VLM_MODEL`、`VLM_API_KEY` 单独配置；不要把文本模型的可用性当成图像报告已验收。

语音唤醒词为“小车小车”，蜂鸣器回应后再说任务。独立检查入口为 `cd app` 后执行 `python -m voice.check --seconds 30`；它保持锁存急停，仅预览识别任务，不执行运动。

## 诊断记录

加载 ROS 环境后执行 `python3 tools/capture_drive_attempt.py --seconds 120`。它只订阅状态，将记录写入 `app/runtime/diagnostics/`。证据链、照片、计划缓存和诊断输出均被 Git 忽略；需要保存的验收证据应单独归档。
