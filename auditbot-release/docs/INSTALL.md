# 安装与构建

以下命令在仓库根目录执行。实车基线为树莓派 Ubuntu、ROS 2 Jazzy、Python 3.12、ESP-IDF 5.5.5、ESP32-S3。先设置 `AUDITBOT_ROOT` 为当前仓库绝对路径：

```bash
export AUDITBOT_ROOT="$PWD"
```

## 一键准备树莓派软件

使用 64 位 Ubuntu 24.04、系统 Python 3.12 和 Git。先按 [ROS 2 Jazzy 官方安装说明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 配置 Ubuntu Universe 和 ROS 2 软件源。已经能通过 APT 安装 Jazzy 包的机器可跳过配源。脚本不会添加软件源、替换密钥或执行系统整体升级。

在普通用户的新终端进入 `auditbot-release/`，不要激活虚拟环境。首次补装需联网及 sudo 权限。

```bash
/usr/bin/python3 field-test/setup_robot.py --install
```

去掉 `--install` 可先检查现状。通过后直接进行[实车静态预检](../field-test/README.md#2-拉取与预检)。以下手工安装流程供分步操作和排错使用，已经完成的步骤无需重复。

## 树莓派应用和 ROS

已安装 ROS 2 Jazzy 后，安装系统依赖：

```bash
sudo apt update
sudo apt install python3-venv python3-pytest python3-yaml python3-opencv   python3-colcon-common-extensions python3-vcstool python3-rosdep   ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox   ros-jazzy-vision-msgs alsa-utils curl
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements-robot.txt -r requirements-dev.txt
```

ROS 的 Python 包和 OpenCV 通过系统环境提供。RT-DETRv2-S 使用 Transformers、PyTorch 和 TorchVision，YOLO 后端使用 Ultralytics。离线语音需要 Vosk 和 ALSA。虚拟环境使用 `--system-site-packages`，不要复制其他机器的 `.venv`。

拉取固定版本的 Agent 和消息包并构建：

```bash
vcs import ros2_ws/src < dependencies/agent.repos
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths ros2_ws/src --ignore-src -r -y --rosdistro jazzy
cd ros2_ws
colcon build --symlink-install
```

若 rosdep 尚未初始化，先执行 `sudo rosdep init` 和 `rosdep update`。Agent 的第三方构建还可能下载其上游依赖；固定提交记录见 `dependencies/`。加入 `dialout`、`video`、`audio` 组后重新登录，以使用串口、相机和麦克风。

## 模型

按 [models/README.md](../models/README.md) 下载并校验 RT-DETRv2-S 与 Vosk，放入仓库根目录的 `models/`。如果选定检测器的本地文件或依赖缺失，实车配置检查会在启动前给出错误。

## ESP32-S3 固件

使用已经安装并加载的 ESP-IDF 5.5.5：

```bash
source /你的/esp-idf-v5.5.5/export.sh
cd "$AUDITBOT_ROOT/firmware/esp32s3"
idf.py set-target esp32s3
idf.py build
```

`main/idf_component.yml` 使用仓库内 `third_party/micro_ros_espidf_component` 的相对路径。组件只收录源码，首次构建会下载并重建其内部 ROS 依赖，需要联网。`sdkconfig.defaults` 保存整理前最后一次实际配置，而非旧的简化默认文件。

`app-colcon.meta` 必须保留 3 个发布者、3 个订阅者；重建后检查组件生成的 `include/rmw_microxrcedds_c/config.h`，确认 `RMW_UXRCE_MAX_PUBLISHERS` 和 `RMW_UXRCE_MAX_SUBSCRIPTIONS` 均为 3。修改 metadata 后需要重建 micro-ROS 库，不能沿用旧静态库。

烧录是独立操作：核对 `main/motor_board.h`、`main/mecanum_geometry.h` 和实际接线，架空车轮后自行使用 `idf.py -p 串口 flash`。本次整理未执行烧录。引脚、轮序和控制参数见 [固件说明](../firmware/esp32s3/README.md)。
