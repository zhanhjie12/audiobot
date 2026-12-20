# 树莓派 5 + ESP32-S3 接入

## 部署组成

```text
Agent Web 平台
    │ WebSocket Gateway v2.1
树莓派 5
    ├─ edge_gateway：任务、遥测、回执、证据
    ├─ ROS 2 / Nav2：定位与任务级导航
    ├─ safety_gate_node：急停、心跳、定位、雷达、围栏、限速
    └─ serial_bridge_node：ESP32-S3 串口、里程计、IMU、电池
         │ USB/UART
ESP32-S3：电机 PID、编码器、物理急停、500 ms 看门狗
```

## 1. 先在电脑上验证完整链路

在仓库的 `auditbot-edge` 目录打开两个终端，使用同一虚拟环境。云主机部署见[设备联调平台说明](PLATFORM_DEPLOYMENT.md)。

在第一个终端启动设备平台。

```powershell
python -m pip install -r requirements.txt
python run.py --mode platform
```

在第二个终端启动模拟网关。

```powershell
python -m edge_gateway --mode mock --server ws://127.0.0.1:8000 --robot-id auditbot-edge-mock
```

浏览器打开 `http://127.0.0.1:8000`，选择 `auditbot-edge-mock`，申请控制权后输入：

```text
巡查 A 区，发现杯子则靠近到 0.5 米拍照存证，然后返回起点
```

页面应依次显示 Agent 计划、平台 Gate、边缘 Gate、进度、地标、证据和最终报告。

## 2. 树莓派环境

目标系统为 Ubuntu 24.04、ROS 2 Jazzy。树莓派端的现有服务模板约定将仓库内的 `auditbot-edge` 目录部署到 `/opt/auditbot/robot-agent-platform`。在树莓派的 Python 环境安装边缘依赖。

```bash
cd /opt/auditbot/robot-agent-platform
python3 -m pip install -r requirements-edge.txt
```

ROS 侧还需要以下发行版软件包或等效工作区：

- `rclpy`
- `nav2_msgs` 和 Nav2 bringup
- `geometry_msgs`、`nav_msgs`、`sensor_msgs`、`std_msgs`
- `tf2_ros`
- 可选 `vision_msgs` 目标检测消息

## 3. 配置

复制并修改：

```bash
sudo mkdir -p /etc/auditbot
sudo cp edge_gateway/config.example.yaml /etc/auditbot/edge.yaml
sudo install -m 0600 deploy/edge.env.example /etc/auditbot/edge.env
```

必须按真实场地修改：

- `map_id`
- `fence` 多边形和 `fence_margin_m`
- `home`
- 标志物坐标
- 雷达最小停止距离
- 最大线速度和角速度
- 平台地址、机器人 ID 和设备令牌

平台与树莓派必须使用相同 `ROBOT_GATEWAY_TOKEN`。本机联调使用 `ws://127.0.0.1:8000`。平台在其他主机时，先按[部署手册](PLATFORM_DEPLOYMENT.md)从树莓派建立 SSH 隧道，再将 `AUDITBOT_SERVER_URL` 指向 `ws://127.0.0.1:18000`。

## 4. ESP32-S3 串口契约

默认下行：

```json
{"T":1,"seq":21,"vx":0.18,"wz":0.0}
```

默认上行：

```json
{"T":1001,"seq":1842,"x":1.2,"y":0.4,"th":0.8,"vx":0.18,"wz":0.0,"ax":0.02,"ay":0.01,"gz":0.0,"v":7.8}
```

`AUDITBOT_SERIAL_CRC=true` 时，双方还要计算规范化 JSON 的 CRC32。真实固件至少实现：

- 左右轮 PID 和编码器里程计。
- 500 ms 未收到有效速度指令时强制归零。
- 物理急停直接禁止电机输出，并发布 `/estop_hw` 对应状态。
- 串口断开或数据校验失败时保持停车。
- 上电默认禁止运动，收到有效安全链心跳后才允许驱动。

## 5. 启动顺序

手工联调时依次启动：

```bash
source /opt/ros/jazzy/setup.bash
python3 -m edge_gateway.ros_nodes.serial_bridge_node --ros-args -p port:=/dev/ttyUSB0
python3 -m edge_gateway.ros_nodes.safety_gate_node --ros-args -p config:=/etc/auditbot/edge.yaml
ros2 launch <your_robot_bringup> bringup.launch.py cmd_vel_topic:=/cmd_vel_raw
python3 -m edge_gateway --config /etc/auditbot/edge.yaml --mode ros2
```

Nav2 输出必须进入 `/cmd_vel_raw`。只有 `/cmd_vel_safe` 可以发送给 ESP32。

## 6. systemd

```bash
sudo useradd --system --create-home --groups dialout auditbot
sudo cp deploy/auditbot-edge@.service /etc/systemd/system/
sudo chmod +x deploy/start-edge.sh
sudo systemctl daemon-reload
sudo systemctl enable --now auditbot-edge@serial
sudo systemctl enable --now auditbot-edge@safety
sudo systemctl enable --now auditbot-edge@gateway
```

## 7. 上车前检查

1. 架空车轮确认左右轮方向、编码器方向和 PID。
2. 断开树莓派网络，确认当前运动在本地停止并锁存。
3. 拔掉 USB/UART，确认 ESP32 在 500 ms 内停车。
4. AMCL 丢失、TF 过期和雷达断流时，`/cmd_vel_safe` 必须为零。
5. 在围栏边缘分别测试前进、后退和转向。
6. 物理急停按下后，网页复位不能恢复电机输出。
7. 重复发送同一 `command_id`，小车不得重复执行。
8. 完成巡检后核对任务 ID、最终报告和审计链记录。
