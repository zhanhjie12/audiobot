# Robot Gateway v2.1 协议

真实小车由树莓派上的 `edge_gateway` 主动连接平台。平台只发送任务级命令，树莓派与 ESP32-S3 独立完成运动和安全闭环。

```text
ws://<platform-host>:8000/ws/robot/{robot_id}?token=<device-token>
```

设备令牌由双方的 `ROBOT_GATEWAY_TOKEN` 环境变量配置。部署到共享网络时，应通过 HTTPS/WSS 反向代理访问。

## 1. 会话建立

连接成功后 5 秒内发送 `hello`：

```json
{
  "type": "hello",
  "protocol_version": "2.1",
  "boot_id": "pi5-boot-a01b02c03d",
  "name": "AuditBot 实车 01",
  "robot_type": "differential_drive",
  "map_id": "term2-demo-v1",
  "hardware": {"edge": "Raspberry Pi 5 8GB", "controller": "ESP32-S3", "firmware": "stem-0.4.0"},
  "network": {"transport": "WiFi", "protocol": "WSS"},
  "capabilities": ["telemetry", "navigation", "return_home", "inspection", "emergency_stop"],
  "estop_latched": false
}
```

平台响应 `hello_ack`。`boot_id` 变化表示边缘进程或整车已经重启，边缘端的幂等缓存也随之重新开始。

## 2. 汇总遥测

树莓派以 1～5 Hz 上报聚合状态。连续相机帧和完整激光雷达不通过此连接发送。

```json
{
  "type": "telemetry",
  "seq": 1042,
  "monotonic_ms": 8459021,
  "map_id": "term2-demo-v1",
  "system_state": "NAVIGATION",
  "battery": 82.4,
  "pose": {"x": 1.2, "y": -0.4, "yaw": 0.8},
  "velocity": {"linear": 0.18, "angular": 0.0},
  "nearest_obstacle": 0.92,
  "mission": "前往 A 标志物",
  "health": {"localization": "GOOD", "navigation": "READY", "sensors": "GOOD", "pose_age_ms": 28},
  "safety": {
    "estop_latched": false,
    "hardware_estop": false,
    "gate_state": "ARMED",
    "heartbeat_age_ms": 32,
    "stem_age_ms": 18,
    "speed_limit": 0.25,
    "fence_enabled": true
  },
  "layers": {
    "stem": {"name": "ESP32-S3 脑干", "status": "ONLINE", "detail": "odom 50 Hz · watchdog armed"},
    "edge": {"name": "树莓派 5 小脑", "status": "ONLINE", "detail": "Nav2 ready · TF valid"},
    "cloud": {"name": "平台大脑", "status": "ONLINE", "detail": "Gateway connected"}
  }
}
```

遥测之间可以发送：

```json
{"type":"heartbeat","seq":1043,"monotonic_ms":8459271}
```

### 地图障碍物实体

完整遥测可带 `obstacles` 数组，网页会按地图坐标显示障碍物的实际占地形状。坐标与 `pose` 使用相同的 `map_id` 和米制坐标系，`x/y` 为实体中心；`box` 是轴对齐矩形，`circle` 是圆形。

```json
{
  "type": "telemetry",
  "map_id": "term2-demo-v1",
  "obstacle_source": "telemetry",
  "obstacles": [
    {"id": "box-01", "label": "纸箱", "shape": "box", "x": -1.6, "y": 0.7, "width": 0.6, "height": 0.5},
    {"id": "pillar-01", "label": "圆柱", "shape": "circle", "x": 1.4, "y": -0.6, "radius": 0.25}
  ]
}
```

每帧数组为完整快照，`[]` 表示本帧没有障碍实体，省略字段表示没有提供障碍位置。平台与 Mock Gateway 的演示数据标记为 `simulation`，真实设备数据标记为 `telemetry`。未上传位置时，网页仍可以展示 `nearest_obstacle` 测距值，但不会凭这个数值推测实体方位。

地图测距线是当前 `pose` 到已上报实体表面的几何距离，仿真中的 `nearest_obstacle` 使用相同计算。真实设备的 `nearest_obstacle` 保留传感器原始测距，两者可能因传感器安装位置、车体尺寸或实体简化而不同。此地图图层不向 Nav2 写入障碍物，也不替代局部避障。

现有 ROS 2 Adapter 只从 `/scan` 汇总最近距离。真实实体需要在边缘端通过雷达聚类或目标检测得到占地轮廓，使用 TF 转换到地图坐标后，再按上面的格式并入遥测；只提供未变换的雷达坐标会造成地图错位。

## 3. 平台命令

平台解析标志物，并同时发送 `map_id` 和 `resolved_goal`。树莓派必须再次校验地图版本和围栏。

```json
{
  "type": "command",
  "protocol_version": "2.1",
  "command_id": "cmd-19f4d43157d2",
  "mission_id": "task-51d9e1ad",
  "tool": "navigate_to_landmark",
  "arguments": {
    "landmark": "A标志物",
    "landmark_id": "A标志物",
    "map_id": "term2-demo-v1",
    "resolved_goal": {"x": 3.2, "y": 2.1, "yaw": 1.57}
  },
  "issued_at": "2026-10-14T09:10:15.120+00:00",
  "ttl_ms": 2000
}
```

边缘端必须检查：

- `command_id` 幂等，重复命令只重放已有结果。
- `issued_at + ttl_ms` 未过期。
- `map_id` 与车端当前地图完全一致。
- 软件急停和物理急停均未锁存。
- ESP32 心跳、定位时间、定位协方差、Nav2、雷达、电池均满足条件。
- `resolved_goal` 位于本地多边形围栏内并留有安全边距。
- 工具位于边缘能力白名单。

### 原子巡检任务

组合任务使用一个高层工具，避免云端连续下发多个独立运动命令：

```json
{
  "tool": "run_inspection_mission",
  "arguments": {
    "zone": "A标志物",
    "object": "cup",
    "approach_distance": 0.5,
    "capture": true,
    "return_home": true,
    "map_id": "term2-demo-v1",
    "resolved_goal": {"x": 3.2, "y": 2.1, "yaw": 1.57}
  }
}
```

树莓派按“导航 → 扫描 → 感知复核 → 可选靠近/拍照 → 可选返航”执行，并在一个 `mission_id` 下返回结果。

## 4. 命令生命周期

```json
{
  "type": "command_result",
  "seq": 1050,
  "command_id": "cmd-19f4d43157d2",
  "mission_id": "task-51d9e1ad",
  "status": "STARTED",
  "progress": 42.5,
  "detail": "已到达巡检区域，正在旋转扫描"
}
```

```text
ACCEPTED → STARTED → SUCCEEDED
                   ├→ FAILED
                   ├→ CANCELLED
                   ├→ INTERRUPTED
                   └→ REJECTED
```

`SUCCEEDED` 可以携带结构化巡检报告：

```json
{
  "status": "SUCCEEDED",
  "report": {
    "summary": "A标志物巡检完成，cup 已由边缘检测器确认",
    "objects": [{"name": "cup", "confirmed": true, "confidence": 0.93}],
    "map_id": "term2-demo-v1",
    "source": "edge-ros2"
  }
}
```

## 5. 边缘事件

树莓派可以主动发送以下消息，平台会写入统一审计链并推送到单页控制台。

### 地标

```json
{"type":"landmark","seq":1060,"mission_id":"task-51d9e1ad","landmark":{"id":"cup_1","x":1.3,"y":3.25,"class":"cup","confidence":0.91}}
```

### 执行证据

```json
{"type":"evidence_event","seq":1061,"mission_id":"task-51d9e1ad","layer":"perception","kind":"PERCEPTION_CONFIRMED","status":"ok","message":"杯子已由检测器确认","data":{"class":"cup"}}
```

### 边缘诊断

```json
{"type":"diagnostic","seq":1062,"status":"ok","summary":"边缘运行状态正常","health":{"localization":"GOOD","navigation":"READY","sensors":"GOOD"},"checks":[]}
```

## 6. ROS 2 与 ESP32 映射

```text
任务 / Nav2       → /cmd_vel_raw
Safety Gate       → /cmd_vel_safe
ESP32 Bridge      ← /cmd_vel_safe
ESP32 / 传感器    → /odom /imu/data_raw /battery_state /stem/state
树莓派安全状态     → /safety/state /estop_hw
```

急停、围栏、近障、定位有效性、速度限制和失联停车在树莓派及 ESP32 上独立完成。浏览器和 LLM 均不直接发送轮速。

## 7. 兼容性

边缘端接受 v2.0 和 v2.1 平台命令。v2.1 新增 `map_id`、`resolved_goal`、原子巡检、地标、诊断和证据事件。真实小车应使用 v2.1。
