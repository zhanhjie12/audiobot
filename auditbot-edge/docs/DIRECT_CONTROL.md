# 树莓派托管 Web，直接控制 ESP32-S3

## 无实车时的模拟联调

页面选择“模拟联调” → “启动模拟” → “取得控制权”。无需令牌，可以按住方向按钮、
调节线速度、停止、急停、复位，并观察速度和里程计轨迹。模拟数据有明确标识。
`/ws/demo` 为每个连接创建独立模拟控制器，从不打开串口、不复用实车控制权，
也不会绕过实车模式的 LLM API 认证。结束模拟后先断开，再切换实车模式。

“连接自检”读取 `/connection-info`，检查服务模式、令牌是否配置、串口连接状态与
底盘拒绝原因。它不返回任何密钥或控制令牌。操作回执保留最近 30 条控制反馈。

地图支持缩放和清除本页轨迹；清除轨迹不会重置底盘坐标。
场景清单支持下载格式示例、导入和导出，对话可清空或导出为 JSON。

## 已实现与硬件边界

浏览器通过当前站点 `/ws/direct` 连接树莓派服务，树莓派直接读写 USB 串口。
无需电脑中转，无需 ROS 或云端即可手动控制。LLM 仍仅解析任务，不自动执行导航。

已提供：按住行驶、松开停车、软件急停锁定/复位、单页面控制权、指令期限、
遥测/回执超时停车、真实速度/电量/里程计反馈，以及部署配置。
缺失传感器值显示未知，不用演示数据补齐。里程计图不是建图结果，也不代表绝对定位。

**当前没有拿到 ESP32 固件及电机引脚，不能确认原固件支持此协议。**
仓库原来的 `serial_bridge_node.py` 已约定 T=1/T=1001，但没有固件实现。
这次沿用该格式，并增加 direct-v1 安全握手、ACK 和超时字段。
固件未适配时，页面可以连接服务、显示已有遥测，但运动被锁定。
下面的协议必须接入实际固件；不能把安全字段写死为 true 来解锁。

## 树莓派本地启动

将项目复制到树莓派，例如 `~/robot-agent-platform`，进入目录：

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt -r requirements-edge.txt
ls -l /dev/serial/by-id/
```

确认当前用户在 dialout 组、串口设备可访问，且未被 ROS 串口桥或串口调试器占用。
如需加入串口组，执行 `sudo usermod -aG dialout "$USER"` 后重新登录。

```bash
export ROBOT_AGENT_HOST=0.0.0.0
export ROBOT_AGENT_PORT=8001
export ROBOT_DIRECT_MODE=serial
export ROBOT_SERIAL_PORT=/dev/ttyACM0  # 用实际设备路径替换
export ROBOT_SERIAL_BAUD=115200
export ROBOT_CONTROL_TOKEN="$(python -c 'import secrets; print(secrets.token_urlsafe(24))')"
printf '本次控制令牌：%s\n' "$ROBOT_CONTROL_TOKEN"
python run.py
```

电脑/手机与树莓派接同一 WiFi。用 `hostname -I` 查看树莓派局域网 IP，
浏览器访问 `http://树莓派IP:8001`，输入上述令牌，点击连接、取得控制权。
仅在轮子悬空且实体急停可用时进行首次方向和速度标定。
HTTP 和 WS 只适合可信局域网，当前不用于公网部署。

默认未设置 `ROBOT_DIRECT_MODE=serial` 时不会打开串口。
令牌少于 16 字符时串口控制不启动。改环境变量后须重启服务。
serial 模式下，LLM 配置和语义清单等 HTTP API 也需要同一令牌（Bearer 请求头）；
网页在小车连接认证成功后自动启用这些功能，不持久保存令牌。
当前进程必须单 worker 运行，不能让多个进程争抢串口与控制权。

## 串口协议：UTF-8 JSON，每帧以换行结束

### 树莓派 → ESP32，10 Hz

```json
{"T":1,"seq":123,"vx":0.12,"wz":0.0,"ttl_ms":300,"estop":false}
```

- vx：米/秒，正为前进；wz：弧度/秒，正为逆时针。后端限幅 ±0.2 / ±0.6。
- seq：树莓派进程内递增序号，重启会重新计数。固件把最后接收的有效帧序号回传。
- ttl_ms：固件从收到有效帧起最多允许保持运动的时长，上限应独立硬编码为 300–500 ms。
- estop=true：马上清零运动目标。软件锁定由树莓派保持，复位不恢复旧速度。
- 固件仅在硬件急停释放、安全门放行时采用非零速度；急停优先于任何速度值。
- 非法 JSON、过长帧、NaN、越界速度、错误字段不能更新运动看门狗；应停车。
- 通信线程不能阻塞电机控制或看门狗。启动、USB 断开、看门狗超时必须清零 PWM/速度目标。
- 硬件急停必须在固件或硬件独立生效，不能只依赖 Web。

### ESP32 → 树莓派，建议至少 10 Hz

```json
{
  "T":1001,"protocol":"direct-v1","ack_seq":123,
  "vx":0.11,"wz":0.0,"x":1.2,"y":0.4,"th":0.1,
  "v":7.6,"battery_pct":70,
  "hardware_estop":false,"safety_clear":true,"watchdog_ms":300
}
```

这是协议格式示例，不是真实测量数据。

- vx/wz 必须为实际测量速度；x/y/th 是底盘里程计，不能直接用目标速度冒充。
- v 为电压；battery_pct 为经过标定的电量百分比，没有就省略，不按固定电压范围猜测。
- hardware_estop 是真实硬件急停输入；没有可靠状态时省略，后端禁止运动。
- safety_clear 来自底盘本地安全检查，需覆盖所允许方向的危险状态。它不是避障算法。
- watchdog_ms 报告实际启用的超时期限，不能仅声明而不执行。
- ack_seq 仅确认固件接收有效帧，不意味着已经到达目标速度。

未收到 direct-v1、有效回执、新鲜遥测或安全放行时，树莓派仅发送零速度。
浏览器命令超过 350 ms、遥测/回执超过 500 ms 时清零目标；线程最多约 100 ms 后写出零速。
浏览器停止后不依赖网络绝对准时，最终由固件独立看门狗限制持续运动。
不要同时启动旧 ROS serial_bridge，它会抢占串口且不处理新增直连握手。

## API 与源文件

- `backend/direct_control.py`：串口线程、安全门、控制权及 WebSocket 路由。
- `llm_frontend/direct.js`：连接、按住控制、失焦停止、实时状态与轨迹。
- `/ws/direct` 第一帧 `{"token":"你的令牌"}`；令牌不放在 URL。
- 服务每 100 ms 推送 state 和短期 challenge；claim/drive/reset 必须带 challenge、递增 seq。
- drive 带 vx/wz；stop/estop 无需控制权，已认证客户端均可停车。
- release 释放本页控制权；断开连接自动释放。5 秒无消息则关闭会话。
- 网页 RTT、串口 ACK RTT 分开显示；不是端到端执行耗时。

## 可选开机启动

`deploy/auditbot-direct.service` 假设用户 auditbot、项目路径
`/opt/auditbot/robot-agent-platform`、虚拟环境 `.venv` 已创建。
若用户名或路径不同，请先修改服务文件。该用户须拥有项目 data 目录写权限。

```bash
sudo install -d -m 750 /etc/auditbot
sudo install -m 600 deploy/direct.env.example /etc/auditbot/direct.env
# 编辑配置，填入真实串口路径和随机令牌；可选填 LLM 配置。
sudo nano /etc/auditbot/direct.env
sudo install -m 644 deploy/auditbot-direct.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now auditbot-direct
sudo journalctl -u auditbot-direct -f
```

## 联调验收

先架空车轮，核对电机方向、编码器速度和串口回执。依次验证松开停车、失焦停车、
关闭网页、拔 USB、终止树莓派进程、硬件急停、软件急停和复位后不自动恢复运动。
设备未提供定位/传感器功能时不得把该控制台视为已实现自动导航或自主避障。
