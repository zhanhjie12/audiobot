#!/usr/bin/env bash
set -euo pipefail

# systemd 的非交互 shell 不会读取用户 .bashrc，因此必须显式加载 ROS 2 以及
# 可选的 AuditBot 工作区环境。任一步失败就退出，让 systemd 按策略重启。
source /opt/ros/jazzy/setup.bash
if [[ -f /opt/auditbot_ws/install/setup.bash ]]; then
  source /opt/auditbot_ws/install/setup.bash
fi

cd /opt/auditbot/robot-agent-platform
component="${1:-gateway}"

# 同一入口供 auditbot-edge@gateway/safety/serial 三个实例复用：
# gateway 连接平台 TCP 8000；safety 过滤 ROS 速度；serial 连接 ESP32 USB 串口。
case "$component" in
  gateway)
    exec /usr/bin/python3 -m edge_gateway --config "${AUDITBOT_EDGE_CONFIG:-/etc/auditbot/edge.yaml}" --mode ros2
    ;;
  safety)
    exec /usr/bin/python3 -m edge_gateway.ros_nodes.safety_gate_node --ros-args -p config:="${AUDITBOT_EDGE_CONFIG:-/etc/auditbot/edge.yaml}"
    ;;
  serial)
    exec /usr/bin/python3 -m edge_gateway.ros_nodes.serial_bridge_node --ros-args \
      -p port:="${AUDITBOT_SERIAL_PORT:-/dev/ttyUSB0}" \
      -p baud:="${AUDITBOT_SERIAL_BAUD:-115200}" \
      -p use_crc:="${AUDITBOT_SERIAL_CRC:-false}"
    ;;
  *)
    echo "unknown edge component: $component" >&2
    exit 2
    ;;
esac
