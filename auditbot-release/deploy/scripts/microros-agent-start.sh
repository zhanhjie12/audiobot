#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/environment.sh"
auditbot_ros_environment
exec ros2 run micro_ros_agent micro_ros_agent serial   --dev "${AUDITBOT_AGENT_PORT:?set AUDITBOT_AGENT_PORT in the systemd unit or environment}" -b 921600
