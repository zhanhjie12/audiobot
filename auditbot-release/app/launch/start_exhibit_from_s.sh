#!/usr/bin/env bash
# --at-s is an explicit physical pose confirmation. No motion is sent here.
set -euo pipefail
if [[ "${1:-}" != "--at-s" || "$#" != 1 ]]; then
  echo '先把小车放在S点，恢复原车头方向并保持急停；用 --at-s 确认后启动。' >&2
  exit 2
fi
source "$(dirname -- "${BASH_SOURCE[0]}")/../../deploy/scripts/environment.sh"
auditbot_ros_environment
export ROS_DOMAIN_ID=0
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
systemctl --user start microros-agent.service
systemctl --user restart auditbot-exhibit.service
if ! timeout 60 bash -c 'until curl -fsS --max-time 2 http://127.0.0.1:5000/health >/dev/null 2>&1; do sleep 1; done'; then
  journalctl --user -b -u auditbot-exhibit.service -n 60 --no-pager
  exit 1
fi
python3 "$AUDITBOT_ROOT/app/launch/initialize_s.py" --at-s
