#!/usr/bin/env bash
# Source from launch scripts. This file never starts ROS nodes or services.
AUDITBOT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
export AUDITBOT_ROOT

auditbot_python_environment() {
  if [[ -f "$AUDITBOT_ROOT/.venv/bin/activate" ]]; then
    source "$AUDITBOT_ROOT/.venv/bin/activate"
  fi
}

auditbot_ros_environment() {
  local ros_setup="${AUDITBOT_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
  local workspace_setup="$AUDITBOT_ROOT/ros2_ws/install/setup.bash"
  if [[ ! -f "$ros_setup" || ! -f "$workspace_setup" ]]; then
    echo '请先安装 ROS 2 Jazzy 并构建 ros2_ws；参见 docs/INSTALL.md。' >&2
    return 1
  fi
  # ROS/colcon setup scripts may read unset variables.
  local restore_nounset=false
  [[ $- == *u* ]] && restore_nounset=true
  set +u
  source "$ros_setup"
  source "$workspace_setup"
  auditbot_python_environment
  if $restore_nounset; then set -u; fi
}
