#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/../../deploy/scripts/environment.sh"
auditbot_ros_environment
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
config="$AUDITBOT_ROOT/app/brain/config_exhibit.yaml"
map_file=""
voice=false
vlm_agent=false
check=false
while [[ $# -gt 0 ]]; do
  case "$1" in
    --config) config="$2"; shift 2 ;;
    --map) map_file="$2"; shift 2 ;;
    --voice) voice=true; shift ;;
    --vlm-agent) vlm_agent=true; shift ;;
    --check) check=true; shift ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done
config="$(realpath -- "$config")"
if [[ -n "$map_file" ]]; then map_file="$(realpath -- "$map_file")"; fi
cd "$AUDITBOT_ROOT/app"
if [[ -z "$map_file" ]]; then
  map_file="$(python3 -c 'import sys; from brain.configuration import load_config; print(load_config(sys.argv[1])["real"]["map_yaml"])' "$config")"
fi
python3 launch/prepare_real.py --check --config "$config" --map "$map_file"
if $vlm_agent; then
  python3 -m vlm.observer --config "$config"
fi
if $check; then exit 0; fi
exec python3 "$(command -v ros2)" launch "$AUDITBOT_ROOT/app/launch/real_stack.launch.py" \
  "config:=$config" "map:=$map_file" "voice:=$voice" "vlm_agent:=$vlm_agent"
