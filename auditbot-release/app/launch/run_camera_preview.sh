#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/../../deploy/scripts/environment.sh"
auditbot_python_environment
cd "$AUDITBOT_ROOT/app"
exec python3 launch/preview_camera.py "$@"
