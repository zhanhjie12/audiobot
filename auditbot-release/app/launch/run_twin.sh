#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/../../deploy/scripts/environment.sh"
auditbot_python_environment
cd "$AUDITBOT_ROOT/app"
exec python3 -m bridge.web_bridge --mock --host 127.0.0.1 --port 5000 "$@"
