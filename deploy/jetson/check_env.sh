#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
exec "$VERTIPORT_PYTHON" "$JETSON_DIR/check_env.py"
