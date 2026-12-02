#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
PY="${FACE_PYTHON:-/usr/bin/python3}"
echo "[face] Starting STANDALONE preview (no ROS). Python: $PY"
echo '[face] A window should OPEN. First time: drag to mini screen, press F11 to save screen.'
exec "$PY" -u -m weiheng_face_bridge.face_node --preview --backend tk --expression smile "$@"
