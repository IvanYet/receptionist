#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
PY="${FACE_PYTHON:-/usr/bin/python3}"
echo '[face] Screen calibration: move window to MINI screen, then F11.'
echo '[face] F11 saves screen position for future automatic fullscreen launches.'
exec "$PY" -u -m weiheng_face_bridge.face_node --preview --backend tk --expression smile --windowed "$@"
