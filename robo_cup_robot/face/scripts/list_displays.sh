#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
echo '[face] Checking display environment (guaranteed startup output)...'
"${FACE_PYTHON:-/usr/bin/python3}" -u -m weiheng_face_bridge.face_node --list-displays
