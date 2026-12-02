#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
echo '[face] Starting ROS2 face subscriber with Tk (remembers calibrated mini screen).' 
echo '[face] First run only: drag onto mini and press F11. Future launches auto-fullscreen there.'
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo '[face] ERROR: ROS2 Humble missing at /opt/ros/humble/setup.bash' >&2
  exit 1
fi
set +u
source /opt/ros/humble/setup.bash
set -u
PY="${FACE_PYTHON:-/usr/bin/python3}"
echo "[face] Python: $PY  ROS_DOMAIN_ID: ${ROS_DOMAIN_ID:-0}"
# IMPORTANT: exec replaces bash; Ctrl+C reaches the Python GUI process directly.
exec "$PY" -u -m weiheng_face_bridge.face_node --ros --backend tk "$@"
