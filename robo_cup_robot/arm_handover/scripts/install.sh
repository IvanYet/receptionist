#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
cd "$ROOT/ros2_ws"
colcon build --symlink-install --packages-select receptionist_arm
printf '\nInstalled. Dry run: %s/scripts/run_simulation.sh\n' "$ROOT"
