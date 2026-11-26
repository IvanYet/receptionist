#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"
# Keep dry-run traffic away from live domain 0 and MoveIt offline domain 37.
export ROS_DOMAIN_ID=59
exec ros2 launch receptionist_arm receptionist_arm.launch.py dry_run:=true
