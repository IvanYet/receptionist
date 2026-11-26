#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
APPROVAL="$ROOT/config_local/hardware_approval.json"
if [[ ! -f "$APPROVAL" ]]; then
  echo 'LIVE BLOCKED: missing physically approved motion-path receipt.' >&2
  echo "See $ROOT/docs/PHYSICAL_COMMISSIONING.md" >&2
  exit 2
fi
source /opt/ros/humble/setup.bash
source "$ROOT/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=0
exec ros2 launch receptionist_arm receptionist_arm.launch.py dry_run:=false approval_file:="$APPROVAL" "$@"
