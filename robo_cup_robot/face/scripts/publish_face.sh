#!/usr/bin/env bash
# ROS 2 manual tests:
#   ./scripts/publish_face.sh normal                 # backward-compatible
#   ./scripts/publish_face.sh expr smile
#   ./scripts/publish_face.sh event start:receptionist
set -euo pipefail
if [[ $# -eq 1 ]]; then
  type=expr
  data="${1,,}"
elif [[ $# -eq 2 ]]; then
  type="${1,,}"
  data="${2,,}"
else
  echo 'Usage: publish_face.sh [expr] smile|normal|sleep|idle' >&2
  echo '       publish_face.sh event start|complete|abort|cancel|fail:<task>' >&2
  exit 2
fi
case "$type" in
  expr|expression)
    case "$data" in smile|normal|sleep|idle) ;; *) echo 'Invalid face expression' >&2; exit 2;; esac
    topic='/robot/face/expression'
    ;;
  event|task)
    if [[ ! "$data" =~ ^(start|complete|abort|cancel|fail):(receptionist|help_me_carry|restaurant)$ ]]; then
      echo 'Invalid event. Examples: start:receptionist, complete:restaurant' >&2
      exit 2
    fi
    topic='/robot/face/task_event'
    ;;
  *) echo 'First argument must be expr or event' >&2; exit 2;;
esac
set +u
source /opt/ros/humble/setup.bash
set -u
exec ros2 topic pub --once "$topic" std_msgs/msg/String "{data: '$data'}"
