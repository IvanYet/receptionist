#!/usr/bin/env bash
set -Eeuo pipefail
echo '[face] Installing minimal Tk dependency; no pygame required for default player.'
sudo apt-get install -y python3-tk python3-pil
if [[ -f /opt/ros/humble/setup.bash ]]; then
  sudo apt-get install -y ros-humble-rclpy ros-humble-std-msgs
  echo '[face] ROS2 Humble detected. ROS mode will be available.'
else
  echo '[face] ROS2 Humble not found; standalone preview still works.'
fi
echo '[face] Next: ./scripts/preview_face.sh'
