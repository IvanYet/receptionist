#!/bin/bash
# Run one ROS command with only this workspace sourced (ignores other
# workspaces your ~/.bashrc may source). Usage: ./ros.sh ros2 launch ...
# The ROS network settings match ~/.bashrc so these nodes can talk to nodes
# started from a normal terminal (camera, vision, task manager).
cd "$(dirname "$0")"
exec env -i HOME="$HOME" PATH=/usr/bin:/bin TERM="$TERM" DISPLAY="$DISPLAY" \
    XAUTHORITY="$XAUTHORITY" XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" \
    ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    bash -c 'source /opt/ros/humble/setup.bash && source install/setup.bash && exec "$@"' ros "$@"
