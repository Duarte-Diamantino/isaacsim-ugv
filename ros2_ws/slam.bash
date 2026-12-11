#!/usr/bin/env bash
set -e
source /mnt/c/isaacsim/ros2_ws/activate.bash
exec ros2 launch /mnt/c/isaacsim/ros2_ws/slam.launch.py
