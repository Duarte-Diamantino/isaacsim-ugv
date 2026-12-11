#!/usr/bin/env bash
source /mnt/c/isaacsim/ros2_ws/activate.bash
ros2 run forest_ugv_control keyboard_controller &
controller_pid=$!
trap 'kill -INT "$controller_pid" 2>/dev/null; wait "$controller_pid" 2>/dev/null' EXIT
ros2 run forest_ugv_control keyboard
