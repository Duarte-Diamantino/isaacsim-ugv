@echo off
set ROS_DISTRO=jazzy
set ROS_DOMAIN_ID=0
set ROS_LOCALHOST_ONLY=
set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
set ROS_STATIC_PEERS=127.0.0.1
set RMW_IMPLEMENTATION=rmw_fastrtps_cpp
set FASTRTPS_DEFAULT_PROFILES_FILE=C:\isaacsim\ros2_ws\fastdds.xml
set FASTDDS_DEFAULT_PROFILES_FILE=C:\isaacsim\ros2_ws\fastdds.xml
set "PATH=C:\isaacsim\exts\isaacsim.ros2.bridge\jazzy\lib;%PATH%"
call C:\isaacsim\python.bat -u C:\isaacsim\ros2_ws\run_ugv.py --/app/vulkan=false --/renderer/vulkan/enabled=false
