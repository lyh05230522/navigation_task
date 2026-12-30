#!/bin/bash
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
export DISPLAY=:0
export LIBGL_ALWAYS_SOFTWARE=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
cd "$HOME/ros2_ws"
nohup setsid ros2 launch pb2025_nav_bringup rm_sentry_simulation_launch.py \
  world:=rmuc_2025 slam:=False use_rviz:=False > /tmp/nav_run.log 2>&1 < /dev/null &
echo "nav started; log: /tmp/nav_run.log"
