#!/bin/bash
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
export DISPLAY=:0
export LIBGL_ALWAYS_SOFTWARE=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
cd "$HOME/ros2_ws"
nohup setsid ros2 launch rmu_gazebo_simulator bringup_sim.launch.py \
  world:=rmuc_2025 headless:=True > /tmp/sim_run.log 2>&1 < /dev/null &
echo "sim started; log: /tmp/sim_run.log"
