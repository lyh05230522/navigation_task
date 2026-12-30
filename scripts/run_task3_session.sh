#!/bin/bash
# Task 3: upstream Nav2 waypoint follower, 4 waypoints in the map frame.
set -e
REPO="$(cd "$(dirname "$0")/.." && pwd)"
WS="$HOME/ros2_ws"
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export DISPLAY=:0
export LIBGL_ALWAYS_SOFTWARE=1

bash "$REPO/scripts/stop_stack.sh"
cp "$REPO/tf/simulation_robot.after.sdf.xmacro" \
   "$WS/src/rmu-gazebo-simulator/rmu_gazebo_simulator/resource/xmacro/simulation_robot.sdf.xmacro"
bash "$REPO/scripts/start_sim.sh"
sleep 20
bash "$REPO/scripts/start_nav.sh"
sleep 30
cd "$REPO"
python3 scripts/seed_initial_pose.py
python3 scripts/wait_for_localization.py --timeout 180
python3 scripts/follow_waypoints.py --timeout 600.0 \
  --waypoints 1.5 0.0 0.0 5.0 0.0 0.0 5.0 -2.0 0.0 2.0 -2.0 0.0 \
  --output records/task3_run1.json
