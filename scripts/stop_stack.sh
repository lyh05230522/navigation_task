#!/bin/bash
# Stop the simulation + Nav2 stack started for these tasks.
for pat in "ign gazebo" "gz sim" "rviz2" "pointlio_mapping" "rmua19_robot_base" \
  "robot_state_publisher" "parameter_bridge" "ros_gz_bridge" "component_container" \
  "nav2_container" "gz2livox" "imu_leveler" "gimbal_vel_relay" "small_gicp" \
  "loam_interface" "terrain_analysis" "fake_vel_transform" "sensor_scan_generation" \
  "point_cloud_converter" "ign_sim_pointcloud_tool" "pb_teleop_twist_joy" "joy_node" \
  "lifecycle_manager" "referee_system" "pose_bridge" "rfid_bridge" "target_source" \
  "bt_sim_source" "rm_sentry_simulation_launch" "rmu_gazebo_simulator" "ros2 launch" \
  "launch_ros" "ros2cli.daemon"; do
  pkill -9 -f "$pat" 2>/dev/null || true
done
sleep 2
