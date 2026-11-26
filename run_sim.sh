#!/usr/bin/env bash
# Clean up any previous simulator instances
pkill -f "ros_gz|open_frame_auv|thrust_allocator|depth_sensor|auv_gcs_panel" 2>/dev/null || true

# Source ROS 2 Jazzy and workspace
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source /opt/ros/jazzy/setup.bash
source /home/sailakshmi/auv_ws/install/setup.bash
export DISPLAY="${DISPLAY:-:0}"

# Launch Gazebo Sea World + AUV GCS Control Panel GUI
ros2 launch open_frame_auv_description sim.launch.py gcs:=true
