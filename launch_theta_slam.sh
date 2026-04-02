#!/bin/bash

# Launch THETA driver and stella_vslam_ros together
# Usage: ./launch_theta_slam.sh

# Terminal 1: Launch THETA driver
echo "Starting THETA driver..."
gnome-terminal -- bash -c "source /opt/ros/humble/setup.bash; \
  source install/setup.bash; \
  ros2 run theta_driver theta_driver_node; \
  exec bash"

sleep 3

# Terminal 2: Launch stella_vslam with THETA config
echo "Starting stella_vslam_ros..."
gnome-terminal -- bash -c "source /opt/ros/humble/setup.bash; \
  source install/setup.bash; \
  ros2 run stella_vslam_ros run_slam \
    --ros-args \
    --params-file src/stella_vslam_ros/config/theta/ros_params.yaml \
    -p config_path:=src/stella_vslam_ros/config/theta/ricoh_theta_z1.yaml \
    --remap /camera/image_raw:=/image_raw; \
  exec bash"

echo "Launched THETA SLAM. Check terminals for output."
